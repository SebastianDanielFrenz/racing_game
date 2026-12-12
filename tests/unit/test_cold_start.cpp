// test_cold_start.cpp - a freshly spawned car starts cold-soaked at the air temperature (owner 2026-12-08: "the car
// spawns with coolant at 85 C and oil at 94 C. It should start at ambient."). A new rg::Session is a fresh spawn
// (new drive, vehicle change, garage spawn): coolant, oil and block metal equal the environment's air temperature
// after the first tick. A relocation, reset to spawn or flip of the SAME session keeps the heat. The vehicle file
// stays "warm" (cooling-upgrade analysis); SessionConfig::engine_cold_start = false keeps the file's own start.
#include "rg/session.h"
#include "rg/vehicle_catalog.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace {

rg::SessionConfig thermal_config(double ambient_c, bool cold_start = true) {
    rg::SessionConfig config;
    config.vehicle_json_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/tests/support/fixtures/vehicles/car_sedan_thermal.json";
    config.surface_table_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/surfaces/surfaces.json";
    config.environment.enabled = true;
    config.environment.altitude_density = false;
    config.environment.sea_level_temperature_k = 273.15 + ambient_c;
    config.engine_cold_start = cold_start;
    return config;
}

} // namespace

TEST_CASE("cold start: a fresh spawn has coolant, oil and metal at the air temperature", "[session][thermal][cold_start]") {
    for (const double ambient_c : {-5.0, 30.0}) {
        INFO("ambient " << ambient_c);
        rg::Session s(thermal_config(ambient_c));
        s.step();
        const auto t = s.world().engine_thermal_state(s.vehicle_id());
        CHECK(std::abs(t.coolant_c - ambient_c) < 0.1);
        CHECK(std::abs(t.oil_c - ambient_c) < 0.1);
        const auto& snap = s.world().powertrain_state(s.vehicle_id()).thermal;
        CHECK(std::abs(snap.metal_c - ambient_c) < 0.1);
    }
}

TEST_CASE("cold start: engine_cold_start = false keeps the vehicle file's warm start", "[session][thermal][cold_start]") {
    rg::Session s(thermal_config(-5.0, false));
    s.step();
    const auto t = s.world().engine_thermal_state(s.vehicle_id());
    CHECK(t.coolant_c > 60.0);
    CHECK(t.oil_c > 60.0);
}

TEST_CASE("cold start: a relocation and a reset to spawn keep a warmed engine's temperatures", "[session][thermal][cold_start]") {
    rg::Session s(thermal_config(-5.0));
    for (int i = 0; i < 60; ++i) s.step();
    s.world().set_engine_thermal_state(s.vehicle_id(), ps::drivetrain::EngineThermalState{88.0, 95.0});
    for (int i = 0; i < 10; ++i) s.step();
    const auto before = s.world().engine_thermal_state(s.vehicle_id());
    REQUIRE(before.coolant_c > 80.0);

    const std::uint64_t relocations = s.streaming_status().relocations;
    s.request_relocate(50.0, 20.0, 1.2);
    for (int i = 0; i < 240 && s.streaming_status().relocations == relocations; ++i) s.step();
    REQUIRE(s.streaming_status().relocations == relocations + 1);
    s.request_reset_to_spawn();
    for (int i = 0; i < 240; ++i) s.step();
    REQUIRE(s.streaming_status().relocations == relocations + 2);

    const auto after = s.world().engine_thermal_state(s.vehicle_id());
    CHECK(after.coolant_c > 80.0);
    CHECK(after.oil_c > 85.0);
}

// The cold engine runs with the oil-viscosity friction of -5 C: it must still start, idle and drive off, and the warm-up
// now happens in the game (coolant printed every minute; DIAG lines, no bound on the exact figure).
TEST_CASE("cold start: a game car spawned at -5 C starts, idles, drives off and warms up", "[session][thermal][cold_start][long]") {
    const std::string repo = RG_SOURCE_DIR;
    std::string err;
    auto catalog = rg::load_vehicle_catalog(repo + "/data/vehicles/catalog.json", repo, &err);
    REQUIRE(catalog.has_value());
    const rg::CatalogEntry* entry = catalog->find("car_sedan");
    REQUIRE(entry != nullptr);

    rg::SessionConfig config;
    config.vehicle_json_path = entry->vehicle_path;
    config.surface_table_path = repo + "/data/surfaces/surfaces.json";
    config.chassis_mass_kg = entry->chassis.mass_kg;
    config.chassis_half_extents = ps::Vec3{entry->chassis.half_extents[0], entry->chassis.half_extents[1], entry->chassis.half_extents[2]};
    config.chassis_z_m = entry->chassis.spawn_z_m;
    config.ground_half_extent_m = 20000.0;
    config.ground_half_extent_y_m = 500.0;
    config.ground_tessellated = true;
    config.engine_map_cache_dir = repo + "/out/godot_engine_cache";
    config.environment.enabled = true;
    config.environment.altitude_density = false;
    config.environment.sea_level_temperature_k = 273.15 - 5.0;
    rg::Session session(config);
    auto& world = session.world();
    const auto vid = session.vehicle_id();

    for (int i = 0; i < 480; ++i) session.step();
    CHECK(std::abs(world.engine_thermal_state(vid).coolant_c + 5.0) < 0.5);
    world.set_control("ignition", 1.0);
    world.set_control("starter", 1.0);
    world.set_control("assist.auto_shift", 1.0);
    world.set_control("assist.auto_clutch", 1.0);
    world.set_control("assist.auto_blip", 1.0);

    bool started = false, stalled_after_start = false;
    double throttle_i = 0.0, idle_min_rpm = 1e9, max_kmh = 0.0, t = 0.0;
    const double dt = 1.0 / 240.0;
    for (long step = 0; step < 240L * 330L; ++step) {
        const auto pt = world.powertrain_state(vid);
        if (!started && pt.engine_state == ps::drivetrain::EngineState::Running) {
            world.set_control("starter", 0.0);
            started = true;
            t = 0.0;
        }
        if (!started && step > 240 * 10) break;
        const ps::Motion mo = world.get_motion(session.chassis_body());
        const double kmh = std::sqrt(mo.linear.x * mo.linear.x + mo.linear.y * mo.linear.y) * 3.6;
        if (started) {
            if (t > 10.0) { // idle for 10 s, then PI cruise at 100 km/h (launch 0.6 until 30 km/h)
                const double e = (100.0 - kmh) / 20.0;
                throttle_i = std::clamp(throttle_i + e * dt * 0.5, 0.0, 1.0);
                world.set_control("throttle", kmh < 30.0 ? 0.6 : std::clamp(throttle_i + e, 0.0, 1.0));
            } else {
                idle_min_rpm = std::min(idle_min_rpm, pt.engine_rpm);
            }
            if (pt.engine_state != ps::drivetrain::EngineState::Running) stalled_after_start = true;
            max_kmh = std::max(max_kmh, kmh);
        }
        session.step();
        t += dt;
        if (started && (static_cast<long>(t * 240.0 + 0.5) % (240 * 60)) == 0) {
            const auto th = world.engine_thermal_state(vid);
            std::printf("COLD_DRIVE t=%.0f s kmh=%.0f rpm=%.0f coolant=%.1f oil=%.1f\n", t, kmh, pt.engine_rpm, th.coolant_c, th.oil_c);
        }
    }
    const auto th = world.engine_thermal_state(vid);
    std::printf("COLD_DRIVE end coolant=%.1f oil=%.1f max_kmh=%.1f idle_min_rpm=%.0f\n", th.coolant_c, th.oil_c, max_kmh, idle_min_rpm);
    CHECK(started);
    CHECK_FALSE(stalled_after_start);
    CHECK(idle_min_rpm > 400.0);
    CHECK(max_kmh > 80.0);
    CHECK(th.coolant_c > 0.0); // it warmed up from -5 C
}
