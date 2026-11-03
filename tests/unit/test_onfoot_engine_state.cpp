// test_onfoot_engine_state.cpp - the parked car while the player is on foot (owner report 2026-11-03: a converted hyper
// n2o idled in gear 2 for minutes after the player got out, "engine off" did nothing). The physics hybrid supervisor
// ignores `ignition` and keeps the combustion engine running while the car is "ready" in Sport/Racing drive mode, so the
// unattended policy now also switches a hybrid off (electric.ready 0) and the player's own value comes back with the wheel.
//   rg_unit_tests "[onfoot_engine]"
#include "rg/engine_store.h"
#include "rg/player_mode.h"
#include "rg/session.h"
#include "rg/vehicle_catalog.h"
#include "rg/vehicle_load.h"
#include "rg/vehicle_setup.h"

#include "ps/drivetrain/powertrain_state.h"
#include "ps/world/world.h"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>

namespace {
namespace fs = std::filesystem;
const std::string kRoot = RG_SOURCE_DIR;

// Real-time loop for `ticks` ticks: only the loop applies the unattended override (Session::apply_live_controls).
void run_loop_ticks(rg::Session& session, std::uint64_t ticks) {
    const std::uint64_t n0 = session.loop_stats().stepped_count;
    session.start();
    while (session.loop_stats().stepped_count < n0 + ticks) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    session.stop();
}

ps::drivetrain::EngineState engine_state(rg::Session& s) { return s.world().powertrain_state(s.vehicle_id()).engine_state; }
} // namespace

TEST_CASE("the unattended policy switches a hybrid off, not a plain car", "[onfoot_engine][player_mode]") {
    CHECK(rg::unattended_controls(0.0).electric_ready == 0.0);
    CHECK(rg::unattended_controls(30.0).electric_ready == 0.0);
}

TEST_CASE("a hybrid left running in Sport mode stops its engine when the player gets out and restarts it when they get in", "[onfoot_engine][hybrid][long]") {
    rg::VehicleCatalog catalog;
    rg::SetupOptionTable table;
    rg::SetupContext ctx;
    rg::ScopedWorkDir root{fs::temp_directory_path().generic_string(), "rg_onfoot_engine"};
    std::string err;
    auto c = rg::load_vehicle_catalog(kRoot + "/data/vehicles/catalog.json", kRoot, &err);
    INFO(err);
    REQUIRE(c.has_value());
    catalog = *c;
    auto t = rg::load_setup_options(kRoot + "/data/vehicles/setup_options.json", &err);
    INFO(err);
    REQUIRE(t.has_value());
    table = *t;
    ctx.tyre_families_path = kRoot + "/data/tyres/families.json";
    ctx.work_root = root.path();
    ctx.engine_map_cache_dir = (fs::temp_directory_path() / "rg_hybrid_electronics_maps").generic_string();
    auto store = rg::EngineStore::open(kRoot + "/data/engines/engine_catalog.json", kRoot, "", &err);
    REQUIRE(store != nullptr);
    ctx.engines = std::shared_ptr<const rg::EngineStore>(std::move(store));

    const rg::CatalogEntry* e = catalog.find("car_hyper");
    REQUIRE(e != nullptr);
    rg::VehicleSetup setup;
    setup.vehicle_id = "car_hyper";
    setup.values["powertrain_install"] = std::string("hybrid_battery");
    rg::ScopedWorkDir dir(ctx.work_root, "t_onfoot");
    const rg::MaterialisedSetup m = rg::materialise_setup(*e, table, ctx, setup, dir.path());
    INFO(m.error);
    REQUIRE(m.ok);
    rg::SessionConfig config;
    config.vehicle_json_path = m.vehicle_path;
    config.surface_table_path = kRoot + "/data/surfaces/surfaces.json";
    config.engine_map_cache_dir = ctx.engine_map_cache_dir;
    config.chassis_mass_kg = e->chassis.mass_kg + m.compiled.chassis_mass_delta_kg;
    config.chassis_half_extents = ps::Vec3{e->chassis.half_extents[0], e->chassis.half_extents[1], e->chassis.half_extents[2]};
    config.chassis_z_m = e->chassis.spawn_z_m;
    config.ground_tessellated = true;
    config.ground_half_extent_m = 3000;
    config.ground_half_extent_y_m = 200;
    rg::Session s(config);

    s.set_control("assist.drive_mode", 2.0); // Sport: the supervisor keeps the combustion engine on while ready
    s.set_control("electric.ready", 1.0);
    s.set_control("ignition", 1.0);
    run_loop_ticks(s, 240 * 5);
    REQUIRE(s.world().powertrain_state(s.vehicle_id()).hybrid_fitted);
    CHECK(engine_state(s) == ps::drivetrain::EngineState::Running); // the premise of the bug: it idles on its own

    // The player gets out: the parked car is switched off, the player's own channel value is untouched.
    s.set_vehicle_control(rg::VehicleControl::Unattended);
    run_loop_ticks(s, 240 * 6);
    CHECK(s.world().get_control("electric.ready") == 0.0);
    CHECK(engine_state(s) != ps::drivetrain::EngineState::Running);
    CHECK(s.get_control("electric.ready") == 1.0);
    CHECK(s.world().get_control("ignition") == 1.0); // passes through, a hybrid ignores it anyway

    // The player gets back in: the car is ready again and the Sport-mode engine restarts without any key press.
    s.set_vehicle_control(rg::VehicleControl::Player);
    run_loop_ticks(s, 240 * 8);
    CHECK(s.world().get_control("electric.ready") == 1.0);
    CHECK(engine_state(s) == ps::drivetrain::EngineState::Running);
}
