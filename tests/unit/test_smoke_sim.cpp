// rg/smoke_sim.h, wake_trail.h, smoke_collision.h, smoke_grid.h: the tyre smoke puff simulation, the wake trail with history, the
// collision and the density grid (S1, RACE-17). No Godot, no physics write.
//
// Recorded sabotages (each applied to the named source, the named test failed, the change reverted; see progress_s1.md for the log):
//  - smoke_sim.cpp: mass scaled with the radius growth (p.mass = mass0 * radius0/radius)         -> "mass is conserved while puffs grow" failed
//  - smoke_sim.cpp: cabin removal loop skipped                                                    -> "no puff inside any car's cabin" failed
//  - smoke_sim.cpp: car collision loop skipped                                                    -> "smoke flows around a body box and a car hull" failed
//  - smoke_sim.cpp: SDF collision skipped / ground collision skipped                              -> "a puff never passes through a wall or under the terrain" failed
//  - wake_trail.cpp: sample velocity taken from the head (the current heading) instead of the nearest segment -> "wake trail follows a circle" failed
//  - wake_trail.cpp: age factor removed ((1 - age/age_max) -> 1)                                  -> "a straight run matches ps::aero::sample_air" failed
//  - smoke_grid.cpp: kernel not normalised (norm = mass / vol)                                    -> "grid sum equals the puff mass" failed
//  - smoke_grid.cpp: cabin zeroing without the half-cell margin                                   -> "grid sum ... cabin" failed (margin case)
//  - smoke_sim.cpp: emit() ignoring the pool capacity (spawn without the alive_ >= size check)    -> "the budget holds" failed
//  - smoke_sim.cpp: step() building a std::vector per frame                                       -> "no heap allocation" failed
// S2 additions (recorded in progress_s2.md):
//  - smoke_collision.cpp/smoke_runtime: BuildingsStaticSource::region_empty always true            -> "a puff does not pass through a building" failed
//  - smoke_runtime.h: SmokeGridBuffer::read() returned write() (same slot)                        -> "a frame read is always complete" failed
//  - smoke_grid.cpp: focus filter ignored and the z span centred again                            -> "a long trail keeps the fixed box on the near smoke" failed
// S2c additions:
//  - smoke_grid.cpp: cell cap line disabled                                                      -> "the cell growth is capped..." failed
//  - smoke_grid.cpp: smoke_grid_encode_density linear (d / full x 255)                           -> "the cell growth is capped..." failed (thin byte 3 < 20)
// S2b additions (recorded in HANDOFF_S2B.md):
//  - smoke_grid.cpp: cell growth line disabled (cell stays at the distance LOD)                   -> "the box grows until the focused plume fits" failed
//  - smoke_grid.cpp: smoke_grid_edge_fade returns 1.0                                             -> "the density bytes fade to zero at every box face" failed
#include "rg/building_footprints.h"
#include "rg/smoke_grid.h"
#include "rg/smoke_runtime.h"
#include "rg/smoke_sim.h"
#include "rg/wake_trail.h"

#include "ps/jobs/debug_alloc.h"
#include "ps/jobs/job_system.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "ps/world/world.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <atomic>
#include <array>
#include <thread>

namespace {

rg::TyreSmokeConfig shipped() {
    std::string err;
    auto c = rg::load_tyre_smoke_config(std::string(RG_SOURCE_DIR) + "/data/world/tyre_smoke.json", &err);
    INFO(err);
    REQUIRE(c);
    return *c;
}

double flat_ground(const void*, double, double) { return 0.0; }
double slope_ground(const void*, double x, double) { return 0.2 * x; }

rg::SmokePuff puff_at(const ps::Vec3& pos, const ps::Vec3& vel, double mass = 1.0, std::uint16_t car = 0) {
    rg::SmokePuff p;
    p.pos = pos;
    p.vel = vel;
    p.radius0 = 0.25f;
    p.radius1 = 1.5f;
    p.radius = 0.25f;
    p.mass = p.mass0 = static_cast<float>(mass);
    p.life = 3.5f;
    p.opacity = 0.5f;
    p.car = car;
    return p;
}

rg::SmokeCarCollider box_car(std::uint64_t id, const ps::Vec3& pos, double yaw = 0.0) {
    rg::SmokeCarCollider c;
    c.id = id;
    c.pose.position = pos;
    c.pose.orientation = ps::Quat::from_axis_angle(ps::Vec3::unit_z(), yaw);
    c.body = {{0, 0, 0.5}, {2.2, 0.9, 0.5}};
    c.has_cabin = true;
    c.cabin = {{0, 0, 0.75}, {2.0, 0.8, 0.3}};
    c.finalize();
    return c;
}

// A static wall for the SDF: an axis-aligned box.
class WallSource final : public rg::ISmokeStaticSource {
public:
    WallSource(ps::Vec3 lo, ps::Vec3 hi) : lo_(lo), hi_(hi) {}
    bool region_empty(const ps::Vec3& c, const ps::Vec3& h) override {
        return c.x + h.x < lo_.x || c.x - h.x > hi_.x || c.y + h.y < lo_.y || c.y - h.y > hi_.y || c.z + h.z < lo_.z || c.z - h.z > hi_.z;
    }
    bool cell_solid(const ps::Vec3& c, double r) override {
        const double dx = std::max({lo_.x - c.x, 0.0, c.x - hi_.x}), dy = std::max({lo_.y - c.y, 0.0, c.y - hi_.y}),
                     dz = std::max({lo_.z - c.z, 0.0, c.z - hi_.z});
        return dx * dx + dy * dy + dz * dz <= r * r;
    }
private:
    ps::Vec3 lo_, hi_;
};

} // namespace

TEST_CASE("smoke sim: mass is conserved while puffs grow", "[tyre_smoke][smoke_sim]") {
    const auto cfg = shipped();
    rg::SmokeSim sim(cfg, 64);
    REQUIRE(sim.spawn(puff_at({0, 0, 8}, {3, 0, 0}, 2.0)));
    REQUIRE(sim.spawn(puff_at({5, 2, 9}, {0, 1, 0}, 0.5)));
    const double m0 = sim.total_mass();
    rg::SmokeStepInputs in;
    in.ground = {flat_ground, nullptr};
    const float r_start = sim.puffs()[0].radius;
    // 2.2 s: well inside the life (3.5 s x 0.85+ minus the 1 s fade) for the shortest life of the spawned puffs (3.5 s here).
    for (int i = 0; i < 132; ++i) { in.time_s = i / 60.0; sim.step(1.0 / 60.0, in); }
    CHECK(sim.puffs()[0].radius > 2.0f * r_start); // it has grown...
    CHECK(sim.total_mass() == Catch::Approx(m0).epsilon(1e-6)); // ...and the mass has not changed
    // the fade-out at the end of life is the only place mass goes
    for (int i = 0; i < 90; ++i) { in.time_s = (132 + i) / 60.0; sim.step(1.0 / 60.0, in); }
    CHECK(sim.total_mass() < m0);
}

TEST_CASE("smoke sim: no puff inside any car's cabin, own or foreign", "[tyre_smoke][smoke_sim]") {
    const auto cfg = shipped();
    rg::SmokeSim sim(cfg, 512);
    // Car A is parked in car B's cloud: puffs of car slot 1 are spawned all around and inside A, wind pushes them across it.
    std::vector<rg::SmokeCarCollider> cars{box_car(1, {10, 0, 0.0}), box_car(2, {10, 6, 0.0}, 0.7)};
    rg::SmokeStepInputs in;
    in.ground = {flat_ground, nullptr};
    in.cars = cars;
    in.wind = {4, 0, 0};
    int inside_spawned = 0;
    for (int ix = 0; ix < 12; ++ix)
        for (int iy = 0; iy < 6; ++iy)
            for (int iz = 0; iz < 3; ++iz) {
                const ps::Vec3 pos{5.0 + ix * 1.0, -2.5 + iy * 1.6, 0.3 + iz * 0.5};
                inside_spawned += (cars[0].in_cabin(pos, -0.1) || cars[1].in_cabin(pos, -0.1)) ? 1 : 0; // clearly inside: the first step moves a puff by cm
                sim.spawn(puff_at(pos, {2, 0, 0}, 1.0, 1));
            }
    REQUIRE(inside_spawned > 0);
    for (int i = 0; i < 300; ++i) {
        in.time_s = i / 60.0;
        sim.step(1.0 / 60.0, in);
        for (const rg::SmokePuff& p : sim.puffs())
            if (p.alive) {
                REQUIRE_FALSE(cars[0].in_cabin(p.pos, 0));
                REQUIRE_FALSE(cars[1].in_cabin(p.pos, 0));
            }
    }
    CHECK(sim.stats().removed_cabin >= static_cast<std::uint32_t>(inside_spawned)); // the ones born inside went at once
}

TEST_CASE("smoke sim: smoke flows around a body box and a car hull", "[tyre_smoke][smoke_sim]") {
    const auto cfg = shipped();
    std::string err;
    auto hull = rg::load_smoke_hull_json(std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/collision/car_hyper_hull.json",
                                         static_cast<int>(cfg.hull_directions), &err);
    INFO(err);
    REQUIRE(hull);
    for (const bool use_hull : {false, true}) {
        rg::SmokeSim sim(cfg, 256);
        rg::SmokeCarCollider car = box_car(1, {0, 0, 0.0});
        if (use_hull) car.hull = &*hull;
        car.has_cabin = false; // collision only: the cabin removal would eat a puff that slipped in, hiding a leak
        car.finalize();
        std::vector<rg::SmokeCarCollider> cars{car};
        rg::SmokeStepInputs in;
        in.ground = {flat_ground, nullptr};
        in.cars = cars;
        in.wind = {6, 1.2, 0};
        // a wall of puffs upstream, at mid body height, across the car's width
        for (int iy = -4; iy <= 4; ++iy)
            for (int iz = 0; iz < 3; ++iz) sim.spawn(puff_at({-9, iy * 0.45, 0.4 + 0.4 * iz}, {6, 1.2, 0}, 1.0, 1));
        const double x_far = use_hull ? 2.6 : 2.3;
        int passed = 0, collided_steps = 0;
        for (int i = 0; i < 360; ++i) {
            in.time_s = i / 60.0;
            sim.step(1.0 / 60.0, in);
            collided_steps += static_cast<int>(sim.stats().collided);
            for (const rg::SmokePuff& p : sim.puffs()) {
                if (!p.alive) continue;
                REQUIRE(car.distance(p.pos, nullptr) > -1e-6); // never inside the body shape
                if (p.pos.x > x_far) ++passed;
            }
        }
        INFO(std::string(use_hull ? "hull" : "box"));
        CHECK(collided_steps > 0);  // it touched the car...
        CHECK(passed > 0);          // ...and went around it, not into it and not through it
    }
}

TEST_CASE("smoke sim: a puff never passes through a wall or under the terrain", "[tyre_smoke][smoke_sim]") {
    const auto cfg = shipped();
    // Wall x 10..10.5, y -6..6, z 0..4 plus a slope ground z = 0.2 x.
    WallSource wall({10, -6, -1}, {10.5, 6, 6});
    rg::SmokeSdf sdf(static_cast<int>(cfg.sdf_cells_x), static_cast<int>(cfg.sdf_cells_y), static_cast<int>(cfg.sdf_cells_z), cfg.sdf_cell_m,
                     cfg.sdf_max_distance_m);
    rg::SmokeSdfStats st;
    sdf.build({8, 0, 3}, wall, cfg.sdf_probe_radius_fraction, &st);
    REQUIRE(sdf.valid());
    CHECK(st.solid_cells > 0);
    CHECK(sdf.sample({10.25, 0, 2}, nullptr) < 0.0);   // inside
    CHECK(sdf.sample({9.0, 0, 2}, nullptr) > 0.3);     // in front (the field is quantised to the 0.5 m cell)
    ps::Vec3 n{};
    (void)sdf.sample({9.8, 0, 2}, &n);
    CHECK(n.x < -0.5); // gradient points out of the wall, toward -x

    rg::SmokeSim sim(cfg, 256);
    rg::SmokeStepInputs in;
    in.ground = {slope_ground, nullptr};
    in.sdf = &sdf;
    in.wind = {11, 0, -2};
    for (int i = 0; i < 40; ++i) sim.spawn(puff_at({3.0 + 0.1 * i, -3.0 + 0.15 * i, 2.5 + 0.05 * (i % 7)}, {9, 0, -3}, 1.0, 0));
    for (int i = 0; i < 360; ++i) {
        in.time_s = i / 60.0;
        sim.step(1.0 / 60.0, in);
        for (const rg::SmokePuff& p : sim.puffs()) {
            if (!p.alive) continue;
            const bool in_wall = p.pos.x > 10.0 && p.pos.x < 10.5 && std::abs(p.pos.y) < 6 && p.pos.z < 6;
            REQUIRE_FALSE(in_wall);
            REQUIRE(p.pos.z >= 0.2 * p.pos.x - 1e-6); // never under the terrain
            REQUIRE(p.pos.x < 10.25);                  // never on the far side of the wall
        }
    }
    CHECK(sim.stats().collided > 0);
}

TEST_CASE("wake trail: puffs behind a car in a circle follow the arc, not the heading", "[tyre_smoke][wake_trail]") {
    rg::WakeFieldConfig wc;
    rg::WakeField field(wc);
    const double R = 20.0, speed = 15.0, w = speed / R, dt = 1.0 / 60.0;
    ps::aero::WakeDesc desc{24, 1.0, .12, .28, .15};
    auto pos_at = [&](double t) { return ps::Vec3{R * std::sin(w * t), R * (1.0 - std::cos(w * t)), 0.5}; };
    auto vel_at = [&](double t) { return ps::Vec3{speed * std::cos(w * t), speed * std::sin(w * t), 0.0}; };
    const double t_end = 6.0;
    for (double t = 0; t <= t_end + 1e-9; t += dt) {
        const rg::WakeInput in{7, pos_at(t), vel_at(t), desc};
        field.update({&in, 1}, t);
    }
    // A point on the path, 8 m of arc behind the car: the car passed it t_back earlier.
    const double t_back = 8.0 / speed;
    const ps::Vec3 p = pos_at(t_end - t_back);
    const ps::aero::AirSample air = field.sample(p, {});
    const ps::Vec3 past = vel_at(t_end - t_back).normalized(), now = vel_at(t_end).normalized();
    const ps::Vec3 got = air.wind_world.normalized();
    REQUIRE(air.wind_world.length() > 0.5);
    CHECK(dot(got, past) > std::cos(3.0 * 3.14159265 / 180));    // along the arc the car drove
    CHECK(dot(got, now) < std::cos(15.0 * 3.14159265 / 180));    // not along its current heading
    // The physics cone (current heading, no memory) at the same point points along the heading or gives nothing: that is the difference.
    const ps::aero::WakeSource cone{ps::BodyId{}, pos_at(t_end), vel_at(t_end), desc};
    const ps::aero::AirSample c = ps::aero::sample_air(ps::aero::Environment{}, p, ps::BodyId{}, std::span<const ps::aero::WakeSource>(&cone, 1));
    CHECK(dot(c.wind_world.normalized(), past) < dot(got, past));
}

TEST_CASE("wake trail: a straight run matches ps::aero::sample_air", "[tyre_smoke][wake_trail]") {
    ps::aero::WakeDesc desc{24, 1.0, .12, .28, .15};
    for (const double wind_x : {0.0, -3.0, 4.0}) { // wind along the run keeps the physics cone axis on the path
        rg::WakeField field(rg::WakeFieldConfig{});
        const double speed = 20.0, dt = 1.0 / 60.0, t_end = 3.0;
        for (double t = 0; t <= t_end + 1e-9; t += dt) {
            const rg::WakeInput in{3, {speed * t, 1.0, 0.5}, {speed, 0, 0}, desc};
            field.update({&in, 1}, t);
        }
        const ps::Vec3 head{speed * t_end, 1.0, 0.5};
        ps::aero::Environment env;
        env.wind_world = {wind_x, 0, 0};
        const ps::aero::WakeSource src{ps::BodyId{}, head, {speed, 0, 0}, desc};
        int checked = 0;
        for (double d = 0.3; d < 23.5; d += 0.9)
            for (double lat = -1.2; lat <= 1.2; lat += 0.4) {
                const ps::Vec3 p = head + ps::Vec3{-d, lat, 0.2};
                const auto want = ps::aero::sample_air(env, p, ps::BodyId{}, std::span<const ps::aero::WakeSource>(&src, 1));
                const auto got = field.sample(p, env.wind_world);
                INFO("d=" << d << " lat=" << lat << " wind=" << wind_x);
                CHECK(got.wind_world.x == Catch::Approx(want.wind_world.x).margin(1e-6));
                CHECK(got.wind_world.y == Catch::Approx(want.wind_world.y).margin(1e-6));
                CHECK(got.turbulence == Catch::Approx(want.turbulence).margin(1e-6));
                if (std::abs(want.wind_world.x - env.wind_world.x) > 1e-3) ++checked;
            }
        CHECK(checked > 20); // the comparison really covered points inside the cone
    }
}

TEST_CASE("smoke grid: the grid sum equals the puff mass, minus what the cabin zeroed", "[tyre_smoke][smoke_grid]") {
    const auto cfg = shipped();
    rg::SmokeSim sim(cfg, 256);
    // Cloud centred at the origin, radius < 1.5 m; a car whose cabin overlaps part of it.
    double mass = 0;
    for (int i = 0; i < 60; ++i) {
        const double a = i * 0.7;
        sim.spawn(puff_at({1.2 * std::cos(a), 1.2 * std::sin(a), 1.0 + 0.02 * i}, {}, 0.5 + 0.01 * i, 4));
        mass += 0.5 + 0.01 * i;
    }
    for (int i = 0; i < 5; ++i) sim.spawn(puff_at({40, 40, 1}, {}, 9.0, 5)); // another car's puffs must not land in this grid
    rg::SmokeGrid grid(static_cast<int>(cfg.grid_cells_x), static_cast<int>(cfg.grid_cells_y), static_cast<int>(cfg.grid_cells_z));
    // no car: the whole mass
    REQUIRE(grid.build(sim, cfg, 4, 0.3, 5.0, {}));
    CHECK(grid.total_mass() == Catch::Approx(mass).epsilon(1e-4));
    CHECK(grid.stats().clipped_mass < 1e-5); // float row weights
    // a car whose cabin overlaps the cloud
    std::vector<rg::SmokeCarCollider> cars{box_car(1, {0.5, 0.0, 0.0}, 0.2)};
    REQUIRE(grid.build(sim, cfg, 4, 0.3, 5.0, cars));
    CHECK(grid.stats().cabin_zeroed_mass > 0.0);
    CHECK(grid.total_mass() + grid.stats().cabin_zeroed_mass == Catch::Approx(mass).epsilon(1e-4));
    CHECK(grid.total_mass() < mass);
    // every cell within the cabin plus half a cell margin is zero
    const auto& tf = grid.transform();
    const auto dens = grid.density();
    const double m = 0.5 * tf.cell_m;
    int zero_checked = 0;
    for (int k = 0; k < tf.nz; ++k)
        for (int j = 0; j < tf.ny; ++j)
            for (int i = 0; i < tf.nx; ++i) {
                const ps::Vec3 w = tf.to_world((i + 0.5) * tf.cell_m, (j + 0.5) * tf.cell_m, (k + 0.5) * tf.cell_m);
                if (cars[0].in_cabin(w, m * 0.99)) {
                    ++zero_checked;
                    REQUIRE(dens[static_cast<std::size_t>((k * tf.ny + j) * tf.nx + i)] == 0.0f);
                }
            }
    CHECK(zero_checked > 0);
    // the byte buffer: 4 channels, density channel saturates at grid_density_full
    CHECK(grid.rgba().size() == dens.size() * 4);
    // a tiny box focused on one puff loses the rest of the cloud to clipping, and says so
    rg::SmokeGrid tiny(4, 4, 4);
    REQUIRE(tiny.build(sim, cfg, 4, 0.0, 5.0, {}, {1.2, 0.0, 1.0}, 0.05));
    CHECK(tiny.stats().clipped_mass > 0.0);
    CHECK(tiny.total_mass() + tiny.stats().clipped_mass == Catch::Approx(mass).epsilon(1e-4));
    // an unknown car: nothing
    CHECK_FALSE(grid.build(sim, cfg, 9, 0.0, 5.0, {}));
}

TEST_CASE("smoke grid: a long trail keeps the fixed box on the near smoke and above the ground", "[tyre_smoke][smoke_grid]") {
    const auto cfg = shipped();
    rg::SmokeSim sim(cfg, 1024);
    // A 200 m high-speed trail (as at ~200 km/h) plus the fresh smoke around the car at the origin.
    for (int i = 0; i < 400; ++i) sim.spawn(puff_at({-0.5 * i, 0.0, 0.4 + 0.002 * (i % 100)}, {0, 0, 0}, 1.0, 0));
    for (int i = 0; i < 20; ++i) sim.spawn(puff_at({-0.3 * i, 0.1 * (i % 5), 0.4 + 0.03 * i}, {0, 0, 0}, 2.0, 0));
    rg::SmokeGrid grid(static_cast<int>(cfg.grid_cells_x), static_cast<int>(cfg.grid_cells_y), static_cast<int>(cfg.grid_cells_z));
    // Focused on the car at the origin: the box must stay there, not centre itself 100 m down the old trail.
    REQUIRE(grid.build(sim, cfg, 0, 0.0, 10.0, {}, {0.0, 0.0, 0.4}, 12.0));
    const auto& tf = grid.transform();
    const double centre_x = tf.origin.x + 0.5 * tf.nx * tf.cell_m;
    const double centre_y = tf.origin.y + 0.5 * tf.ny * tf.cell_m;
    CHECK(std::abs(centre_x) < 12.0 + tf.nx * tf.cell_m); // within the focus radius plus one box length
    CHECK(std::abs(centre_y) < 12.0);
    // Bottom just below the lowest near puff (kernel margin), never half the box underground.
    CHECK(tf.origin.z > -2.0);
    CHECK(grid.stats().clipped_mass > 0.0); // the far tail is deliberately out of the fixed box
    // Without a focus the same build centres its 12 m box on the whole 200 m cloud and covers almost none of the near smoke.
    rg::SmokeGrid whole(static_cast<int>(cfg.grid_cells_x), static_cast<int>(cfg.grid_cells_y), static_cast<int>(cfg.grid_cells_z));
    REQUIRE(whole.build(sim, cfg, 0, 0.0, 10.0, {}, {}, 0.0));
    const double whole_centre_x = whole.transform().origin.x + 0.5 * whole.transform().nx * whole.transform().cell_m;
    CHECK(whole_centre_x < -40.0); // the old behaviour: the box sat far down the trail
}

TEST_CASE("smoke grid: the box grows until the focused plume fits", "[tyre_smoke][smoke_grid]") {
    const auto cfg = shipped();
    rg::SmokeSim sim(cfg, 1024);
    // A 14 m focused trail at camera distance 0 (distance cell 0.2 m): 64 x 0.2 = 12.8 m would clip it.
    for (int i = 0; i <= 56; ++i) sim.spawn(puff_at({-0.25 * i, 0.0, 0.5}, {0, 0, 0}, 1.0, 3));
    rg::SmokeGrid grid(static_cast<int>(cfg.grid_cells_x), static_cast<int>(cfg.grid_cells_y), static_cast<int>(cfg.grid_cells_z));
    REQUIRE(grid.build(sim, cfg, 3, 0.0, 0.0, {}, {-7.0, 0.0, 0.5}, 12.0));
    const auto& tf = grid.transform();
    CHECK(tf.nx * tf.cell_m >= 14.0);           // the cells grew to cover the plume (no hard box face)
    CHECK(tf.cell_m > cfg.grid_cell_min_m);      // and not by adding cells
    CHECK(grid.stats().clipped_mass < 1e-4);    // the focused puffs are all inside
}

TEST_CASE("smoke grid: the cell growth is capped and the alpha byte is sqrt encoded", "[tyre_smoke][smoke_grid]") {
    const auto cfg = shipped();
    REQUIRE(cfg.grid_cell_cap_m > 0.0);
    rg::SmokeSim sim(cfg, 1024);
    for (int i = 0; i <= 120; ++i) sim.spawn(puff_at({-0.25 * i, 0.0, 0.5}, {0, 0, 0}, 1.0, 3)); // a 30 m plume
    rg::SmokeGrid grid(static_cast<int>(cfg.grid_cells_x), static_cast<int>(cfg.grid_cells_y), static_cast<int>(cfg.grid_cells_z));
    REQUIRE(grid.build(sim, cfg, 3, 0.0, 0.0, {}, {-15.0, 0.0, 0.5}, 20.0));
    CHECK(grid.transform().cell_m <= cfg.grid_cell_cap_m + 1e-12); // capped, the far part is clipped
    CHECK(grid.stats().clipped_mass > 0.0);
    // Encoding: a thin smoke (1 % of full) must not round to a near-zero byte; decode inverts it.
    const double full = cfg.grid_density_full;
    CHECK(rg::smoke_grid_encode_density(0.0, full) == 0);
    CHECK(rg::smoke_grid_encode_density(full, full) == 255);
    CHECK(rg::smoke_grid_encode_density(10.0 * full, full) == 255);
    CHECK(rg::smoke_grid_encode_density(0.01 * full, full) >= 20); // linear would be 3
    for (const double f : {0.001, 0.01, 0.1, 0.5, 1.0}) {
        const auto b = rg::smoke_grid_encode_density(f * full, full);
        CHECK(rg::smoke_grid_decode_density(b, full) == Catch::Approx(f * full).epsilon(0.06).margin(0.0005 * full));
    }
}

TEST_CASE("smoke grid: the density bytes fade to zero at every box face", "[tyre_smoke][smoke_grid]") {
    const auto cfg = shipped();
    REQUIRE(cfg.grid_edge_fade_cells >= 3.0); // the shots rely on a 3-cell fade
    // The pure fade: 0 on a face, 1 from edge_cells inwards, monotonic between.
    CHECK(rg::smoke_grid_edge_fade(0, 5, 5, 10, 10, 10, 3) == 0.0);
    CHECK(rg::smoke_grid_edge_fade(9, 5, 5, 10, 10, 10, 3) == 0.0);
    CHECK(rg::smoke_grid_edge_fade(3, 5, 5, 10, 10, 10, 3) == 1.0);
    CHECK(rg::smoke_grid_edge_fade(5, 5, 5, 10, 10, 10, 0) == 1.0);
    const double f1 = rg::smoke_grid_edge_fade(1, 5, 5, 10, 10, 10, 3);
    const double f2 = rg::smoke_grid_edge_fade(2, 5, 5, 10, 10, 10, 3);
    CHECK(f1 > 0.0);
    CHECK(f1 < f2);
    CHECK(f2 < 1.0);
    // A line of puffs through the box: the boundary cells do carry density, yet their alpha bytes are 0.
    rg::SmokeSim sim(cfg, 256);
    for (int i = -8; i <= 8; ++i) sim.spawn(puff_at({0.25 * i, 0.0, 1.0}, {}, 2.0, 7));
    rg::SmokeGrid g(8, 8, 8);
    REQUIRE(g.build(sim, cfg, 7, 0.0, 0.0, {}, {0.0, 0.0, 1.0}, 0.05));
    const auto& tf = g.transform();
    const auto dens = g.density();
    const auto rgba = g.rgba();
    int boundary_with_density = 0, boundary_nonzero_alpha = 0, inner_alpha = 0;
    for (int k = 0; k < tf.nz; ++k)
        for (int j = 0; j < tf.ny; ++j)
            for (int i = 0; i < tf.nx; ++i) {
                const std::size_t id = static_cast<std::size_t>((k * tf.ny + j) * tf.nx + i);
                const bool face = i == 0 || i == tf.nx - 1 || j == 0 || j == tf.ny - 1 || k == 0 || k == tf.nz - 1;
                if (face) {
                    if (dens[id] > 0.0f) ++boundary_with_density;
                    if (rgba[id * 4 + 3] != 0) ++boundary_nonzero_alpha;
                } else if (rgba[id * 4 + 3] > 0) {
                    ++inner_alpha;
                }
            }
    CHECK(boundary_with_density > 0);   // the fade really had density to remove
    CHECK(boundary_nonzero_alpha == 0); // no box face can show
    CHECK(inner_alpha > 0);
}

TEST_CASE("smoke sim: the budget holds", "[tyre_smoke][smoke_sim]") {
    const auto cfg = shipped();
    const std::size_t budget = static_cast<std::size_t>(cfg.scene_particle_budget);
    rg::SmokeSim sim(cfg, budget);
    std::vector<rg::TyreSmokeCar> cars(8);
    for (std::size_t i = 0; i < cars.size(); ++i) { cars[i].emitters = 4; cars[i].distance_m = 5.0 + 12.0 * i; cars[i].player = i == 0; }
    const auto shares = rg::allocate_tyre_smoke_budget(cfg, cars);
    std::vector<rg::TyreSmokeWheel> wheels(cars.size() * 4);
    std::vector<rg::SmokeEmitterState> carry(wheels.size());
    rg::TyreSmokeInput hot;
    hot.valid = true; hot.slip_fraction = 1.5; hot.slip_power_w = 80000; hot.ground_speed_mps = 8; hot.has_zones = true; hot.load_n = 4000; hot.surface = "asphalt";
    for (double& t : hot.zone_c) t = 280;
    rg::SmokeStepInputs in;
    in.ground = {flat_ground, nullptr};
    std::size_t peak = 0;
    for (int f = 0; f < 60 * 12; ++f) {
        in.time_s = f / 60.0;
        for (std::size_t c = 0; c < cars.size(); ++c)
            for (int w = 0; w < 4; ++w) {
                rg::SmokeEmitSpec spec;
                spec.car = static_cast<std::uint16_t>(c);
                spec.position = {20.0 * c, w * 1.0, 0.0};
                spec.lateral_axis = {0, 1, 0};
                spec.velocity = {8, 0, 0};
                spec.out = wheels[c * 4 + w].update(hot, cfg, shares[c], 1.0 / 60.0);
                sim.emit(spec, carry[c * 4 + w], 1.0 / 60.0);
            }
        sim.step(1.0 / 60.0, in);
        peak = std::max(peak, sim.alive());
        REQUIRE(sim.alive() <= budget);
    }
    CHECK(peak > budget / 2);                 // the test really filled the scene
    CHECK(sim.stats().dropped_pool_full == 0); // and the shared budget kept it inside the pool without a single refused puff
}

TEST_CASE("smoke sim: no heap allocation per frame in the step, the wake and the splat", "[tyre_smoke][smoke_sim][debug_alloc]") {
    if (!ps::jobs::debug_alloc::hook_available()) { WARN("debug_alloc hook is compiled out on this build"); return; }
    const auto cfg = shipped();
    rg::SmokeSim sim(cfg, 600);
    rg::WakeField wake{rg::WakeFieldConfig{}};
    rg::SmokeGrid grid(static_cast<int>(cfg.grid_cells_x), static_cast<int>(cfg.grid_cells_y), static_cast<int>(cfg.grid_cells_z));
    std::vector<rg::SmokeCarCollider> cars{box_car(1, {3, 0, 0}), box_car(2, {8, 2, 0})};
    WallSource wall({6, -6, -1}, {6.5, 6, 4});
    rg::SmokeSdf sdf(static_cast<int>(cfg.sdf_cells_x), static_cast<int>(cfg.sdf_cells_y), static_cast<int>(cfg.sdf_cells_z), cfg.sdf_cell_m, cfg.sdf_max_distance_m);
    sdf.build({4, 0, 2}, wall, 0.5);
    rg::SmokeEmitterState carry[4];
    rg::TyreSmokeWheel wheels[4];
    rg::TyreSmokeInput hot;
    hot.valid = true; hot.slip_fraction = 1.5; hot.slip_power_w = 80000; hot.ground_speed_mps = 8; hot.has_zones = true; hot.load_n = 4000; hot.surface = "asphalt";
    for (double& t : hot.zone_c) t = 280;
    auto frame = [&](int f) {
        rg::WakeInput srcs[2] = {{1, {3.0 + 0.1 * f, 0, 0.5}, {6, 0, 0}, {24, 1, .12, .28, .15}}, {2, {8, 2, 0.5}, {0, 0, 0}, {24, 1, .12, .28, .15}}};
        wake.update(srcs, f / 60.0);
        for (int w = 0; w < 4; ++w) {
            rg::SmokeEmitSpec spec;
            spec.car = 1; spec.position = {0.1 * f, w * 0.5, 0}; spec.lateral_axis = {0, 1, 0}; spec.velocity = {6, 0, 0};
            spec.out = wheels[w].update(hot, cfg, {}, 1.0 / 60.0);
            sim.emit(spec, carry[w], 1.0 / 60.0);
        }
        rg::SmokeStepInputs in;
        in.time_s = f / 60.0; in.wake = &wake; in.cars = cars; in.ground = {flat_ground, nullptr}; in.sdf = &sdf; in.wind = {1, 0, 0};
        sim.step(1.0 / 60.0, in);
        grid.build(sim, cfg, 1, 0.1, 10.0, cars);
    };
    for (int f = 0; f < 200; ++f) frame(f); // warm up (first calls may size internal state)
    ps::jobs::JobSystem js(1);
    ps::jobs::debug_alloc::reset();
    ps::jobs::debug_alloc::set_armed(true);
    js.parallel_for(1, 1, [&](std::size_t, std::size_t) { for (int f = 200; f < 260; ++f) frame(f); });
    ps::jobs::debug_alloc::set_armed(false);
    CHECK(ps::jobs::debug_alloc::own_violation_count() == 0);
    CHECK(sim.alive() > 100);
}

TEST_CASE("smoke collision: the static world of a physics World becomes an SDF; the road and cars do not", "[tyre_smoke][smoke_collision]") {
    const auto cfg = shipped();
    ps::WorldConfig wc;
    wc.job_workers = 1;
    ps::World world(wc);
    auto add = [&](ps::Vec3 centre, ps::Vec3 half, ps::BodyMotionType motion) {
        ps::BodyDesc d;
        d.shape = ps::BoxShape{half};
        d.motion = motion;
        d.mass = 1000;
        d.gravity_enabled = false;
        d.pose.position = centre;
        return world.create_body(d);
    };
    add({0, 0, -1}, {500, 500, 1}, ps::BodyMotionType::Static);          // the road: top at z = 0
    add({10.25, 0, 2}, {0.25, 6, 2}, ps::BodyMotionType::Static);        // a wall
    add({4, 3, 0.6}, {2.2, 0.9, 0.5}, ps::BodyMotionType::Dynamic);      // a car: tested analytically, not in the SDF
    world.step();
    rg::SmokeGround ground{flat_ground, nullptr};
    rg::PhysicsStaticSource src(world.backend(), ground, cfg.sdf_ground_tolerance_m);
    rg::SmokeSdf sdf(static_cast<int>(cfg.sdf_cells_x), static_cast<int>(cfg.sdf_cells_y), static_cast<int>(cfg.sdf_cells_z), cfg.sdf_cell_m, cfg.sdf_max_distance_m);
    rg::SmokeSdfStats st;
    sdf.build({6, 0, 3}, src, cfg.sdf_probe_radius_fraction, &st);
    CHECK(st.solid_cells > 0);
    CHECK(sdf.sample({10.25, 0, 2}, nullptr) < 0.0);
    CHECK(sdf.sample({4, 3, 0.6}, nullptr) > 0.5);  // the dynamic car is not in it
    CHECK(sdf.sample({3, -4, 0.4}, nullptr) > 0.5); // nor is the road below
    // open road: one coarse query, no cell probes, an all-clear field
    rg::PhysicsStaticSource open_src(world.backend(), ground, cfg.sdf_ground_tolerance_m);
    sdf.build({-100, 0, 3}, open_src, cfg.sdf_probe_radius_fraction, &st);
    CHECK(sdf.all_clear());
    CHECK(open_src.queries() == 1);
    CHECK(st.probed_cells == 0);
}

TEST_CASE("smoke collision: an SDF built over several ticks equals the one built at once", "[tyre_smoke][smoke_collision]") {
    const auto cfg = shipped();
    WallSource wall({10, -6, -1}, {10.5, 6, 6});
    rg::SmokeSdf once(static_cast<int>(cfg.sdf_cells_x), static_cast<int>(cfg.sdf_cells_y), static_cast<int>(cfg.sdf_cells_z), cfg.sdf_cell_m, cfg.sdf_max_distance_m);
    rg::SmokeSdf spread = once;
    once.build({8, 0, 3}, wall, 0.5);
    spread.begin({8, 0, 3});
    int calls = 0;
    rg::SmokeSdfStats st;
    while (!spread.advance(wall, 0.5, 300, &st)) { ++calls; REQUIRE(calls < 1000); CHECK(spread.building()); }
    CHECK(calls >= 2); // really spread over several calls
    CHECK_FALSE(spread.building());
    for (double x = 0; x < 20; x += 0.7)
        for (double z = 0.2; z < 5; z += 0.9) CHECK(spread.sample({x, 1.0, z}, nullptr) == once.sample({x, 1.0, z}, nullptr));
}

TEST_CASE("smoke collision: a puff does not pass through a building", "[tyre_smoke][smoke_collision][buildings]") {
    const auto cfg = shipped();
    // A solid block, 10..16 x -6..6, ground to 20 m: the physics world has no buildings, so this is the game's footprint data.
    rg::BuildingFootprints footprints;
    footprints.add({{10.0, -6.0}, {16.0, -6.0}, {16.0, 6.0}, {10.0, 6.0}}, 0.0, 20.0);
    CHECK_FALSE(footprints.region_empty(std::array<double, 3>{9.0, -1.0, 1.0}.data(), std::array<double, 3>{11.0, 1.0, 3.0}.data()));
    CHECK(footprints.region_empty(std::array<double, 3>{-40.0, -1.0, 1.0}.data(), std::array<double, 3>{-30.0, 1.0, 3.0}.data()));
    rg::BuildingsStaticSource source(footprints);
    rg::SmokeSdf sdf(static_cast<int>(cfg.sdf_cells_x), static_cast<int>(cfg.sdf_cells_y), static_cast<int>(cfg.sdf_cells_z), cfg.sdf_cell_m,
                     cfg.sdf_max_distance_m);
    rg::SmokeSdfStats st;
    sdf.build({8, 0, 3}, source, cfg.sdf_probe_radius_fraction, &st);
    REQUIRE(sdf.valid());
    CHECK(st.solid_cells > 0);
    CHECK(sdf.sample({12.0, 0.0, 2.0}, nullptr) < 0.0); // inside the building is solid
    CHECK(sdf.sample({7.0, 0.0, 2.0}, nullptr) > 0.3);  // in front of it is free

    rg::SmokeSim sim(cfg, 256);
    rg::SmokeStepInputs in;
    in.ground = {flat_ground, nullptr};
    in.sdf = &sdf;
    in.wind = {9, 0, 0};
    for (int i = 0; i < 60; ++i) sim.spawn(puff_at({3.0 + 0.05 * i, -2.0 + 0.07 * i, 2.0 + 0.03 * (i % 7)}, {8, 0, 0}, 1.0, 0));
    bool touched = false;
    for (int i = 0; i < 420; ++i) {
        in.time_s = i / 60.0;
        sim.step(1.0 / 60.0, in);
        touched = touched || sim.stats().collided > 0;
        for (const rg::SmokePuff& p : sim.puffs()) {
            if (!p.alive) continue;
            const bool inside = p.pos.x > 10.0 && p.pos.x < 16.0 && std::abs(p.pos.y) < 6.0 && p.pos.z > 0.0 && p.pos.z < 20.0;
            REQUIRE_FALSE(inside); // a puff never gets into (or through) the building
        }
    }
    CHECK(touched); // the SDF was actually hit, not merely avoided
}

TEST_CASE("smoke grid buffer: a frame read is always complete (no torn read)", "[tyre_smoke][smoke_runtime]") {
    rg::SmokeGridBuffer buffer;
    constexpr std::size_t kBytes = 4096;
    // Seed all three slots so the very first read is a complete published frame.
    for (int seed = 0; seed < 3; ++seed) {
        rg::SmokeGridFrame& f = buffer.write();
        f.tick = 0;
        f.count = 1;
        rg::SmokeGridSlot& s = f.grids[0];
        s.valid = true;
        s.empty = false;
        s.tf.nx = 8;
        s.tf.ny = 8;
        s.tf.nz = 16;
        if (s.rgba.size() != kBytes) s.rgba.assign(kBytes, 0);
        for (auto& b : s.rgba) b = 0;
        f.grids[1].valid = false;
        buffer.publish();
        (void)buffer.read();
    }
    std::atomic<bool> go{false};
    std::atomic<bool> stop{false};
    constexpr int kIterations = 60000;
    std::thread writer([&] {
        go.store(true, std::memory_order_release);
        for (int i = 1; i <= kIterations; ++i) {
            rg::SmokeGridFrame& f = buffer.write();
            const std::uint8_t v = static_cast<std::uint8_t>(i * 37);
            f.tick = static_cast<std::uint64_t>(i);
            f.count = 1;
            rg::SmokeGridSlot& s = f.grids[0];
            s.valid = true;
            s.tf.nx = 8;
            s.tf.ny = 8;
            s.tf.nz = 16;
            if (s.rgba.size() != kBytes) s.rgba.assign(kBytes, 0);
            for (auto& b : s.rgba) b = v;
            f.grids[1].valid = false;
            buffer.publish();
        }
        stop.store(true, std::memory_order_release);
    });
    while (!go.load(std::memory_order_acquire)) {}
    int reads = 0;
    while (!stop.load(std::memory_order_acquire)) {
        const rg::SmokeGridFrame& f = buffer.read();
        REQUIRE(f.count == 1);
        REQUIRE(f.grids[0].valid);
        REQUIRE(f.grids[0].rgba.size() == kBytes);
        const std::uint8_t want = static_cast<std::uint8_t>(f.tick * 37);
        for (const auto b : f.grids[0].rgba) {
            if (b != want) {
                FAIL("torn read: tick " << f.tick << " expected " << int(want) << " got " << int(b));
            }
        }
        ++reads;
    }
    writer.join();
    CHECK(reads > 100);
}

// Cost numbers (hidden; run with "[smoke_cost]"): sim + wake + splat per frame for one car with a full pool and for eight cars, and the SDF build.
TEST_CASE("smoke cost report", "[.][smoke_cost]") {
    const auto cfg = shipped();
    std::string err;
    auto hull = rg::load_smoke_hull_json(std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/collision/car_hyper_hull.json",
                                         static_cast<int>(cfg.hull_directions), &err);
    REQUIRE(hull);
    using clock = std::chrono::steady_clock;
    auto ms = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    for (const int ncars : {1, 8}) {
        const std::size_t total = ncars == 1 ? 1680 : static_cast<std::size_t>(cfg.scene_particle_budget);
        rg::SmokeSim sim(cfg, total);
        rg::WakeField wake{rg::WakeFieldConfig{}};
        std::vector<rg::SmokeCarCollider> cars;
        for (int c = 0; c < ncars; ++c) {
            rg::SmokeCarCollider car = box_car(static_cast<std::uint64_t>(c + 1), {20.0 * c, 0, 0});
            car.hull = &*hull;
            car.finalize();
            cars.push_back(car);
        }
        for (std::size_t i = 0; i < total; ++i) {
            const int c = static_cast<int>(i % static_cast<std::size_t>(ncars));
            rg::SmokePuff p = puff_at({20.0 * c - 6.0 + 0.004 * static_cast<double>(i % 1000), -1.5 + 0.003 * static_cast<double>(i % 997), 0.3 + 0.002 * static_cast<double>(i % 600)},
                                      {5, 0, 0}, 1.0, static_cast<std::uint16_t>(c));
            p.age = static_cast<float>(3.0 * static_cast<double>(i % 100) / 100.0);
            sim.spawn(p);
        }
        std::vector<rg::SmokeGrid> grids;
        for (int c = 0; c < ncars; ++c) grids.emplace_back(static_cast<int>(cfg.grid_cells_x), static_cast<int>(cfg.grid_cells_y), static_cast<int>(cfg.grid_cells_z));
        double t_wake = 0, t_sim = 0, t_splat = 0;
        const int frames = 200;
        for (int f = 0; f < frames; ++f) {
            std::vector<rg::WakeInput> srcs;
            for (int c = 0; c < ncars; ++c) srcs.push_back({static_cast<std::uint64_t>(c + 1), {20.0 * c + 0.25 * f, 0, 0.5}, {15, 0, 0}, {24, 1, .12, .28, .15}});
            const auto a = clock::now();
            wake.update(srcs, f / 60.0);
            const auto b = clock::now();
            rg::SmokeStepInputs in;
            in.time_s = f / 60.0; in.wake = &wake; in.cars = cars; in.ground = {flat_ground, nullptr}; in.wind = {1, 0, 0};
            sim.step(1.0 / 60.0, in);
            const auto c2 = clock::now();
            for (int c = 0; c < ncars; ++c) grids[static_cast<std::size_t>(c)].build(sim, cfg, static_cast<std::uint16_t>(c), 0.0, 10.0 + 8.0 * c, cars);
            const auto d = clock::now();
            if (f >= 20) { t_wake += ms(a, b); t_sim += ms(b, c2); t_splat += ms(c2, d); }
            // keep the pool full: refill what died
            while (sim.alive() < total) { rg::SmokePuff p = puff_at({20.0 * (static_cast<int>(sim.alive()) % ncars) - 6, 0, 0.5}, {5, 0, 0}, 1.0, static_cast<std::uint16_t>(static_cast<int>(sim.alive()) % ncars)); if (!sim.spawn(p)) break; }
        }
        const double n = frames - 20;
        std::printf("SMOKE_COST cars=%d puffs=%zu wake=%.3f ms sim=%.3f ms splat(%d grids)=%.3f ms total=%.3f ms/frame\n", ncars, sim.alive(), t_wake / n, t_sim / n, ncars, t_splat / n,
                    (t_wake + t_sim + t_splat) / n);
    }
    // SDF build with a real physics world: a walled yard with 60 posts / barriers in the 24 m box.
    ps::WorldConfig wc;
    wc.job_workers = 1;
    ps::World world(wc);
    auto add = [&](ps::Vec3 centre, ps::Vec3 half) {
        ps::BodyDesc d;
        d.shape = ps::BoxShape{half};
        d.motion = ps::BodyMotionType::Static;
        d.pose.position = centre;
        world.create_body(d);
    };
    add({0, 0, -1}, {500, 500, 1});
    for (int i = 0; i < 60; ++i) add({-10.0 + 0.35 * (i * 37 % 60), -10.0 + 0.33 * (i * 53 % 60), 1.0}, {0.15 + 0.3 * (i % 5), 0.15 + 0.1 * (i % 3), 1.0 + 0.5 * (i % 4)});
    world.step();
    rg::SmokeGround ground{flat_ground, nullptr};
    rg::SmokeSdf sdf(static_cast<int>(cfg.sdf_cells_x), static_cast<int>(cfg.sdf_cells_y), static_cast<int>(cfg.sdf_cells_z), cfg.sdf_cell_m, cfg.sdf_max_distance_m);
    double b_ms = 0, t_ms = 0, wall_ms = 0;
    rg::SmokeSdfStats st;
    const int reps = 20;
    for (int r = 0; r < reps; ++r) {
        rg::PhysicsStaticSource src(world.backend(), ground, cfg.sdf_ground_tolerance_m);
        const auto a = clock::now();
        sdf.build({0, 0, 3}, src, cfg.sdf_probe_radius_fraction, &st);
        wall_ms += ms(a, clock::now());
        b_ms += st.build_ms; t_ms += st.transform_ms;
    }
    std::printf("SMOKE_COST sdf cells=%zu solid=%d probed=%d blocks=%d empty_blocks=%d query_phase=%.3f ms transform=%.3f ms total=%.3f ms\n", sdf.cells(), st.solid_cells,
                st.probed_cells, st.blocks, st.empty_blocks, b_ms / reps, t_ms / reps, wall_ms / reps);
    {
        rg::PhysicsStaticSource src(world.backend(), ground, cfg.sdf_ground_tolerance_m);
        sdf.begin({0, 0, 3});
        double worst = 0, sum = 0;
        int calls = 0;
        for (;;) {
            const auto a = clock::now();
            const bool done = sdf.advance(src, cfg.sdf_probe_radius_fraction, static_cast<int>(cfg.sdf_probes_per_step));
            const double t = ms(a, clock::now());
            worst = std::max(worst, t); sum += t; ++calls;
            if (done) break;
        }
        std::printf("SMOKE_COST sdf spread over %d ticks: worst call %.3f ms (incl. the transform in the last), mean %.3f ms\n", calls, worst, sum / calls);
    }
    {
        rg::PhysicsStaticSource src(world.backend(), ground, cfg.sdf_ground_tolerance_m);
        const auto a = clock::now();
        for (int r = 0; r < reps; ++r) sdf.build({300, 0, 3}, src, cfg.sdf_probe_radius_fraction, &st);
        std::printf("SMOKE_COST sdf open road (empty box): %.4f ms per build\n", ms(a, clock::now()) / reps);
    }
    SUCCEED();
}
