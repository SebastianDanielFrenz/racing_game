// test_chassis_hull_session.cpp — the hypercar's collision hull inside rg::Session (catalog chassis.collision,
// external/physics_sim/data/collision/car_hyper_hull.json). The physics of the hull itself (corner loads, an inverted
// car on its roof, a barrier meeting the chassis first, the wheel casts excluding their own chassis) is tested in
// physics_sim's tests/unit/test_chassis_hull.cpp; here: the catalog carries the path to every hyper entry, a hull car
// settles exactly like the box car (the box keeps the mass properties), and the walker - which collides with a hull car
// instead of its footprint prism - can jump onto the nose and walk up onto the roof without moving the car (the
// walker-chassis contact pair is disabled: the controller resolves it, the kinematic body must not shove the car).
// Measured 2026-11-03: box and hull settle at chassis z 0.504212588 (bit-identical); the walker jumps onto the nose and
// ends on the roof with its feet 1.132 m above the ground (on top of the on-foot merge 0f802a4; 1.124 m before), the
// car moved 0.0000 m (0.276 m before the pair was disabled).
//
// TOOL-031: no Catch2 assertion runs on the loop thread.
#include "rg/session.h"
#include "rg/vehicle_catalog.h"
#include "rg/walker.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdio>
#include <string>

namespace {

const std::string kRepo = RG_SOURCE_DIR;

const rg::CatalogEntry& hyper_entry() {
    static const rg::VehicleCatalog catalog = [] {
        std::string err;
        auto c = rg::load_vehicle_catalog(kRepo + "/data/vehicles/catalog.json", kRepo, &err);
        INFO(err);
        REQUIRE(c.has_value());
        return *c;
    }();
    const rg::CatalogEntry* e = catalog.find("car_hyper");
    REQUIRE(e != nullptr);
    return *e;
}

rg::SessionConfig hyper_config(bool hull) {
    const rg::CatalogEntry& e = hyper_entry();
    rg::SessionConfig c;
    c.vehicle_json_path = e.vehicle_path;
    c.surface_table_path = kRepo + "/data/surfaces/surfaces.json";
    c.engine_map_cache_dir = kRepo + "/out/godot_engine_cache";
    c.chassis_mass_kg = e.chassis.mass_kg;
    c.chassis_half_extents = ps::Vec3{e.chassis.half_extents[0], e.chassis.half_extents[1], e.chassis.half_extents[2]};
    c.chassis_z_m = e.chassis.spawn_z_m;
    if (hull) c.chassis_collision_path = e.chassis.collision_path;
    c.job_workers = 1;
    return c;
}

void settle(rg::Session& s, int ticks = 480) {
    for (int i = 0; i < ticks; ++i) s.step();
}

} // namespace

TEST_CASE("chassis hull: every hyper catalog entry carries the hull", "[chassis_hull][catalog]") {
    std::string err;
    auto c = rg::load_vehicle_catalog(kRepo + "/data/vehicles/catalog.json", kRepo, &err);
    INFO(err);
    REQUIRE(c.has_value());
    for (const char* id : {"car_hyper", "car_hyper_n2o", "car_hyper_track", "car_hyper_stealth"}) {
        const rg::CatalogEntry* e = c->find(id);
        INFO(id);
        REQUIRE(e != nullptr);
        CHECK(e->chassis.collision_path.find("car_hyper_hull.json") != std::string::npos);
    }
    // A car without the key keeps the box.
    const rg::CatalogEntry* sedan = c->find("car_sedan");
    if (sedan != nullptr) CHECK(sedan->chassis.collision_path.empty());
}

TEST_CASE("chassis hull: a hull hypercar settles exactly like the box car", "[chassis_hull][session][long]") {
    rg::Session box(hyper_config(false));
    rg::Session hull(hyper_config(true));
    settle(box);
    settle(hull);
    const ps::Pose a = box.world().get_pose(box.chassis_body());
    const ps::Pose b = hull.world().get_pose(hull.chassis_body());
    std::printf("chassis hull session: box z %.9f, hull z %.9f\n", a.position.z, b.position.z);
    // The box is the mass shape and the wheel casts exclude their own chassis: nothing differs while the hull touches
    // nothing.
    CHECK(a.position.x == b.position.x);
    CHECK(a.position.y == b.position.y);
    CHECK(a.position.z == b.position.z);
    CHECK(a.orientation.w == b.orientation.w);
    CHECK(a.orientation.x == b.orientation.x);
    CHECK(a.orientation.y == b.orientation.y);
    CHECK(a.orientation.z == b.orientation.z);
}

TEST_CASE("chassis hull: on foot, the walker jumps onto the hypercar's nose and walks onto the roof", "[chassis_hull][on_foot][session][long]") {
    rg::Session s(hyper_config(true));
    settle(s);
    const ps::Pose car = s.world().get_pose(s.chassis_body());
    const ps::Vec3 fwd = car.orientation.rotate(ps::Vec3::unit_x());
    const ps::Vec3 left = car.orientation.rotate(ps::Vec3::unit_y());
    auto at = [&](double lx, double ly) { return car.position + fwd * lx + left * ly; };

    s.request_walker_spawn();
    s.step();
    REQUIRE(s.walker_active());
    const rg::WalkerController& walker = *s.walker_controller();

    // Waypoints in chassis coordinates: past the nose on the driver's side, in front of the nose, then into the nose.
    const ps::Vec3 waypoints[] = {at(4.0, 1.6), at(4.0, 0.0), at(0.0, 0.0)};
    int wp = 0;
    bool jumped = false;
    double max_feet_z = -1e9;
    double max_feet_z_on_car = -1e9;
    for (int tick = 0; tick < 240 * 12; ++tick) {
        const rg::WalkerState& w = walker.state();
        const ps::Vec3 d = waypoints[wp] - w.feet;
        if (wp < 2 && std::sqrt(d.x * d.x + d.y * d.y) < 0.25) ++wp;
        rg::WalkerInput in;
        in.move_forward = 1.0;
        in.look_yaw_rad = std::atan2(d.y, d.x);
        s.set_walker_input(in);
        // Nose tip at chassis x 2.556: jump 0.7 m before it.
        const double lx = ps::dot(w.feet - car.position, fwd);
        if (wp == 2 && !jumped && lx < 3.3 && w.grounded) {
            s.request_walker_jump();
            jumped = true;
        }
        s.step();
        max_feet_z = std::max(max_feet_z, walker.state().feet.z);
        if (jumped && walker.state().grounded) max_feet_z_on_car = std::max(max_feet_z_on_car, walker.state().feet.z);
    }
    const rg::WalkerState& w = walker.state();
    const ps::Pose car1 = s.world().get_pose(s.chassis_body());
    const double ground = car.position.z - 0.5; // chassis origin rides ~0.5 m above the ground
    std::printf("chassis hull walker: jumped %d, max feet %.3f, max grounded on car %.3f, final feet %.3f (x %.3f), "
                "ground ~%.3f, car moved %.4f m\n",
                jumped ? 1 : 0, max_feet_z, max_feet_z_on_car, w.feet.z, ps::dot(w.feet - car.position, fwd), ground,
                (car1.position - car.position).length());
    REQUIRE(jumped);
    // Standing on the roof (1.13 m up; the nose deck is ~0.69 m, the windscreen base ~0.88 m). Without the hull the
    // footprint prism stops the walker at the bumper at ground level.
    CHECK(w.grounded);
    CHECK(w.feet.z - ground > 1.0);
    // The walker does not shove the parked car.
    CHECK((car1.position - car.position).length() < 1.0e-3);
}
