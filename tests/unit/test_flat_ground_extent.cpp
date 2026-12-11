// test_flat_ground_extent.cpp - hidden diagnostic: does the tessellated flat ground really reach its configured half-extent?
// Rays straight down along x (y = 0) and along y (x = 0) find the first miss. Report only.
#include "rg/driver_actions.h"
#include "rg/session.h"

#include "ps/world/world.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdio>
#include <string>

TEST_CASE("flat ground extent: rays down along the axes", "[.][flat_ground_extent]") {
    for (const double half : {1000.0, 6000.0, 30000.0}) {
        rg::SessionConfig c;
        c.vehicle_json_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/vehicles/car_sedan.json";
        c.surface_table_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/surfaces/surfaces.json";
        c.ground_tessellated = true;
        c.ground_half_extent_m = half;
        c.ground_half_extent_y_m = half < 2000.0 ? half : 1000.0;
        c.job_workers = 1;
        rg::Session ses(c);
        auto& be = ses.world().backend();
        const auto hit = [&](double x, double y) { return be.ray_cast(ps::Vec3{x, y, 5.0}, ps::Vec3{0, 0, -1}, 20.0).hit; };
        double first_miss_x = -1, first_miss_y = -1;
        for (double x = 0; x < half * 1.2; x += 10.0) if (!hit(x, 0.0)) { first_miss_x = x; break; }
        for (double y = 0; y < c.ground_half_extent_y_m * 1.2; y += 10.0) if (!hit(0.0, y)) { first_miss_y = y; break; }
        std::printf("FLATGROUND half_x=%.0f half_y=%.0f: first ray miss along +x at %.0f, along +y at %.0f\n", half, c.ground_half_extent_y_m, first_miss_x, first_miss_y);
        std::fflush(stdout);
    }
}

TEST_CASE("flat ground extent: a car driving straight at speed", "[.][flat_ground_extent]") {
    rg::SessionConfig c;
    c.vehicle_json_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/vehicles/car_sedan.json";
    c.surface_table_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/surfaces/surfaces.json";
    c.ground_tessellated = true;
    c.ground_half_extent_m = 30000.0;
    c.ground_half_extent_y_m = 1000.0;
    c.job_workers = 2;
    rg::Session ses(c);
    ps::World& w = ses.world();
    const auto tick = [&] { while (!ses.try_step()) {} };
    ses.set_control("ignition", 1);
    ses.set_control("assist.auto_shift", 1);
    ses.set_control("assist.auto_clutch", 1);
    for (int i = 0; i < 480; ++i) tick();
    ses.set_control("gear_request", rg::kGearRequestDrive);
    ses.set_control("throttle", 1.0);
    double next_log = 0.0;
    for (int i = 0; i < 240 * 220; ++i) {
        tick();
        const ps::Pose p = w.get_pose(ses.chassis_body());
        if (p.position.x >= next_log || p.position.z < -0.5) {
            std::printf("  t=%.1f x=%.0f y=%.1f z=%.3f v=%.1f\n", i / 240.0, p.position.x, p.position.y, p.position.z, w.get_motion(ses.chassis_body()).linear.x);
            next_log = p.position.x + 500.0;
            if (p.position.z < -0.5) break;
        }
    }
    std::fflush(stdout);
}
