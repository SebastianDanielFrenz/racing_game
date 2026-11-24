// test_handbrake_rear_grip.cpp - hidden diagnostic [.][diag][vehicle][brake][long]. Measurement for the owner's report
// "handbrake did not lock the hypercar rear" (physics_sim 350e932): for each game car, handbrake capacity vs peak rear grip
// torque. Rig: flat ground, car rolling straight at v, NEUTRAL (gear 0, hubs rolling, no engine drag), throttle 0, brake 0,
// handbrake 1 from tick 0.
//   Run A (stock desc): lock check + time to lock (both rear rims < 0.5 m/s while chassis > 2 m/s).
//   Run B (grip peak, independent of locking): same desc with the handbrake capacity x 100, so the rows saturate the tyre;
//   peak rear grip torque = max |Fx| * r over the slide-in. Mean rear Fz is reported from run B's first 0.1 s.
// RG_DIAG_CARS = comma list (default runabout,generic_suv). Output lines start with "HBR".
#include "rg/vehicle_catalog.h"
#include "rg/vehicle_load.h"

#include "ps/drivetrain/engine_maps.h"
#include "ps/io/surface_table.h"
#include "ps/jobs/job_system.h"
#include "ps/vehicle/vehicle_reset.h"
#include "ps/world/world.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {
const std::string kRepo = RG_SOURCE_DIR;

struct Res {
    double lock_t = -1, peak_torque = 0, fz = 0, speed_end = 0;
};

Res run(const rg::CatalogEntry& e, ps::vehicle::VehicleDesc desc, double v, double hb_scale, double* hb_nm, double* svc_nm,
        double* radius) {
    using namespace ps;
    for (const auto& c : desc.brake_system.corners)
        if (c.wheel == "RL") *svc_nm = c.max_torque_nm;
    *hb_nm = desc.brake_system.handbrake.max_torque_nm;
    desc.brake_system.handbrake.max_torque_nm *= hb_scale;
    std::size_t rl = 99, rr = 99;
    for (std::size_t i = 0; i < desc.wheels.size(); ++i) {
        if (desc.wheels[i].name == "RL") { rl = i; *radius = desc.wheels[i].wheel_radius; }
        if (desc.wheels[i].name == "RR") rr = i;
    }
    REQUIRE(rl != 99);
    WorldConfig cfg;
    cfg.job_workers = 1;
    World w(cfg);
    BodyDesc g;
    g.shape = BoxShape{Vec3{1000, 1000, 0.5}};
    g.motion = BodyMotionType::Static;
    g.friction = 1.0;
    g.pose.position = Vec3{0, 0, -0.5};
    w.create_body(g);
    BodyDesc c;
    c.shape = BoxShape{Vec3{e.chassis.half_extents[0], e.chassis.half_extents[1], e.chassis.half_extents[2]}};
    c.motion = BodyMotionType::Dynamic;
    c.mass = e.chassis.mass_kg;
    c.pose.position = Vec3{0, 0, e.chassis.spawn_z_m};
    c.allow_sleep = false;
    const BodyId ch = w.create_body(c);
    w.set_surface_table(std::make_shared<io::SurfaceTable>(kRepo + "/data/surfaces/surfaces.json"));
    const VehicleId vid = w.create_vehicle(desc, ch);
    w.set_control("assist.traction_control", 0.0);
    w.set_control("assist.aero_control", 0.0);
    w.set_control("assist.auto_clutch", 1.0);
    w.set_control("assist.auto_shift", 0.0);
    w.set_control("assist.abs", 0.0);
    w.set_control("assist.esc", 0.0);
    for (int k = 0; k < 240; ++k) w.step(); // settle 1 s
    {
        Motion m;
        m.linear = Vec3{v, 0, 0};
        w.backend().set_motion(ch, m);
        vehicle::VehicleResetOptions ro;
        ro.gear = 0;
        ro.hubs_roll_with_chassis = true;
        w.reset_vehicle(vid, ro);
    }
    w.set_control("handbrake", 1.0);
    Res r;
    double fzs = 0;
    int nfz = 0;
    const int ticks = 240 * 4;
    for (int k = 0; k < ticks; ++k) {
        w.step();
        const double t = (k + 1) / 240.0;
        const double rim_l = std::abs(w.wheel_omega(vid, rl)) * *radius, rim_r = std::abs(w.wheel_omega(vid, rr)) * *radius;
        const double sp = w.get_motion(ch).linear.length();
        const auto& tl = w.wheel_telemetry(vid, rl);
        const auto& tr = w.wheel_telemetry(vid, rr);
        r.peak_torque = std::max({r.peak_torque, std::abs(tl.fx) * *radius, std::abs(tr.fx) * *radius});
        if (k < 24) { fzs += 0.5 * (tl.fz + tr.fz); ++nfz; }
        if (r.lock_t < 0 && std::max(rim_l, rim_r) < 0.5 && sp > 2.0) r.lock_t = t;
        r.speed_end = sp;
        if (sp < 1.0) break;
    }
    r.fz = nfz ? fzs / nfz : 0;
    return r;
}
} // namespace

TEST_CASE("handbrake vs rear grip torque per game car", "[.][diag][vehicle][brake][long]") {
    std::string err;
    auto cat = rg::load_vehicle_catalog(kRepo + "/data/vehicles/catalog.json", kRepo, &err);
    REQUIRE(cat.has_value());
    std::string cars = "car_runabout,car_generic_suv";
    {
        char* buf = nullptr;
        std::size_t len = 0;
        if (_dupenv_s(&buf, &len, "RG_DIAG_CARS") == 0 && buf != nullptr && *buf != 0) cars = buf;
        std::free(buf);
    }
    std::stringstream ss(cars);
    std::string id;
    ps::jobs::JobSystem pool(10);
    while (std::getline(ss, id, ',')) {
        const rg::CatalogEntry* e = cat->find(id);
        REQUIRE(e != nullptr);
        ps::io::VehicleLoadOptions lo;
        lo.maps.pool = &pool;
        lo.maps.cache_dir = kRepo + "/out/godot_engine_cache";
        const ps::vehicle::VehicleDesc desc = rg::load_vehicle(e->vehicle_path, lo);
        for (double v : {15.0, 30.0, 50.0}) {
            double hb = 0, svc = 0, rad = 0;
            const Res a = run(*e, desc, v, 1.0, &hb, &svc, &rad);
            const Res b = run(*e, desc, v, 100.0, &hb, &svc, &rad);
            std::printf("HBR %s v=%.0f handbrake=%.0f rear_service=%.0f r=%.3f static_factor=%.2f | peak_grip_torque=%.0f rearFz=%.0f | locks=%d lock_t=%.3f speed_end=%.1f\n",
                        id.c_str(), v, hb, svc, rad, desc.brake_system.static_factor, b.peak_torque, b.fz, a.lock_t >= 0, a.lock_t, a.speed_end);
        }
    }
    SUCCEED();
}
