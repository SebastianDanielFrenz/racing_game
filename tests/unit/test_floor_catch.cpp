// RACE-18 floor catch: decision logic of rg::FloorCatch (pure, no Godot, no World).
// Recorded sabotages (each applied to floor_catch.h, the named test failed, then restored):
//  - drop the `no_contact_s` guard                      -> FC2 fails (a 0.3 s drop is "caught"), also FC1
//  - `z < 0` instead of `z < last_grounded_z - drop_m`  -> FC1, FC2, FC4 fail
//  - always pick the newest sample (rewind ignored)     -> FC1 fails (edge pose returned)
//  - do not clear armed_ after a catch                  -> FC4 fails (second catch in one fall)
// Stuck trigger (FC5-FC9), each sabotage applied to floor_catch.h / world_config.cpp, the named test failed, then restored:
//  - stuck clock ignores the contact/speed reset (still_since_ never moves)  -> FC6, FC7 fail (airborne at speed is caught)
//  - stuck needs no `armed_`/have_ground_ (check before them)               -> FC8 fails (a car that never touched ground is caught)
//  - stuck_no_contact_s == 0 not treated as off                             -> FC8 fails
//  - reason always Drop                                                     -> FC5 fails
//  - "stuck_speed_mps" missing from the allowed key list                    -> FC9 fails
#include <catch2/catch_test_macros.hpp>
#include "rg/floor_catch.h"
#include "rg/world_config.h"

#include <filesystem>
#include <fstream>
#include <sstream>

using rg::FloorCatch;
using rg::FloorCatchConfig;

namespace {
// drive along +x at 20 m/s on the ground at z = 400, 10 ms ticks, for t in [0, t_end)
void drive(FloorCatch& fc, double t0, double t1, double x0) {
    for (double t = t0; t < t1; t += 0.01) (void)fc.update(t, x0 + 20.0 * (t - t0), 5.0, 400.0, 0.5, true);
}
} // namespace

TEST_CASE("FC1 a car that falls out of the data is caught and put back before the hole", "[floor_catch]") {
    FloorCatch fc{FloorCatchConfig{}}; // drop 40 m, 1 s, rewind 2 s
    drive(fc, 0.0, 10.0, 0.0);          // grounded until x = 200 at t = 10
    std::optional<rg::FloorCatchPose> caught;
    double t = 10.0, z = 400.0, vz = 0.0;
    while (t < 20.0 && !caught) {
        vz -= 9.81 * 0.01; z += vz * 0.01; t += 0.01;
        caught = fc.update(t, 200.0 + 20.0 * (t - 10.0), 5.0, z, 0.5, false);
    }
    REQUIRE(caught);
    CHECK(t < 14.0);                 // 1 s no contact and 40 m below: ~3 s of free fall
    CHECK(caught->x < 200.0);        // before the edge (rewind 2 s = 40 m)
    CHECK(caught->x > 140.0);
    CHECK(caught->yaw_rad == 0.5);
}

TEST_CASE("FC2 a short hop or a small drop is not caught", "[floor_catch]") {
    FloorCatch fc{FloorCatchConfig{}};
    drive(fc, 0.0, 5.0, 0.0);
    bool any = false;
    for (double t = 5.0; t < 5.3; t += 0.01) any |= fc.update(t, 100.0, 5.0, 300.0, 0.0, false).has_value(); // far below, but only 0.3 s
    CHECK_FALSE(any);
    // a long airborne phase that stays within 40 m of the last ground (a jump off a ramp, a cliff drop)
    for (double t = 5.3; t < 9.0; t += 0.01) any |= fc.update(t, 100.0, 5.0, 380.0, 0.0, false).has_value();
    CHECK_FALSE(any);
}

TEST_CASE("FC3 the rewound pose, not the edge pose, is returned; short history falls back to the oldest", "[floor_catch]") {
    FloorCatchConfig cfg;
    FloorCatch fc{cfg};
    drive(fc, 0.0, 1.0, 0.0); // only 1 s of history: rewind 2 s is before the oldest sample
    auto r = fc.update(3.0, 0.0, 0.0, 0.0, 0.0, false);
    REQUIRE(r);
    CHECK(r->x == 0.0); // the oldest grounded sample
}

TEST_CASE("FC4 one catch per fall; re-armed by the next contact; disabled does nothing", "[floor_catch]") {
    FloorCatch fc{FloorCatchConfig{}};
    drive(fc, 0.0, 3.0, 0.0);
    int catches = 0;
    for (double t = 3.0; t < 12.0; t += 0.01) catches += fc.update(t, 60.0, 5.0, 0.0, 0.0, false).has_value();
    CHECK(catches == 1);
    drive(fc, 12.0, 13.0, 0.0);
    for (double t = 13.0; t < 16.0; t += 0.01) catches += fc.update(t, 60.0, 5.0, 0.0, 0.0, false).has_value();
    CHECK(catches == 2);
    FloorCatchConfig off;
    off.enabled = false;
    FloorCatch fo{off};
    drive(fo, 0.0, 3.0, 0.0);
    for (double t = 3.0; t < 12.0; t += 0.01) CHECK_FALSE(fo.update(t, 60.0, 5.0, 0.0, 0.0, false).has_value());
}

// ---- stuck trigger ----
using rg::FloorCatchReason;

TEST_CASE("FC5 a car resting with no wheel contact and no motion is caught as stuck after stuck_no_contact_s", "[floor_catch]") {
    FloorCatch fc{FloorCatchConfig{}}; // stuck 5 s below 0.5 m/s
    drive(fc, 0.0, 10.0, 0.0);        // grounded, ends at x = 200
    // rolls over at t = 10 and lies on its roof at the same height, wheels in the air, not moving
    std::optional<rg::FloorCatchPose> caught;
    double t = 10.0;
    bool early = false;
    for (; t < 40.0 && !caught; t += 0.01) {
        caught = fc.update(t, 200.0, 5.0, 400.0, 0.5, false, 0.0);
        if (t < 14.9) early |= caught.has_value();
    }
    CHECK_FALSE(early);
    REQUIRE(caught);
    CHECK(t > 14.9);
    CHECK(t < 15.2);
    CHECK(caught->reason == FloorCatchReason::Stuck);
    CHECK(caught->x < 200.0); // rewound before where it last had contact
    CHECK(std::string(rg::floor_catch_reason_name(caught->reason)) == "stuck");
    // a fall is still reported as a drop
    FloorCatch fd{FloorCatchConfig{}};
    drive(fd, 0.0, 3.0, 0.0);
    std::optional<rg::FloorCatchPose> d;
    for (double u = 3.0; u < 12.0 && !d; u += 0.01) d = fd.update(u, 60.0, 5.0, 0.0, 0.0, false, 50.0);
    REQUIRE(d);
    CHECK(d->reason == FloorCatchReason::Drop);
}

TEST_CASE("FC6 airborne at speed, a jump and a free fall from rest are never 'stuck'", "[floor_catch]") {
    FloorCatchConfig cfg;
    cfg.drop_m = 100000.0; // isolate the stuck trigger
    FloorCatch fc{cfg};
    drive(fc, 0.0, 3.0, 0.0);
    bool any = false;
    for (double t = 3.0; t < 33.0; t += 0.01) any |= fc.update(t, 60.0, 5.0, 400.0, 0.0, false, 12.0).has_value(); // 30 s airborne at 12 m/s
    CHECK_FALSE(any);
    // free fall from rest: the speed passes 0.5 m/s after 0.05 s and keeps growing
    FloorCatch ff{cfg};
    drive(ff, 0.0, 3.0, 0.0);
    double z = 400.0, vz = 0.0;
    for (double t = 3.0; t < 23.0; t += 0.01) {
        vz -= 9.81 * 0.01; z += vz * 0.01;
        any |= ff.update(t, 60.0, 5.0, z, 0.0, false, std::abs(vz)).has_value();
    }
    CHECK_FALSE(any);
    // a short stop between two jumps (4.9 s) is not enough
    FloorCatch fj{cfg};
    drive(fj, 0.0, 3.0, 0.0);
    for (double t = 3.0; t < 7.9; t += 0.01) any |= fj.update(t, 60.0, 5.0, 400.0, 0.0, false, 0.0).has_value();
    CHECK_FALSE(any);
}

TEST_CASE("FC7 any wheel contact or motion restarts the stuck clock", "[floor_catch]") {
    FloorCatch fc{FloorCatchConfig{}};
    drive(fc, 0.0, 3.0, 0.0);
    bool any = false;
    double t = 3.0;
    for (; t < 7.9; t += 0.01) any |= fc.update(t, 60.0, 5.0, 400.0, 0.0, false, 0.0).has_value(); // 4.9 s still
    (void)fc.update(t, 60.0, 5.0, 400.0, 0.0, true, 0.0); // one tick on its wheels
    t += 0.01;
    for (; t < 12.7; t += 0.01) any |= fc.update(t, 60.0, 5.0, 400.0, 0.0, false, 0.0).has_value(); // 4.8 s more
    CHECK_FALSE(any);
    // and a 0.1 s wobble above the speed threshold restarts it as well
    (void)fc.update(t, 60.0, 5.0, 400.0, 0.0, false, 2.0);
    t += 0.01;
    for (; t < 17.5; t += 0.01) any |= fc.update(t, 60.0, 5.0, 400.0, 0.0, false, 0.0).has_value();
    CHECK_FALSE(any);
    for (; t < 18.0; t += 0.01) any |= fc.update(t, 60.0, 5.0, 400.0, 0.0, false, 0.0).has_value();
    CHECK(any);
}

TEST_CASE("FC8 stuck is off with stuck_no_contact_s = 0 and needs a grounded history", "[floor_catch]") {
    FloorCatchConfig off;
    off.stuck_no_contact_s = 0.0;
    FloorCatch fo{off};
    drive(fo, 0.0, 3.0, 0.0);
    for (double t = 3.0; t < 60.0; t += 0.01) CHECK_FALSE(fo.update(t, 60.0, 5.0, 400.0, 0.0, false, 0.0).has_value());
    // a car that never touched ground (spawned in the air) is not relocated to an invented pose
    FloorCatch fn{FloorCatchConfig{}};
    for (double t = 0.0; t < 30.0; t += 0.01) CHECK_FALSE(fn.update(t, 0.0, 0.0, 400.0, 0.0, false, 0.0).has_value());
    // disabled overall
    FloorCatchConfig dis;
    dis.enabled = false;
    FloorCatch fd{dis};
    drive(fd, 0.0, 3.0, 0.0);
    for (double t = 3.0; t < 30.0; t += 0.01) CHECK_FALSE(fd.update(t, 60.0, 5.0, 400.0, 0.0, false, 0.0).has_value());
}

TEST_CASE("FC9 floor_catch stuck keys parse, validate and reject unknown keys", "[floor_catch][io]") {
    const std::string dir = std::string(RG_SOURCE_DIR) + "/data/world/";
    std::ifstream in(dir + "world_config.json", std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();
    auto load = [&](const std::string& from, const std::string& to, std::string* err) {
        std::string t = text;
        const auto at = t.find(from);
        REQUIRE(at != std::string::npos);
        t.replace(at, from.size(), to);
        const std::string out = dir + "_fc9.json";
        std::ofstream(out, std::ios::binary) << t;
        auto r = rg::load_world_config(out, err);
        std::filesystem::remove(out);
        return r;
    };
    std::string err;
    auto base = rg::load_world_config(dir + "world_config.json", &err);
    REQUIRE(base);
    CHECK(base->physics.floor_catch.stuck_no_contact_s == 5.0);
    CHECK(base->physics.floor_catch.stuck_speed_mps == 0.5);
    auto ok = load("\"stuck_speed_mps\": 0.5", "\"stuck_speed_mps\": 1.25", &err);
    INFO(err);
    REQUIRE(ok);
    CHECK(ok->physics.floor_catch.stuck_speed_mps == 1.25);
    CHECK_FALSE(load("\"stuck_speed_mps\": 0.5", "\"stuck_speed_mps\": -1", &err));
    CHECK(err.find("stuck_speed_mps") != std::string::npos);
    CHECK_FALSE(load("\"stuck_no_contact_s\": 5.0", "\"stuck_no_contact_s\": 601", &err));
    CHECK_FALSE(load("\"stuck_no_contact_s\": 5.0", "\"stuck_no_contact_s\": 5.0, \"stuck_bogus\": 1", &err));
    CHECK(err.find("stuck_bogus") != std::string::npos);
}
