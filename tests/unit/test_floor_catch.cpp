// RACE-18 floor catch: decision logic of rg::FloorCatch (pure, no Godot, no World).
// Recorded sabotages (each fails the named test when applied to floor_catch.h, then restored):
//  - FC1/FC2: drop the `time_s - last_contact_t_ < no_contact_s` guard   -> FC2 fails (a 0.3 s hop is "caught")
//  - FC1: compare against `z < 0` instead of last_contact_z_ - drop_m    -> FC1 fails (no catch at z = 300 m)
//  - FC3: pick newest sample instead of the rewound one                   -> FC3 fails (edge pose returned)
//  - FC4: do not clear armed_ after a catch                               -> FC4 fails (second catch)
#include <catch2/catch_test_macros.hpp>
#include "rg/floor_catch.h"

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
    for (double t = 5.0; t < 5.3; t += 0.01) any |= fc.update(t, 100.0, 5.0, 392.0, 0.0, false).has_value();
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
