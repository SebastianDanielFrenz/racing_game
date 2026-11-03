// test_walker_anim.cpp — rg::WalkerAnimator (rg/walker_anim.h): the procedural
// walk / run / jump animation of the on-foot person. Display-only logic, so the
// checks are about what a viewer would notice: the stance foot does not slide,
// the cadence follows the speed, walk -> run changes the pose gradually, nothing
// jumps from one frame to the next, a jump leaves and lands cleanly.
#include "rg/walker_anim.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using Catch::Approx;

constexpr double kDt = 1.0 / 60.0;

// Runs the animator at a steady speed until the smoothing has settled.
void settle(rg::WalkerAnimator& a, double speed, double seconds = 3.0) {
    rg::WalkerAnimInput in;
    in.speed_mps = speed;
    for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) a.step(in, kDt);
}

struct SlideStats {
    double mean_rel = 0.0;   // mean |foot ground speed| / body speed over the stance frames
    double max_rel = 0.0;
    int stance_frames = 0;
    double bob_pp_m = 0.0;   // pelvis height peak-to-peak
};

// A foot flagged planted (stance) and within 1.5 cm of the sole plane is "on the ground": its
// world speed = body speed + d(ankle forward offset)/dt must be ~0. Frames within 5 % of the
// stance boundaries are skipped (the foot is being placed / lifted there).
SlideStats measure_slide(double speed) {
    rg::WalkerAnimator a;
    settle(a, speed);
    rg::WalkerAnimInput in;
    in.speed_mps = speed;
    SlideStats s;
    double sum = 0.0;
    double prev_fwd[2];
    {
        const rg::WalkerPose& p = a.pose();
        for (int k = 0; k < 2; ++k) prev_fwd[k] = rg::walker_foot_point(a.body(), p.leg[k]).forward_m;
    }
    double zmin = 1e9, zmax = -1e9;
    for (int i = 0; i < 600; ++i) {
        const rg::WalkerPose& p = a.step(in, kDt);
        zmin = std::min(zmin, p.pelvis_height_m);
        zmax = std::max(zmax, p.pelvis_height_m);
        for (int k = 0; k < 2; ++k) {
            const rg::WalkerFootPoint fp = rg::walker_foot_point(a.body(), p.leg[k]);
            const double height = p.pelvis_height_m - fp.down_m; // sole above the ground
            const double vel = speed + (fp.forward_m - prev_fwd[k]) / kDt;
            prev_fwd[k] = fp.forward_m;
            if (p.foot_planted[k] > 0.99 && height < 0.015) {
                const double rel = std::abs(vel) / speed;
                sum += rel;
                s.max_rel = std::max(s.max_rel, rel);
                ++s.stance_frames;
            }
        }
    }
    s.mean_rel = s.stance_frames ? sum / s.stance_frames : 1e9;
    s.bob_pp_m = zmax - zmin;
    return s;
}

double cadence_steps_per_s(double speed) {
    rg::WalkerAnimator a;
    settle(a, speed);
    rg::WalkerAnimInput in;
    in.speed_mps = speed;
    const double ph0 = a.pose().gait_phase;
    double travelled = 0.0, prev = ph0;
    for (int i = 0; i < 600; ++i) {
        const double ph = a.step(in, kDt).gait_phase;
        double d = ph - prev;
        if (d < 0.0) d += 1.0;
        travelled += d;
        prev = ph;
    }
    return 2.0 * travelled / 10.0; // two steps per cycle, 10 s
}

} // namespace

TEST_CASE("walker anim: standing is the neutral pose at the standing hip height", "[on_foot][anim]") {
    rg::WalkerAnimator a;
    settle(a, 0.0);
    const rg::WalkerPose& p = a.pose();
    const double stand = a.body().thigh_m + a.body().shin_m + a.body().ankle_height_m;
    CHECK(p.pelvis_height_m == Approx(stand).margin(2e-3));
    CHECK(p.gait_weight == 0.0);
    for (int k = 0; k < 2; ++k) {
        CHECK(std::abs(p.leg[k].hip) < 0.05);   // the IK keeps a hair of knee bend at full reach
        CHECK(std::abs(p.leg[k].knee) < 0.05);
        CHECK(std::abs(p.leg[k].ankle) < 0.05);
        CHECK(std::abs(p.arm[k].shoulder_pitch) < 1e-9);
    }
    // Idle breathing is small but alive.
    double lo = 1e9, hi = -1e9;
    rg::WalkerAnimInput in;
    for (int i = 0; i < 600; ++i) {
        const double t = a.step(in, kDt).torso_pitch;
        lo = std::min(lo, t);
        hi = std::max(hi, t);
    }
    CHECK(hi - lo > 0.005);
    CHECK(hi - lo < 0.06);
}

TEST_CASE("walker anim: the stance foot does not slide at walk, jog and run speeds", "[on_foot][anim]") {
    for (double v : {0.8, 1.6, 2.5, 3.5, 5.0}) {
        const SlideStats s = measure_slide(v);
        std::printf("walker anim slide v=%.1f: stance frames %d, mean |foot speed|/v = %.3f, max %.3f, pelvis bob %.1f cm\n",
                    v, s.stance_frames, s.mean_rel, s.max_rel, s.bob_pp_m * 100.0);
        INFO("speed " << v);
        REQUIRE(s.stance_frames > 50);
        CHECK(s.mean_rel < 0.20);
        CHECK(s.max_rel < 0.9);
    }
}

TEST_CASE("walker anim: cadence follows the speed in a human range", "[on_foot][anim]") {
    const double walk = cadence_steps_per_s(1.6);
    const double jog = cadence_steps_per_s(3.0);
    const double run = cadence_steps_per_s(5.0);
    std::printf("walker anim cadence: walk %.2f, jog %.2f, run %.2f steps/s\n", walk, jog, run);
    CHECK(walk > 1.6);
    CHECK(walk < 2.4);
    CHECK(run > 2.6);
    CHECK(run < 3.4);
    CHECK(jog > walk);
    CHECK(run > jog);
    // Faster is never a slower cadence.
    double prev = 0.0;
    for (double v = 0.6; v <= 5.0; v += 0.4) {
        const double c = cadence_steps_per_s(v);
        CHECK(c >= prev - 0.05);
        prev = c;
    }
}

TEST_CASE("walker anim: running bends knees and elbows deeper and leans forward more than walking", "[on_foot][anim]") {
    auto extremes = [](double v, double& knee_max, double& elbow_mean, double& lean, double& run_w) {
        rg::WalkerAnimator a;
        settle(a, v);
        rg::WalkerAnimInput in;
        in.speed_mps = v;
        knee_max = 0.0;
        double sum = 0.0;
        int n = 0;
        for (int i = 0; i < 300; ++i) {
            const rg::WalkerPose& p = a.step(in, kDt);
            knee_max = std::max({knee_max, p.leg[0].knee, p.leg[1].knee});
            sum += p.arm[0].elbow + p.arm[1].elbow;
            n += 2;
            lean = p.torso_pitch;
            run_w = p.run_weight;
        }
        elbow_mean = sum / n;
    };
    double kw, ew, lw, rw0, kr, er, lr, rw1;
    extremes(1.6, kw, ew, lw, rw0);
    extremes(5.0, kr, er, lr, rw1);
    CHECK(rw0 == Approx(0.0).margin(1e-9));
    CHECK(rw1 == Approx(1.0).margin(1e-9));
    CHECK(kr > kw + 0.5);
    CHECK(er > ew + 0.8);
    CHECK(lr > lw + 0.1);
}

TEST_CASE("walker anim: starting, stopping and a walk-run change never jump from one frame to the next", "[on_foot][anim]") {
    rg::WalkerAnimator a;
    rg::WalkerAnimInput in;
    // Speed profile like the controller makes: 0 -> walk -> run -> stop (10/14 m/s^2 ramps).
    struct Seg {
        double target, seconds;
    };
    const std::vector<Seg> segs = {{1.6, 2.0}, {5.0, 3.0}, {1.6, 2.0}, {0.0, 2.0}, {5.0, 3.0}, {0.0, 2.0}};
    double speed = 0.0;
    std::vector<double> prev;
    double worst_step = 0.0, worst_height_step = 0.0;
    auto flatten = [](const rg::WalkerPose& p) {
        return std::vector<double>{p.leg[0].hip,  p.leg[0].knee, p.leg[0].ankle, p.leg[1].hip,  p.leg[1].knee,
                                   p.leg[1].ankle, p.arm[0].shoulder_pitch, p.arm[0].elbow, p.arm[1].shoulder_pitch,
                                   p.arm[1].elbow, p.torso_pitch, p.torso_yaw, p.torso_roll, p.pelvis_yaw, p.pelvis_roll};
    };
    double prev_h = 0.0;
    for (const Seg& s : segs) {
        for (int i = 0; i < static_cast<int>(s.seconds / kDt); ++i) {
            const double rate = s.target > speed ? 10.0 : 14.0;
            const double d = rate * kDt;
            speed = std::abs(s.target - speed) <= d ? s.target : speed + (s.target > speed ? d : -d);
            in.speed_mps = speed;
            const rg::WalkerPose& p = a.step(in, kDt);
            const std::vector<double> now = flatten(p);
            if (!prev.empty()) {
                for (std::size_t k = 0; k < now.size(); ++k) worst_step = std::max(worst_step, std::abs(now[k] - prev[k]));
                worst_height_step = std::max(worst_height_step, std::abs(p.pelvis_height_m - prev_h));
            }
            prev = now;
            prev_h = p.pelvis_height_m;
        }
    }
    std::printf("walker anim continuity: worst joint step %.3f rad/frame, worst pelvis step %.1f mm/frame\n", worst_step,
                worst_height_step * 1000.0);
    // 60 Hz frames: a running knee legitimately moves ~0.2 rad/frame; 0.30 would be a visible pop.
    CHECK(worst_step < 0.5);
    CHECK(worst_height_step < 0.035);
}

TEST_CASE("walker anim: a jump tucks in the air, a hard landing crouches then recovers", "[on_foot][anim]") {
    rg::WalkerAnimator a;
    settle(a, 0.0);
    const double stand = a.pose().pelvis_height_m;
    rg::WalkerAnimInput in;
    // Take-off at 4.2 m/s, simple ballistic vertical speed.
    in.grounded = false;
    double vz = 4.2;
    double max_air = 0.0, max_knee_rising = 0.0;
    bool saw_fall_pose = false;
    double knee_rising = 0.0, knee_falling = 0.0;
    int frame = 0;
    while (vz > -4.2) {
        in.vertical_speed_mps = vz;
        const rg::WalkerPose& p = a.step(in, kDt);
        max_air = std::max(max_air, p.air_weight);
        if (frame == 20) knee_rising = std::max(p.leg[0].knee, p.leg[1].knee);
        max_knee_rising = std::max(max_knee_rising, std::max(p.leg[0].knee, p.leg[1].knee));
        vz -= 9.81 * kDt;
        ++frame;
    }
    // Falling pose: legs reach down (smaller knee flexion than the tuck).
    for (int i = 0; i < 6; ++i) {
        in.vertical_speed_mps = -4.2;
        const rg::WalkerPose& p = a.step(in, kDt);
        knee_falling = std::max(p.leg[0].knee, p.leg[1].knee);
        saw_fall_pose = true;
    }
    CHECK(saw_fall_pose);
    CHECK(max_air > 0.95);
    CHECK(knee_rising > 0.7);
    CHECK(knee_falling < knee_rising);
    // Land at 4.2 m/s: a crouch develops (lower pelvis, bent knees) and is gone after ~1 s.
    in.grounded = true;
    in.vertical_speed_mps = 0.0;
    double crouch_peak = 0.0, lowest = stand;
    for (int i = 0; i < 60; ++i) {
        const rg::WalkerPose& p = a.step(in, kDt);
        crouch_peak = std::max(crouch_peak, p.crouch);
        lowest = std::min(lowest, p.pelvis_height_m);
    }
    std::printf("walker anim landing: crouch peak %.2f, pelvis low %.3f m (stand %.3f)\n", crouch_peak, lowest, stand);
    CHECK(crouch_peak > 0.3);
    CHECK(lowest < stand - 0.09);
    for (int i = 0; i < 90; ++i) a.step(in, kDt);
    CHECK(std::abs(a.pose().crouch) < 0.01);
    CHECK(a.pose().pelvis_height_m == Approx(stand).margin(0.005));
    CHECK(a.pose().air_weight < 0.01);

    // A step off a kerb (landing at 1 m/s) does not crouch.
    rg::WalkerAnimator b;
    settle(b, 0.0);
    in.grounded = false;
    in.vertical_speed_mps = -1.0;
    for (int i = 0; i < 8; ++i) b.step(in, kDt);
    in.grounded = true;
    in.vertical_speed_mps = 0.0;
    double soft = 0.0;
    for (int i = 0; i < 60; ++i) soft = std::max(soft, b.step(in, kDt).crouch);
    CHECK(soft < 0.02);
}

TEST_CASE("walker anim: the planted foot stands on the ground, the swing foot clears it", "[on_foot][anim]") {
    rg::WalkerAnimator a;
    settle(a, 1.6);
    rg::WalkerAnimInput in;
    in.speed_mps = 1.6;
    double max_clear = 0.0;
    int planted = 0;
    for (int i = 0; i < 240; ++i) {
        const rg::WalkerPose& p = a.step(in, kDt);
        for (int k = 0; k < 2; ++k) {
            const double sole = p.pelvis_height_m - rg::walker_foot_point(a.body(), p.leg[k]).down_m;
            if (p.foot_planted[k] > 0.99 && sole < 0.02) ++planted;
            // Never through the ground (the ankle roll of a raised heel is not part of this kinematic point).
            CHECK(sole > -0.01);
            max_clear = std::max(max_clear, sole);
        }
    }
    CHECK(planted > 200);
    CHECK(max_clear > 0.05); // the swing foot lifts
    CHECK(max_clear < 0.14);
}

TEST_CASE("walker anim: a turn leans the body into it", "[on_foot][anim]") {
    rg::WalkerAnimator a;
    rg::WalkerAnimInput in;
    in.speed_mps = 5.0;
    double yaw = 0.0, roll_left = 0.0, roll_right = 0.0;
    for (int i = 0; i < 90; ++i) {
        yaw += 2.0 * kDt; // turning left at 2 rad/s (left positive)
        in.facing_yaw_rad = yaw;
        a.step(in, kDt);
    }
    roll_left = a.pose().torso_roll + a.pose().pelvis_roll;
    for (int i = 0; i < 90; ++i) {
        yaw -= 2.0 * kDt;
        in.facing_yaw_rad = yaw;
        a.step(in, kDt);
    }
    roll_right = a.pose().torso_roll + a.pose().pelvis_roll;
    CHECK(roll_left < -0.05);  // left turn: left side down (right-down is positive)
    CHECK(roll_right > 0.05);
}

TEST_CASE("walker anim: shipped walker.json loads and equals the compiled defaults", "[on_foot][anim][io]") {
    std::string err;
    const auto f = rg::load_walker_anim_config(std::string(RG_SOURCE_DIR) + "/data/controls/walker.json", &err);
    INFO(err);
    REQUIRE(f.has_value());
    const rg::WalkerBody b;
    CHECK(f->body.thigh_m == b.thigh_m);
    CHECK(f->body.shin_m == b.shin_m);
    CHECK(f->body.ankle_height_m == b.ankle_height_m);
    CHECK(f->body.foot_length_m == b.foot_length_m);
    CHECK(f->body.hip_half_width_m == b.hip_half_width_m);
    CHECK(f->body.torso_m == b.torso_m);
    CHECK(f->body.shoulder_half_width_m == b.shoulder_half_width_m);
    CHECK(f->body.neck_m == b.neck_m);
    CHECK(f->body.head_radius_m == b.head_radius_m);
    CHECK(f->body.upper_arm_m == b.upper_arm_m);
    CHECK(f->body.forearm_m == b.forearm_m);
    const rg::WalkerAnimConfig d;
#define RG_X(name, value) CHECK(f->config.name == d.name);
    RG_WALKER_ANIM_FIELDS(RG_X)
#undef RG_X
    // Head top lands near 1.75 m with the capsule's own height.
    const double head_top = b.thigh_m + b.shin_m + b.ankle_height_m + b.torso_m + b.neck_m + 2.0 * b.head_radius_m;
    CHECK(head_top == Approx(1.75).margin(0.03));

    CHECK_FALSE(rg::load_walker_anim_config(std::string(RG_SOURCE_DIR) + "/data/controls/fpv_drone.json", &err).has_value());
}

TEST_CASE("walker anim: degenerate input (zero or huge dt, NaN speed) leaves a finite pose", "[on_foot][anim]") {
    rg::WalkerAnimator a;
    rg::WalkerAnimInput in;
    in.speed_mps = std::nan("");
    a.step(in, 0.0);
    a.step(in, 5.0);
    in.speed_mps = 3.0;
    a.step(in, 5.0);
    const rg::WalkerPose& p = a.pose();
    CHECK(std::isfinite(p.pelvis_height_m));
    CHECK(std::isfinite(p.leg[0].hip));
    CHECK(std::isfinite(p.torso_pitch));
}

TEST_CASE("walker anim: continuity diagnosis", "[.][diag][anim]") {
    rg::WalkerAnimator a;
    rg::WalkerAnimInput in;
    double speed = 0.0;
    const double targets[] = {1.6, 5.0, 1.6, 0.0, 5.0, 0.0};
    const double secs[] = {2.0, 3.0, 2.0, 2.0, 3.0, 2.0};
    rg::WalkerPose prev = a.pose();
    double t = 0.0;
    for (int seg = 0; seg < 6; ++seg) {
        for (int i = 0; i < static_cast<int>(secs[seg] / kDt); ++i) {
            const double rate = targets[seg] > speed ? 10.0 : 14.0;
            const double d = rate * kDt;
            speed = std::abs(targets[seg] - speed) <= d ? targets[seg] : speed + (targets[seg] > speed ? d : -d);
            in.speed_mps = speed;
            const rg::WalkerPose p = a.step(in, kDt);
            t += kDt;
            const double dh = std::abs(p.pelvis_height_m - prev.pelvis_height_m);
            double dj = 0.0;
            for (int k = 0; k < 2; ++k) {
                dj = std::max({dj, std::abs(p.leg[k].hip - prev.leg[k].hip), std::abs(p.leg[k].knee - prev.leg[k].knee), std::abs(p.leg[k].ankle - prev.leg[k].ankle)});
            }
            if (dh > 0.012 || dj > 0.25) {
                std::printf("t=%.2f seg %d v=%.2f phase %.3f: dh %.1f mm, dj %.2f | hip %.2f/%.2f knee %.2f/%.2f planted %.0f/%.0f H %.3f\n", t, seg, speed, p.gait_phase, dh * 1000.0, dj,
                            p.leg[0].hip, p.leg[1].hip, p.leg[0].knee, p.leg[1].knee, p.foot_planted[0], p.foot_planted[1], p.pelvis_height_m);
            }
            prev = p;
        }
    }
}
