#include "rg/walker_anim.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

namespace rg {

namespace {

constexpr double kPi = 3.141592653589793;
constexpr double kGravity = 9.81;

double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
double lerp(double a, double b, double t) { return a + (b - a) * t; }
double smoothstep(double t) {
    t = clampd(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}
double wrap_pi(double a) { return std::remainder(a, 2.0 * kPi); }

// Names and members of every WalkerBody / WalkerAnimConfig field, for the loader.
struct BodyField {
    const char* name;
    double WalkerBody::*member;
};
constexpr BodyField kBodyFields[] = {
    {"thigh_m", &WalkerBody::thigh_m},
    {"shin_m", &WalkerBody::shin_m},
    {"ankle_height_m", &WalkerBody::ankle_height_m},
    {"foot_length_m", &WalkerBody::foot_length_m},
    {"hip_half_width_m", &WalkerBody::hip_half_width_m},
    {"torso_m", &WalkerBody::torso_m},
    {"shoulder_half_width_m", &WalkerBody::shoulder_half_width_m},
    {"neck_m", &WalkerBody::neck_m},
    {"head_radius_m", &WalkerBody::head_radius_m},
    {"upper_arm_m", &WalkerBody::upper_arm_m},
    {"forearm_m", &WalkerBody::forearm_m},
};

struct AnimField {
    const char* name;
    double WalkerAnimConfig::*member;
};
constexpr AnimField kAnimFields[] = {
#define RG_X(name, value) {#name, &WalkerAnimConfig::name},
    RG_WALKER_ANIM_FIELDS(RG_X)
#undef RG_X
};

template <typename Field, typename Struct>
bool read_block(const detail::json& root, const char* block, const Field* fields, std::size_t count, Struct& out,
                std::string* err) {
    const auto it = root.find(block);
    if (it == root.end() || !it->is_object()) {
        if (err) *err = std::string("walker: missing '") + block + "' object";
        return false;
    }
    for (const auto& kv : it->items()) {
        bool known = false;
        for (std::size_t i = 0; i < count; ++i) known = known || kv.key() == fields[i].name;
        if (!known) {
            if (err) *err = std::string("walker: unknown key '") + block + "." + kv.key() + "'";
            return false;
        }
    }
    for (std::size_t i = 0; i < count; ++i) {
        double v = 0.0;
        if (!detail::get_number(*it, fields[i].name, v) || !std::isfinite(v)) {
            if (err) *err = std::string("walker: '") + block + "." + fields[i].name + "' must be a finite number";
            return false;
        }
        out.*(fields[i].member) = v;
    }
    return true;
}

} // namespace

std::optional<WalkerAnimFile> load_walker_anim_config(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) {
        if (err) *err = "walker: cannot read " + path;
        return std::nullopt;
    }
    const auto root = detail::parse_json(*text);
    if (!root || !root->is_object()) {
        if (err) *err = "walker: " + path + " is not a JSON object";
        return std::nullopt;
    }
    std::string format;
    if (!detail::get_string(*root, "format", format) || format != "rg.walker/1") {
        if (err) *err = "walker: format must be \"rg.walker/1\"";
        return std::nullopt;
    }
    WalkerAnimFile f;
    if (!read_block(*root, "body", kBodyFields, std::size(kBodyFields), f.body, err) ||
        !read_block(*root, "animation", kAnimFields, std::size(kAnimFields), f.config, err)) {
        return std::nullopt;
    }
    const WalkerBody& b = f.body;
    const WalkerAnimConfig& c = f.config;
    for (const BodyField& bf : kBodyFields) {
        if (!(b.*(bf.member) > 0.0)) {
            if (err) *err = std::string("walker: 'body.") + bf.name + "' must be positive";
            return std::nullopt;
        }
    }
    if (!(c.stride_walk_m > 0.0 && c.stride_run_m > 0.0 && c.walk_ref_speed_mps > 0.0 && c.run_ref_speed_mps > 0.0 &&
          c.gait_full_speed_mps > 0.0 && c.air_vz_ref_mps > 0.0 && c.air_lead_speed_mps > 0.0 && c.pelvis_smooth_per_m > 0.0)) {
        if (err) *err = "walker: strides, reference speeds, gait_full_speed_mps, air_vz_ref_mps, air_lead_speed_mps and pelvis_smooth_per_m must be positive";
        return std::nullopt;
    }
    if (!(c.run_blend_end_mps > c.run_blend_start_mps && c.run_blend_start_mps >= 0.0)) {
        if (err) *err = "walker: run_blend_end_mps must exceed run_blend_start_mps >= 0";
        return std::nullopt;
    }
    if (!(c.land_period_s > 0.0 && c.land_damping >= 0.0 && c.land_damping < 1.0 && c.land_ref_speed_mps > c.land_min_speed_mps)) {
        if (err) *err = "walker: land_period_s > 0, 0 <= land_damping < 1 and land_ref_speed_mps > land_min_speed_mps required";
        return std::nullopt;
    }
    return f;
}

WalkerFootPoint walker_foot_point(const WalkerBody& body, const WalkerLegPose& leg) {
    const double thigh = leg.hip;
    const double shin = leg.hip - leg.knee;
    WalkerFootPoint p;
    p.forward_m = body.thigh_m * std::sin(thigh) + body.shin_m * std::sin(shin);
    p.down_m = body.thigh_m * std::cos(thigh) + body.shin_m * std::cos(shin) + body.ankle_height_m;
    return p;
}

WalkerAnimator::WalkerAnimator(const WalkerBody& body, const WalkerAnimConfig& config)
    : body_(body), config_(config) {
    reset();
}

void WalkerAnimator::reset() {
    pose_ = WalkerPose{};
    pose_.pelvis_height_m = body_.thigh_m + body_.shin_m + body_.ankle_height_m;
    phase_ = 0.0;
    speed_ = prev_speed_in_ = accel_ = yaw_rate_ = prev_yaw_ = 0.0;
    have_prev_ = false;
    air_ = air_time_ = 0.0;
    was_grounded_ = true;
    last_vz_ = 0.0;
    lead_ = 1.0;
    crouch_ = crouch_vel_ = 0.0;
    clock_ = 0.0;
    h_smooth_ = pose_.pelvis_height_m;
    rw_ = 0.0;
}

double WalkerAnimator::run_weight_at(double v) const {
    return smoothstep((v - config_.run_blend_start_mps) / (config_.run_blend_end_mps - config_.run_blend_start_mps));
}

double WalkerAnimator::stride_m(double v) const { return stride_for(v, run_weight_at(v)); }

double WalkerAnimator::stride_for(double v, double run_weight) const {
    const WalkerAnimConfig& c = config_;
    const double sw = c.stride_walk_m * std::sqrt(clampd(v / c.walk_ref_speed_mps, 0.0, 3.0));
    const double sr = c.stride_run_m * std::sqrt(clampd(v / c.run_ref_speed_mps, 0.0, 3.0));
    return lerp(sw, sr, run_weight);
}

const WalkerPose& WalkerAnimator::step(const WalkerAnimInput& in, double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) return pose_;
    dt = std::min(dt, 0.1);
    const WalkerAnimConfig& c = config_;
    const WalkerPose prev = pose_;
    clock_ += dt;
    const auto follow = [dt](double rate) { return 1.0 - std::exp(-rate * dt); };

    // --- smoothed motion inputs
    const double v_in = std::isfinite(in.speed_mps) ? std::max(0.0, in.speed_mps) : 0.0;
    speed_ += (v_in - speed_) * follow(c.speed_response_per_s);
    accel_ += ((v_in - prev_speed_in_) / dt - accel_) * follow(c.accel_response_per_s);
    prev_speed_in_ = v_in;
    if (have_prev_) {
        yaw_rate_ += (wrap_pi(in.facing_yaw_rad - prev_yaw_) / dt - yaw_rate_) * follow(c.turn_response_per_s);
    }
    prev_yaw_ = in.facing_yaw_rad;
    have_prev_ = true;

    // --- take-off / landing events
    const bool grounded = in.grounded;
    if (was_grounded_ && !grounded) {
        air_time_ = 0.0;
        lead_ = std::cos(2.0 * kPi * phase_) >= 0.0 ? 1.0 : -1.0; // the leg that is swinging forward leads
    }
    if (!was_grounded_ && grounded) {
        const double impact = std::max(0.0, -last_vz_);
        const double n = clampd((impact - c.land_min_speed_mps) / (c.land_ref_speed_mps - c.land_min_speed_mps), 0.0, 1.0);
        crouch_vel_ += c.land_kick * n;
    }
    was_grounded_ = grounded;
    if (!grounded) {
        air_time_ += dt;
        last_vz_ = in.vertical_speed_mps;
    }
    air_ += ((grounded ? 0.0 : 1.0) - air_) * follow(grounded ? c.air_out_per_s : c.air_in_per_s);
    air_ = clampd(air_, 0.0, 1.0);

    // --- landing spring (semi-implicit Euler in sub-steps: omega*dt can exceed 1)
    {
        const double omega = 2.0 * kPi / c.land_period_s;
        const int n = std::max(1, static_cast<int>(std::ceil(dt / 0.004)));
        const double h = dt / n;
        for (int i = 0; i < n; ++i) {
            crouch_vel_ += (-omega * omega * crouch_ - 2.0 * c.land_damping * omega * crouch_vel_) * h;
            crouch_ += crouch_vel_ * h;
        }
        crouch_ = clampd(crouch_, -0.05, c.land_max);
    }

    // --- gait phase (frozen in the air so a landing carries on from the take-off phase)
    // The walk <-> run blend follows the speed with a lag: at a fixed phase a changing duty
    // factor moves a planted foot, so it must not change faster than a step can follow.
    rw_ += (run_weight_at(speed_) - rw_) * follow(c.gait_blend_per_s);
    const double rw = rw_;
    const double gw = smoothstep(speed_ / c.gait_full_speed_mps);
    const double stride = std::max(0.05, stride_for(speed_, rw));
    if (grounded) phase_ = std::fmod(phase_ + speed_ / stride * dt, 1.0);
    const double phi = 2.0 * kPi * phase_;

    // --- grounded pose: each ankle follows a placed path under the pelvis, the pelvis
    // height comes from the feet, each leg is a two-bone IK to its ankle.
    const double leg_len = body_.thigh_m + body_.shin_m;
    const double S = stride * gw;                               // stride in effect (0 standing)
    // The duty factor drops early in the blend (sqrt): the stance excursion duty*stride/2 would
    // otherwise swell to 0.5 m around 3.5 m/s and bend the hips far past a natural reach.
    const double duty = lerp(c.duty_walk, c.duty_run, std::sqrt(rw));
    const double lift = lerp(c.lift_walk_m, c.lift_run_m, rw) * gw;
    const double toe_lift = c.toe_lift_m * (1.0 - rw) * gw;
    const double compress = lerp(c.compress_walk, c.compress_run, rw) * gw;
    const double pitch_scale = (1.0 - (1.0 - c.run_foot_pitch_scale) * rw) * gw;
    const double half = 0.5 * duty * S;                         // ankle excursion either side of the pelvis
    struct Placed {
        double x = 0.0, y = 0.0, pitch = 0.0, stance_sin = 0.0, clear = 0.0;
        bool stance = true;
    };
    const auto place = [&](double u) {
        Placed f;
        if (u < duty) {
            const double q = u / duty;
            f.x = half - 2.0 * half * q;
            f.y = body_.ankle_height_m + toe_lift * smoothstep((q - 0.7) / 0.3);
            f.pitch = c.heel_strike_pitch_rad * (1.0 - smoothstep(q / 0.25)) +
                      c.toe_off_pitch_rad * smoothstep((q - 0.65) / 0.35);
            f.stance_sin = std::sin(kPi * q);
            f.stance = true;
        } else {
            const double q = (u - duty) / (1.0 - duty);
            const double m = -S * (1.0 - duty); // leaves and arrives at the stance speed: no slide at touch-down
            const double q2 = q * q, q3 = q2 * q;
            f.x = (2.0 * q3 - 3.0 * q2 + 1.0) * -half + (q3 - 2.0 * q2 + q) * m + (-2.0 * q3 + 3.0 * q2) * half +
                  (q3 - q2) * m;
            const double sn = std::sin(kPi * q);
            f.clear = lift * sn * sn;
            f.y = body_.ankle_height_m + f.clear + toe_lift * (1.0 - smoothstep(q / 0.25));
            f.pitch = lerp(c.toe_off_pitch_rad, c.heel_strike_pitch_rad, smoothstep(q));
            f.stance = false;
        }
        f.pitch *= pitch_scale;
        return f;
    };
    const double u0 = std::fmod(phase_, 1.0);
    const Placed feet[2] = {place(u0), place(std::fmod(u0 + 0.5, 1.0))};

    // Pelvis height above the sole plane: the foot that limits it (smooth minimum of the
    // two). A stance leg is a little shorter at mid-stance (compress).
    double reach[2];
    for (int side = 0; side < 2; ++side) {
        const double t = half > 1.0e-6 ? feet[side].x / half : 0.0;
        const double leff = leg_len * (1.0 - c.leg_slack * gw - compress * std::max(0.0, 1.0 - t * t));
        // A foot that is clearly in the air does not limit the pelvis (it may lead with a straight
        // leg); with both feet up (a runner's flight) the pelvis rises by flight_rise_m.
        const double airborne = smoothstep(feet[side].clear / 0.04);
        reach[side] = feet[side].y + std::sqrt(std::max(0.0, leff * leff - feet[side].x * feet[side].x)) +
                      c.flight_rise_m * airborne;
    }
    // Smooth minimum that equals the value where both are equal and the minimum plus eps far
    // apart (eps = 1 / pelvis_smooth_per_m): no bias at a standstill, no kink at the switch.
    const double eps = 1.0 / c.pelvis_smooth_per_m;
    const double dr = reach[0] - reach[1];
    const double h_target = 0.5 * (reach[0] + reach[1]) - std::sqrt(0.25 * dr * dr + eps * eps) + eps -
                            crouch_ * c.land_drop_m;
    // A first-order follow takes the last kinks out of the height (a foot that lands moves the
    // limit fast); the legs are allowed to be a few millimetres over- or under-stretched meanwhile.
    h_smooth_ += (h_target - h_smooth_) * follow(c.pelvis_response_per_s);
    const double h_ground = h_smooth_;

    WalkerPose g; // grounded pose
    double foot_world_g[2];
    for (int side = 0; side < 2; ++side) {
        // Two-bone IK, knee in front.
        const double x = feet[side].x;
        const double drop = h_ground - feet[side].y;
        double d = std::sqrt(x * x + drop * drop);
        d = clampd(d, std::abs(body_.thigh_m - body_.shin_m) + 1.0e-3, leg_len - 1.0e-4);
        const double knee = kPi - std::acos(clampd((body_.thigh_m * body_.thigh_m + body_.shin_m * body_.shin_m - d * d) /
                                                       (2.0 * body_.thigh_m * body_.shin_m), -1.0, 1.0));
        const double bend = std::acos(clampd((body_.thigh_m * body_.thigh_m + d * d - body_.shin_m * body_.shin_m) /
                                                 (2.0 * body_.thigh_m * d), -1.0, 1.0));
        g.leg[side].hip = std::atan2(x, drop) + bend;
        g.leg[side].knee = knee;
        foot_world_g[side] = feet[side].pitch;
        g.foot_planted[side] = feet[side].stance ? 1.0 : 0.0;

        // Arms swing against the leg on their side: forward while that foot is back.
        const double fwd = half > 1.0e-6 ? clampd(x / half, -1.0, 1.0) : 0.0;
        const double arm_amp = lerp(c.arm_swing_walk_rad, c.arm_swing_run_rad, rw) * gw;
        g.arm[side].shoulder_pitch = -arm_amp * fwd;
        g.arm[side].elbow = gw * lerp(c.elbow_walk_rad, c.elbow_run_rad, rw) +
                            c.elbow_swing_rad * std::max(0.0, g.arm[side].shoulder_pitch);
        g.arm[side].shoulder_roll = c.arm_abduction_rad + 0.04 * rw;
    }
    // Left foot ahead of the right = +1.
    const double lead = half > 1.0e-6 ? clampd((feet[0].x - feet[1].x) / (2.0 * half), -1.0, 1.0) : 0.0;
    const double twist = lerp(c.torso_twist_walk_rad, c.torso_twist_run_rad, rw) * gw;
    const double sway = lerp(c.pelvis_sway_walk_m, c.pelvis_sway_run_m, rw) * gw;
    // Weight over the right foot minus over the left (half-sine through each stance).
    const double over = (feet[1].stance ? feet[1].stance_sin : 0.0) - (feet[0].stance ? feet[0].stance_sin : 0.0);
    g.pelvis_yaw = -twist * lead;                 // the left hip forward turns the pelvis clockwise from above
    g.torso_yaw = 2.4 * twist * lead;
    g.pelvis_roll = -c.hip_drop_rad * gw * over;  // the swing side drops
    g.torso_roll = 0.5 * c.hip_drop_rad * gw * over;
    g.pelvis_lateral_m = sway * over + c.idle_shift_m * (1.0 - gw) * std::sin(2.0 * kPi * c.idle_shift_hz * clock_);
    g.torso_pitch = gw * lerp(c.torso_pitch_walk_rad, c.torso_pitch_run_rad, rw) +
                    0.015 * rw * gw * std::sin(2.0 * phi) +
                    c.breath_rad * (1.0 - gw) * std::sin(2.0 * kPi * c.breath_hz * clock_);
    g.torso_pitch += clampd(accel_ * c.accel_lean_gain, -c.accel_lean_max_rad, c.accel_lean_max_rad);

    // --- air pose
    WalkerPose a;
    double foot_world_a[2];
    {
        const double f = clampd(in.vertical_speed_mps / c.air_vz_ref_mps, -1.0, 1.0);
        const double rise = smoothstep(0.5 + 0.5 * f); // 1 rising, 0 falling
        const double lead_amt = clampd(speed_ / c.air_lead_speed_mps, 0.0, 1.0);
        const double lead_hip = lerp(c.air_lead_hip_fall_rad, c.air_lead_hip_rise_rad, rise);
        const double lead_knee = lerp(c.air_lead_knee_fall_rad, c.air_lead_knee_rise_rad, rise);
        const double trail_hip = lerp(c.air_trail_hip_fall_rad, c.air_trail_hip_rise_rad, rise);
        const double trail_knee = lerp(c.air_trail_knee_fall_rad, c.air_trail_knee_rise_rad, rise);
        const double stand_hip = c.air_standing_hip_rad * (0.5 + 0.5 * rise);
        const double stand_knee = 0.5 * (lead_knee + trail_knee);
        const double push = std::max(0.0, 1.0 - air_time_ / c.takeoff_push_s) * (in.vertical_speed_mps > 0.0 ? 1.0 : 0.0);
        for (int side = 0; side < 2; ++side) {
            const bool is_lead = (side == 0) == (lead_ > 0.0);
            a.leg[side].hip = lerp(stand_hip, is_lead ? lead_hip : trail_hip, lead_amt);
            a.leg[side].knee = lerp(stand_knee, is_lead ? lead_knee : trail_knee, lead_amt) * (1.0 - 0.6 * push);
            foot_world_a[side] = lerp(-0.30 * (1.0 - rise) - 0.15, c.takeoff_ankle_rad, push);
            a.arm[side].shoulder_pitch = lerp(c.air_arm_pitch_fall_rad, c.air_arm_pitch_rise_rad, rise) +
                                         0.3 * lead_amt * (is_lead ? -1.0 : 1.0);
            a.arm[side].shoulder_roll = lerp(c.air_arm_roll_fall_rad, c.air_arm_roll_rise_rad, rise);
            a.arm[side].elbow = c.air_elbow_rad;
        }
        a.torso_pitch = c.air_torso_pitch_rad * (0.5 + 0.5 * lead_amt);
    }

    // --- blend ground and air
    WalkerPose& p = pose_;
    double foot_world[2];
    for (int side = 0; side < 2; ++side) {
        p.leg[side].hip = lerp(g.leg[side].hip, a.leg[side].hip, air_);
        p.leg[side].knee = lerp(g.leg[side].knee, a.leg[side].knee, air_);
        foot_world[side] = lerp(foot_world_g[side], foot_world_a[side], air_) * (1.0 - 0.8 * clampd(crouch_, 0.0, 1.0));
        p.leg[side].ankle = foot_world[side] - (p.leg[side].hip - p.leg[side].knee);
        p.arm[side].shoulder_pitch =
            lerp(g.arm[side].shoulder_pitch, a.arm[side].shoulder_pitch, air_) + crouch_ * c.land_arm_rad;
        p.arm[side].shoulder_roll = lerp(g.arm[side].shoulder_roll, a.arm[side].shoulder_roll, air_);
        p.arm[side].elbow = lerp(g.arm[side].elbow, a.arm[side].elbow, air_);
        p.foot_planted[side] = g.foot_planted[side] * (1.0 - air_);
    }
    p.torso_pitch = lerp(g.torso_pitch, a.torso_pitch, air_) + crouch_ * c.land_torso_rad;
    p.torso_yaw = g.torso_yaw * (1.0 - air_);
    p.pelvis_yaw = g.pelvis_yaw * (1.0 - air_);
    p.pelvis_lateral_m = g.pelvis_lateral_m * (1.0 - air_);

    // Lean into a turn: centripetal angle atan(v*w/g), split between pelvis and torso.
    const double lean = -clampd(std::atan(speed_ * yaw_rate_ / kGravity) * c.turn_lean_gain, -c.turn_lean_max_rad,
                                c.turn_lean_max_rad) * (1.0 - air_);
    p.pelvis_roll = g.pelvis_roll * (1.0 - air_) + 0.6 * lean;
    p.torso_roll = g.torso_roll * (1.0 - air_) + 0.4 * lean;
    p.head_pitch = -c.head_stabilise * p.torso_pitch;

    // Pelvis height: from the feet on the ground, from the hanging legs in the air (the lowest
    // sole is the feet position of the walker).
    const double d0 = walker_foot_point(body_, a.leg[0]).down_m;
    const double d1 = walker_foot_point(body_, a.leg[1]).down_m;
    p.pelvis_height_m = lerp(h_ground, std::max(d0, d1), air_);

    // Leg joints and the pelvis height follow their targets with a short lag: it takes the
    // last single-frame pops out of the IK (a leg reaching its full length, a foot switch).
    const double lf = follow(c.joint_response_per_s);
    for (int side = 0; side < 2; ++side) {
        p.leg[side].hip = prev.leg[side].hip + (p.leg[side].hip - prev.leg[side].hip) * lf;
        p.leg[side].knee = prev.leg[side].knee + (p.leg[side].knee - prev.leg[side].knee) * lf;
        p.leg[side].ankle = prev.leg[side].ankle + (p.leg[side].ankle - prev.leg[side].ankle) * lf;
    }
    p.pelvis_height_m = prev.pelvis_height_m + (p.pelvis_height_m - prev.pelvis_height_m) * lf;

    p.gait_phase = phase_;
    p.gait_weight = gw;
    p.run_weight = rw;
    p.air_weight = air_;
    p.crouch = crouch_;
    return p;
}

} // namespace rg
