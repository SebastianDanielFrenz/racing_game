#include "rg_walker_animation.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <string>

namespace rg_godot {

godot::String RgWalkerAnimation::load_config(const godot::String& path) {
    std::string err;
    const godot::CharString utf8 = path.utf8();
    const auto f = rg::load_walker_anim_config(utf8.get_data(), &err);
    if (!f) return godot::String(err.c_str());
    animator_ = rg::WalkerAnimator(f->body, f->config);
    return godot::String();
}

void RgWalkerAnimation::reset() { animator_.reset(); }

godot::Dictionary RgWalkerAnimation::get_body() const {
    const rg::WalkerBody& b = animator_.body();
    godot::Dictionary d;
    d["thigh_m"] = b.thigh_m;
    d["shin_m"] = b.shin_m;
    d["ankle_height_m"] = b.ankle_height_m;
    d["foot_length_m"] = b.foot_length_m;
    d["hip_half_width_m"] = b.hip_half_width_m;
    d["torso_m"] = b.torso_m;
    d["shoulder_half_width_m"] = b.shoulder_half_width_m;
    d["neck_m"] = b.neck_m;
    d["head_radius_m"] = b.head_radius_m;
    d["upper_arm_m"] = b.upper_arm_m;
    d["forearm_m"] = b.forearm_m;
    return d;
}

godot::Dictionary RgWalkerAnimation::step(double speed_mps, double vertical_speed_mps, bool grounded, double yaw_rad,
                                          double dt) {
    rg::WalkerAnimInput in;
    in.speed_mps = speed_mps;
    in.vertical_speed_mps = vertical_speed_mps;
    in.grounded = grounded;
    in.facing_yaw_rad = yaw_rad;
    const rg::WalkerPose& p = animator_.step(in, dt);
    godot::Dictionary d;
    d["pelvis_height_m"] = p.pelvis_height_m;
    d["pelvis_lateral_m"] = p.pelvis_lateral_m;
    d["pelvis_yaw"] = p.pelvis_yaw;
    d["pelvis_roll"] = p.pelvis_roll;
    d["torso_pitch"] = p.torso_pitch;
    d["torso_yaw"] = p.torso_yaw;
    d["torso_roll"] = p.torso_roll;
    d["head_pitch"] = p.head_pitch;
    d["left_leg"] = godot::Vector3(static_cast<real_t>(p.leg[0].hip), static_cast<real_t>(p.leg[0].knee),
                                   static_cast<real_t>(p.leg[0].ankle));
    d["right_leg"] = godot::Vector3(static_cast<real_t>(p.leg[1].hip), static_cast<real_t>(p.leg[1].knee),
                                    static_cast<real_t>(p.leg[1].ankle));
    d["left_arm"] = godot::Vector3(static_cast<real_t>(p.arm[0].shoulder_pitch),
                                   static_cast<real_t>(p.arm[0].shoulder_roll), static_cast<real_t>(p.arm[0].elbow));
    d["right_arm"] = godot::Vector3(static_cast<real_t>(p.arm[1].shoulder_pitch),
                                    static_cast<real_t>(p.arm[1].shoulder_roll), static_cast<real_t>(p.arm[1].elbow));
    d["gait_phase"] = p.gait_phase;
    d["gait_weight"] = p.gait_weight;
    d["run_weight"] = p.run_weight;
    d["air_weight"] = p.air_weight;
    d["crouch"] = p.crouch;
    return d;
}

void RgWalkerAnimation::_bind_methods() {
    godot::ClassDB::bind_method(godot::D_METHOD("load_config", "path"), &RgWalkerAnimation::load_config);
    godot::ClassDB::bind_method(godot::D_METHOD("reset"), &RgWalkerAnimation::reset);
    godot::ClassDB::bind_method(godot::D_METHOD("get_body"), &RgWalkerAnimation::get_body);
    godot::ClassDB::bind_method(
        godot::D_METHOD("step", "speed_mps", "vertical_speed_mps", "grounded", "yaw_rad", "dt"),
        &RgWalkerAnimation::step);
}

} // namespace rg_godot
