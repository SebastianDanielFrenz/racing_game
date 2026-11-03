// rg_walker_animation.h - RgWalkerAnimation: binding of rg::WalkerAnimator (the procedural on-foot gait).
// Conversion only: the numbers come from rg_core, game/scripts/walker_model.gd copies them onto the meshes.
#pragma once

#include "rg/walker_anim.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/string.hpp>

namespace rg_godot {

class RgWalkerAnimation : public godot::RefCounted {
    GDCLASS(RgWalkerAnimation, godot::RefCounted)

public:
    // Loads the "body" and "animation" blocks of data/controls/walker.json (absolute path); "" = ok, else the error
    // and the built-in defaults stay.
    godot::String load_config(const godot::String& path);
    // Back to the standing pose (a new walker).
    void reset();
    // The body proportions in metres: thigh_m, shin_m, ankle_height_m, foot_length_m, hip_half_width_m, torso_m,
    // shoulder_half_width_m, neck_m, head_radius_m, upper_arm_m, forearm_m.
    godot::Dictionary get_body() const;
    // Advances by dt and returns the pose: pelvis_height_m, pelvis_lateral_m, pelvis_yaw, pelvis_roll, torso_pitch,
    // torso_yaw, torso_roll, head_pitch, left_leg / right_leg (Vector3 hip, knee, ankle), left_arm / right_arm (Vector3
    // shoulder_pitch, shoulder_roll, elbow), gait_phase, gait_weight, run_weight, air_weight, crouch. Angles in
    // radians, see rg/walker_anim.h for the sign conventions. `yaw_rad`: the facing yaw, left turn = positive.
    godot::Dictionary step(double speed_mps, double vertical_speed_mps, bool grounded, double yaw_rad, double dt);

protected:
    static void _bind_methods();

private:
    rg::WalkerAnimator animator_{};
};

} // namespace rg_godot
