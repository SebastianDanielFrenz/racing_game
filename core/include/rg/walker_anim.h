// rg/walker_anim.h — procedural animation of the on-foot person (display only,
// engine-neutral: no Godot type, no physics). Input: the walker's horizontal
// and vertical speed, grounded flag and facing yaw each frame (the numbers
// WalkerSnapshot already carries). Output: a WalkerPose - joint angles and a
// few body offsets - that any renderer applies to a simple humanoid whose
// proportions are WalkerBody (data/controls/walker.json "body"). The Godot
// side (game/scripts/walker_model.gd) only builds meshes and copies the pose
// onto them; a UE5 port would do the same.
//
// How it flows (the numbers are all data, "animation" block of walker.json):
//  - one gait phase drives both legs (right = left + half a cycle). The phase
//    advances by speed / stride(speed) per second. Each foot follows a PLACED
//    path under the pelvis: while it is on the ground (the duty fraction of the
//    cycle) it moves backwards under the body at exactly the body's speed, so
//    it cannot slide; in the swing it follows a Hermite curve that leaves and
//    arrives with that same velocity and lifts over a sin^2 arc. The pelvis
//    height is solved from the two feet (the foot that limits it, smoothly
//    blended, so a runner's flight phase lifts it by itself) and each leg is a
//    two-bone IK to its ankle, which gives the bob and the knee bend without
//    separate curves.
//  - walk -> run is a blend (run_weight, smoothstep over the speed band):
//    longer stride, deeper knee and elbow flexion, forward lean, bigger arm
//    swing; the bob inverts because the knees absorb the landing.
//  - the speed, the acceleration and the turn rate are low-passed before they
//    drive anything, so starting, stopping and turning never snap.
//  - air: a blended pose chosen by the vertical speed (tucked legs and raised
//    arms rising, reaching legs and wide arms falling); landing kicks a damped
//    spring (crouch) by the impact speed that bends hips and knees and lowers
//    the pelvis.
//
// Angle conventions (radians, every angle zero in the neutral standing pose;
// rig frame: x right, y up, z forward; "left/right" are the person's own):
//   hip           leg swings forward = positive
//   knee          flexion, shin swings backward = positive (>= 0)
//   ankle         foot rotation relative to the shin, toes up = positive
//   shoulder_pitch  arm swings forward = positive
//   shoulder_roll   arm lifts away from the body = positive (abduction)
//   elbow         flexion, forearm swings forward = positive (>= 0)
//   *_pitch (pelvis/torso/head)  leaning forward = positive
//   *_yaw         turning left (counter-clockwise from above) = positive
//   *_roll        right side down = positive
#pragma once

#include <optional>
#include <string>

namespace rg {

// Body proportions in metres: what the animation's leg kinematics need, plus
// the segment lengths the renderer lays its mesh out with. Standing hip height
// is thigh + shin + ankle height = 0.95 m; the head top ends near 1.75 m.
struct WalkerBody {
    double thigh_m = 0.44;
    double shin_m = 0.43;
    double ankle_height_m = 0.08;       // ankle joint above the sole
    double foot_length_m = 0.26;
    double hip_half_width_m = 0.10;     // pelvis centre to the hip joint
    double torso_m = 0.50;              // hip joint line to the shoulder line
    double shoulder_half_width_m = 0.21;
    double neck_m = 0.07;               // shoulder line to the head sphere's lower edge
    double head_radius_m = 0.11;
    double upper_arm_m = 0.29;
    double forearm_m = 0.26;
};

// One field list for the struct, the loader and the shipped-file test:
// X(name, default). Units are in the name; the comment says what it does.
#define RG_WALKER_ANIM_FIELDS(X)                                                                                      \
    /* gait: distance covered per full cycle (two steps) and how it scales with speed */                              \
    X(stride_walk_m, 1.4)                         /* stride at walk_ref_speed_mps (shrinks with sqrt(speed) below it) */\
    X(walk_ref_speed_mps, 1.6)                                                                                        \
    X(stride_run_m, 3.0)                          /* stride at run_ref_speed_mps */                                   \
    X(run_ref_speed_mps, 5.0)                                                                                         \
    X(run_blend_start_mps, 2.4)                   /* walk -> run blend band */                                        \
    X(run_blend_end_mps, 3.8)                                                                                         \
    X(gait_full_speed_mps, 0.25)                  /* the stride fades out below this speed (standing) */              \
    X(duty_walk, 0.6)                             /* fraction of the cycle a foot is on the ground (> 0.5: double support) */\
    X(duty_run, 0.3)                              /* < 0.5: a flight phase */                                         \
    X(lift_walk_m, 0.07)                          /* swing foot clearance */                                          \
    X(lift_run_m, 0.22)                                                                                               \
    X(toe_lift_m, 0.05)                           /* the heel rises this much at toe-off (walking) */                 \
    X(compress_walk, 0.05)                        /* stance leg length lost at mid-stance, fraction of the leg */     \
    X(compress_run, 0.14)                                                                                             \
    X(leg_slack, 0.004)                           /* the stance leg never quite straightens: knee stays near 8 degrees */\
    X(heel_strike_pitch_rad, 0.25)                /* foot toes-up at touch-down */                                    \
    X(toe_off_pitch_rad, -0.45)                   /* foot toes-down at toe-off */                                     \
    X(run_foot_pitch_scale, 0.5)                  /* runners land flatter */                                          \
    X(pelvis_smooth_per_m, 150.0)                 /* sharpness of the blend between the two feet limiting the pelvis height */\
    X(joint_response_per_s, 45.0)                 /* leg joints and pelvis height follow their targets with this lag rate */\
    X(flight_rise_m, 0.05)                        /* pelvis lift while both feet are in the air (running) */          \
    X(gait_blend_per_s, 4.0)                      /* how fast the walk <-> run blend follows the speed */             \
    X(pelvis_response_per_s, 25.0)                /* follow rate of the pelvis height (takes the kinks out of the foot switch) */\
    /* arms and torso */                                                                                              \
    X(arm_swing_walk_rad, 0.45)                                                                                       \
    X(arm_swing_run_rad, 0.95)                                                                                        \
    X(elbow_walk_rad, 0.22)                                                                                           \
    X(elbow_run_rad, 1.45)                                                                                            \
    X(elbow_swing_rad, 0.3)                       /* extra flexion while the arm swings forward */                    \
    X(arm_abduction_rad, 0.07)                                                                                        \
    X(torso_pitch_walk_rad, 0.04)                                                                                     \
    X(torso_pitch_run_rad, 0.24)                                                                                      \
    X(torso_twist_walk_rad, 0.07)                 /* pelvis yaw swing; the torso counter-rotates by 2.4x */           \
    X(torso_twist_run_rad, 0.16)                                                                                      \
    X(pelvis_sway_walk_m, 0.018)                  /* lateral shift over the stance leg */                             \
    X(pelvis_sway_run_m, 0.008)                                                                                       \
    X(hip_drop_rad, 0.035)                        /* pelvis roll toward the swing leg */                              \
    X(head_stabilise, 0.7)                        /* how much of the torso pitch the head cancels */                  \
    /* leaning into acceleration and turns */                                                                         \
    X(accel_lean_gain, 0.02)                      /* rad of forward lean per m/s^2 */                                 \
    X(accel_lean_max_rad, 0.18)                                                                                       \
    X(turn_lean_gain, 0.5)                        /* fraction of the centripetal lean atan(v*w/g) applied */          \
    X(turn_lean_max_rad, 0.28)                                                                                        \
    /* idle */                                                                                                        \
    X(breath_hz, 0.25)                                                                                                \
    X(breath_rad, 0.012)                                                                                              \
    X(idle_shift_hz, 0.08)                        /* slow weight shift */                                             \
    X(idle_shift_m, 0.01)                                                                                             \
    /* smoothing (first-order rates, 1/s) */                                                                          \
    X(speed_response_per_s, 12.0)                                                                                     \
    X(accel_response_per_s, 7.0)                                                                                      \
    X(turn_response_per_s, 9.0)                                                                                       \
    X(air_in_per_s, 16.0)                                                                                             \
    X(air_out_per_s, 14.0)                                                                                            \
    /* air pose (rising -> falling by vertical speed) */                                                              \
    X(air_vz_ref_mps, 3.0)                                                                                            \
    X(air_lead_hip_rise_rad, 0.95)                                                                                    \
    X(air_lead_knee_rise_rad, 1.25)                                                                                   \
    X(air_trail_hip_rise_rad, -0.2)                                                                                   \
    X(air_trail_knee_rise_rad, 1.05)                                                                                  \
    X(air_lead_hip_fall_rad, 0.35)                                                                                    \
    X(air_lead_knee_fall_rad, 0.4)                                                                                    \
    X(air_trail_hip_fall_rad, 0.05)                                                                                   \
    X(air_trail_knee_fall_rad, 0.3)                                                                                   \
    X(air_standing_hip_rad, 0.4)                  /* a standing jump keeps both legs together at this hip angle */    \
    X(air_lead_speed_mps, 3.0)                    /* horizontal speed at which the legs are fully split (lead/trail) */\
    X(air_arm_pitch_rise_rad, 1.3)                                                                                    \
    X(air_arm_pitch_fall_rad, 0.35)                                                                                   \
    X(air_arm_roll_rise_rad, 0.55)                                                                                    \
    X(air_arm_roll_fall_rad, 1.0)                                                                                     \
    X(air_elbow_rad, 0.45)                                                                                            \
    X(air_torso_pitch_rad, 0.1)                                                                                       \
    X(takeoff_push_s, 0.16)                       /* the feet point down and the legs stay long this long after take-off */\
    X(takeoff_ankle_rad, -0.75)                                                                                       \
    /* landing spring */                                                                                              \
    X(land_min_speed_mps, 1.2)                    /* softer impacts do not crouch */                                  \
    X(land_ref_speed_mps, 6.0)                    /* impact that gives a full crouch */                               \
    X(land_kick, 34.0)                            /* crouch velocity (1/s) per unit of normalised impact */           \
    X(land_period_s, 0.38)                                                                                            \
    X(land_damping, 0.75)                                                                                             \
    X(land_max, 1.0)                                                                                                  \
    X(land_drop_m, 0.3)                           /* pelvis drop at full crouch (the legs bend through the IK) */     \
    X(land_torso_rad, 0.35)                                                                                           \
    X(land_arm_rad, 0.55)

struct WalkerAnimConfig {
#define RG_X(name, value) double name = value;
    RG_WALKER_ANIM_FIELDS(RG_X)
#undef RG_X
};

// Loads the "body" and "animation" blocks of data/controls/walker.json
// (rg.walker/1). Every key is required, unknown keys are rejected; nullopt +
// *err on any problem. (The "movement" block is rg/walker.h's, "model" is the
// renderer's own.)
struct WalkerAnimFile {
    WalkerBody body;
    WalkerAnimConfig config;
};
[[nodiscard]] std::optional<WalkerAnimFile> load_walker_anim_config(const std::string& path, std::string* err);

struct WalkerAnimInput {
    double speed_mps = 0.0;           // horizontal speed
    double vertical_speed_mps = 0.0;  // up positive
    bool grounded = true;
    double facing_yaw_rad = 0.0;      // any fixed convention; only its change per frame is used (left turn = positive)
};

struct WalkerLegPose {
    double hip = 0.0, knee = 0.0, ankle = 0.0;
};
struct WalkerArmPose {
    double shoulder_pitch = 0.0, shoulder_roll = 0.0, elbow = 0.0;
};

struct WalkerPose {
    double pelvis_height_m = 0.95;   // hip joint line above the sole plane (the walker's feet position)
    double pelvis_lateral_m = 0.0;   // right positive
    double pelvis_yaw = 0.0, pelvis_roll = 0.0;
    double torso_pitch = 0.0, torso_yaw = 0.0, torso_roll = 0.0; // relative to the pelvis
    double head_pitch = 0.0;                                      // relative to the torso
    WalkerLegPose leg[2];            // [0] left, [1] right
    WalkerArmPose arm[2];
    // Diagnostics the renderer may ignore.
    double gait_phase = 0.0;         // 0..1, the left leg's cycle
    double foot_planted[2] = {1.0, 1.0}; // 1 while that foot is on the ground (stance), 0 in the swing
    double gait_weight = 0.0;        // 0 standing, 1 walking/running
    double run_weight = 0.0;
    double air_weight = 0.0;
    double crouch = 0.0;
};

// The ankle's forward offset from the hip and its drop below the hip, from the
// leg angles and body proportions (the same kinematics the pelvis height uses).
struct WalkerFootPoint {
    double forward_m = 0.0;
    double down_m = 0.0; // hip joint to the SOLE (includes the ankle height)
};
[[nodiscard]] WalkerFootPoint walker_foot_point(const WalkerBody& body, const WalkerLegPose& leg);

class WalkerAnimator {
public:
    explicit WalkerAnimator(const WalkerBody& body = {}, const WalkerAnimConfig& config = {});
    // Back to the standing pose (a new walker).
    void reset();
    // Advances by dt (clamped to [0, 0.1]) and returns the pose.
    const WalkerPose& step(const WalkerAnimInput& input, double dt);
    [[nodiscard]] const WalkerPose& pose() const { return pose_; }
    [[nodiscard]] const WalkerBody& body() const { return body_; }
    [[nodiscard]] const WalkerAnimConfig& config() const { return config_; }
    // Stride length (metres per full cycle) the gait uses at `speed_mps`.
    [[nodiscard]] double stride_m(double speed_mps) const;
    [[nodiscard]] double run_weight_at(double speed_mps) const;
    [[nodiscard]] double stride_for(double speed_mps, double run_weight) const;

private:
    WalkerBody body_;
    WalkerAnimConfig config_;
    WalkerPose pose_;
    double phase_ = 0.0;        // cycles
    double speed_ = 0.0;        // smoothed horizontal speed
    double prev_speed_in_ = 0.0;
    double accel_ = 0.0;        // smoothed horizontal acceleration
    double yaw_rate_ = 0.0;     // smoothed, left positive
    double prev_yaw_ = 0.0;
    bool have_prev_ = false;
    double air_ = 0.0;
    double air_time_ = 0.0;
    bool was_grounded_ = true;
    double last_vz_ = 0.0;
    double lead_ = 1.0;         // which leg leads in the air: +1 left, -1 right (decided at take-off)
    double crouch_ = 0.0, crouch_vel_ = 0.0;
    double clock_ = 0.0;        // idle motion time
    double h_smooth_ = 0.95;    // followed pelvis height on the ground
    double rw_ = 0.0;           // followed walk -> run weight
};

} // namespace rg
