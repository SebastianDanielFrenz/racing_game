// godot_ext/src/rg_simulation.h — RgSimulation: the thin godot::Node
// wrapper around rg::Session (core/include/rg/session.h). Mirrors
// physics_sim's own adapters/godot/src/ps_simulation.h in SHAPE (a Node
// exposing simulation state as Godot-native types/Dictionaries to
// GDScript) but is deliberately much smaller - R0 scope is one ground body,
// one car_sedan-shaped vehicle, no terrain streaming, no articulations, no
// debug draw (the chassis pose is render-time interpolated on the sim's nominal
// clock - see render_chassis_pose; other bodies still read the latest tick).
//
// Every ps::/rg:: type crossing into a godot:: type happens in THIS file
// (plus frame_convert.h) - the engine-neutral/Godot boundary PLAN.md 11.1
// draws, mirrored from physics_sim's own P2 report.

#pragma once

#include "rg/dashboard_info.h"
#include "rg/building_footprints.h"
#include "rg/camera_math.h"
#include "rg/player_mode.h"
#include "rg/session.h"
#include "rg/smoke_collision.h"
#include "rg/telemetry_model.h"
#include "rg/tyre_smoke.h"
#include "rg/tyre_spray.h"
#include "rg/world_config.h"
#include "rg/world_terrain.h"
#include "rg/weather_cheat.h"
#include "rg/weather_sync.h"
#include "rg/wet_look.h"
#include "rg/snow_look.h"
#include "rg_sky.h"

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include "vehicle_voice.h"
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace rg_godot {

class RgTerrainView; // shared_world_terrain() friend access, see below
class RgNavigation;  // ditto (R4 route planner / minimap)

// R6: what the garage tells the next vehicle load (see RgSimulation::set_vehicle_overrides).
struct VehicleOverrides {
    bool has_chassis = false;
    ps::real chassis_mass_kg = 1500.0;
    ps::Vec3 chassis_half_extents{2.0, 0.4, 0.15};
    ps::real chassis_z_m = 0.6;
    std::string chassis_collision_path; // catalog chassis.collision, absolute; empty = the box
    std::string engine_map_cache_dir;
    std::string turbo_map_extension_path; // "" = stage maps are used as loaded
    std::string damage_config_path;       // data/vehicles/damage.json ("" = no damage model)
    std::string damage_state_path;        // <user dir>/garage/damage/<id>.json (may not exist: a healthy car)
    bool damage_enabled = true;           // difficulty.mechanical_damage (RgSimulation::set_damage_enabled)
    bool tyre_wear = true;                // difficulty.tyre_wear (RgSimulation::set_tyre_wear), read when the next world loads
    double tyre_wear_multiplier = 20.0;   // difficulty.tyre_wear_multiplier
    double tyre_wear_visual_scale = 1.0;  // difficulty.tyre_wear_visual_scale
    bool tyre_wear_zones = true;          // difficulty.tyre_wear_zones
};

class RgSimulation : public godot::Node {
    GDCLASS(RgSimulation, godot::Node)

public:
    RgSimulation() = default;
    void set_rolling_resistance_model(const godot::String& model);
    void set_aero_map_selection_path(const godot::String& path);
    // Engine inputs publish on physics ticks; native output never reads the world.
    godot::Dictionary start_engine_audio();
    void stop_engine_audio();
    void update_engine_audio();
    bool connect_engine_audio_spatial(godot::Object* spatial, int latency_ms);
    godot::PackedFloat32Array read_engine_audio(int frames);
    godot::PackedVector3Array get_engine_audio_positions() const;
    ~RgSimulation() override;

    // Builds a FLAT-mode rg::Session (ground + car_sedan-shaped chassis +
    // vehicle - see rg::SessionConfig's own doc comment for the exact
    // geometry). Paths are absolute, globalized (ProjectSettings.
    // globalize_path) by the GDScript caller - this class does no res://
    // resolution itself, same "no Godot resource-path convention leaks into
    // rg_core" reasoning as SessionConfig's own doc comment. Returns false
    // and sets get_last_error() on failure (e.g. a malformed vehicle JSON)
    // instead of letting rg::io::load_vehicle_json's std::runtime_error
    // cross the GDExtension boundary uncaught. Non-blocking like
    // initialize_terrain() below: the Session (a turbo car's first engine
    // construction builds a full-load envelope, seconds) is built on the init
    // worker; returns true once it STARTED, poll get_init_status() for
    // ready/error before start().
    //
    // Re-entrant (R2.2 R7 "runtime world switch"): may be called again on an
    // object that already holds a Session (flat or terrain, loading or
    // running) - the old Session/init worker is torn down first (see
    // teardown_current()), never leaked, never left running alongside the
    // new one.
    bool initialize(const godot::String& vehicle_json_absolute_path, const godot::String& surface_table_absolute_path);

    // Builds a TERRAIN-mode rg::Session (rg::make_terrain_mode +
    // rg::Session) - opens the WorldTerrain named by world_config_absolute_path
    // itself (RgTerrainView::initialize_shared() then reuses it, no second
    // decode). R4's start-up can block for up to
    // WorldConfig::PhysicsTerrainConfig::startup_timeout_s (30 s) waiting for
    // real tile data, so the ENTIRE build - world_config parse, WorldTerrain::
    // open, make_terrain_mode, and the rg::Session constructor's own blocking
    // start-up/priming - runs on a background worker thread
    // (run_terrain_init_worker). Returns true once that thread has been
    // STARTED, not once it has succeeded; poll get_init_status() every frame
    // for a loading screen and call start() only once its state is "ready".
    // Re-entrant exactly like initialize() above - teardown_current()
    // CANCELS (R2.2 R9: rg::StartupProgress::cancel) and then joins any init
    // still in flight before starting the new one, so a world switch during
    // loading returns within a few milliseconds.
    bool initialize_terrain(const godot::String& world_config_absolute_path,
                            const godot::String& vehicle_json_absolute_path,
                            const godot::String& surface_table_absolute_path);

    // {state: "idle"|"loading"|"ready"|"error", message: String,
    //  resident_l0: int, missing_required: int, inflight: int, failed: int,
    //  stage: "opening"|"waiting_for_gate"|"priming"|"spawning"|"done",
    //  prime_done: int, prime_total: int, gate_total: int (largest missing_required
    //  seen while streaming = the spawn gate's key set)}. Non-blocking - safe to poll every
    // frame from GDScript for a loading screen (see reap_init_thread()'s doc
    // comment for exactly why this never blocks). While "loading" the
    // figures come from the worker's rg::StartupProgress (R2.2 R9, live gate
    // figures while the Session constructor blocks); once "ready" from
    // session_->streaming_status().
    [[nodiscard]] godot::Dictionary get_init_status();

    // Test/smoke only (smoke_test.ps1 -DriveDelayMs): every height-tile fetch
    // of the NEXT initialize_terrain() sleeps D..2D ms first
    // (g2m::phys::DelayedFetch). 0 = off (default).
    void set_fetch_delay_ms(std::int64_t ms) { fetch_delay_ms_ = ms > 0 ? ms : 0; }

    // --- Player modes (R2.2 R9, rg/player_mode.h). The mode machine lives
    // here, not in the Session: it outlives world switches (the mode is kept
    // across initialize()/initialize_terrain()). Every change pushes the
    // effective rules' vehicle control into the Session. Mode names are
    // rg::to_string's ("drive", "free_cam", ...). ---
    // "changed" | "no_change" | "not_implemented" | "unknown_mode"
    godot::String set_player_mode(const godot::String& mode_name);
    godot::String cycle_player_mode(); // returns the new mode's name
    [[nodiscard]] godot::String get_player_mode() const;
    // {mode, implemented, vehicle_control, driving_inputs_live,
    //  camera_inputs_live, camera_rig, world_kind, world_phase, other_world,
    //  revision} - the EFFECTIVE rules (driving inputs masked while the world
    //  is not ready).
    [[nodiscard]] godot::Dictionary get_mode_state();

    // --- Drone follow (R9b, rg/player_mode.h). The target lives in the mode
    // machine; every change is pushed into the Session
    // (Session::set_followed_vehicle: a second physics interest point, the
    // actor kept alive). ids are int64: -1 = the player's own car, otherwise
    // a traffic actor id or the NPC truck's (rg::Session::kNpcTruckVehicleId).
    // set_drone_target returns false outside drone_follow. cycle_drone_target
    // gathers the candidates (traffic actors + the truck, within range of the
    // PLAYER's car) and applies rg::next_drone_target; returns the new target
    // id (-1 own car, also when there is no candidate or the mode is wrong).
    // get_drone_target_transform is the cheap per-frame read the rig uses:
    // the target's Godot transform (origin-relative like get_body_transform),
    // or null when the target is not in the latest snapshot (the Session lost
    // it: the next get_mode_state() falls back to the own car).
    bool set_drone_target(std::int64_t id);
    std::int64_t cycle_drone_target();
    [[nodiscard]] godot::Variant get_drone_target_transform() const;

    // --- On foot (R9c, rg/walker.h, rg::Session's walker). The mode machine
    // decides WHEN the player is on foot (set_player_mode("on_foot") /
    // cycle_player_mode(); set_player_mode answers "refused" above ~2 m/s);
    // this object forwards the lifecycle to the Session (spawn beside the
    // driver door on entering, despawn on leaving) and turns the Session's
    // get-in answer back into a mode change (the next get_mode_state() puts
    // the machine back to drive). Input is plain values; the walking physics
    // lives in rg_core.
    //  set_walker_input: move_right/move_forward in [-1, 1] relative to the
    //   look direction, look_forward = the camera's forward in the GODOT frame
    //   (only its horizontal part is used), run = held.
    //  request_walker_jump: one jump (honoured while grounded).
    //  request_walker_enter: the interact key - get into the own car when in
    //   range (otherwise get_mode_state()["walker_enter_refused"] counts up).
    //  get_walker_state: {active, position (Godot, origin-relative, feet),
    //   velocity (Godot), facing (Godot horizontal unit vector), grounded,
    //   hold, blocked, can_enter, enter_distance_m, car_position (Godot,
    //   chassis)}; {} while no walker exists.
    void set_walker_input(double move_right, double move_forward, const godot::Vector3& look_forward, bool run);
    void request_walker_jump();
    void request_walker_enter();
    [[nodiscard]] godot::Dictionary get_walker_state() const;

    // --- FPV drone (PlayerMode "fpv_drone", rg/fpv_drone.h, rg::Session's kinematic flyer). The mode machine decides
    // WHEN (set_player_mode("fpv_drone") / cycle_player_mode()); this object forwards the lifecycle to the Session
    // (spawn above the car on entering, despawn on leaving). Input is plain values, the flight model is in rg_core.
    //  set_fpv_drone_config(path): data/controls/fpv_drone.json; returns "" or the error. Before the world loads.
    //  set_fpv_input: move_right / move_up / move_forward / yaw (+ = left) / pitch (+ = nose up), each in [-1, 1].
    //  get_fpv_state: {active, position (Godot, origin-relative), velocity (Godot), facing (Godot horizontal unit
    //   vector), yaw_rad (ISO), pitch_rad, speed, accel, activity (0..1, rotor load), on_ground, hold, height_agl_m};
    //   {} while no drone exists.
    godot::String set_fpv_drone_config(const godot::String& path);
    // set_walker_config(path): the "movement" block of data/controls/walker.json (on-foot speeds, accelerations, jump); returns "" or the error. Before the world loads.
    godot::String set_walker_config(const godot::String& path);
    void set_fpv_input(double move_right, double move_up, double move_forward, double yaw, double pitch);
    [[nodiscard]] godot::Dictionary get_fpv_state() const;

    // --- Shell (R5, rg_simulation_shell.cpp) ---
    // Back to "no world": cancels and joins an init in flight, stops and
    // destroys the Session (sim thread, streaming, engine audio), resets the
    // mode machine to drive and the cinematic director. Safe at any time, also
    // with nothing loaded; a later initialize()/initialize_terrain() builds a
    // fresh world in the same object (Free roam twice in one process).
    void unload();
    // Holds the real-time loop (rg::Session::set_paused): the world stands
    // still and resuming never replays the paused time. Remembered across a
    // Session that does not exist yet; cleared by unload().
    void set_paused(bool paused);
    [[nodiscard]] bool is_paused() const { return paused_; }
    // Where the NEXT initialize_terrain() puts the car (session metres
    // east/north of the world's session origin, yaw in degrees: 0 = east,
    // counter-clockwise) instead of world_config.json's spawn. Consumed by that
    // one load; the flat world ignores it.
    void set_spawn_override(double session_x, double session_y, double yaw_deg);
    void clear_spawn_override();
    // The settings screen's map data folder (rg::apply_store_dir_override),
    // applied by every following initialize_terrain(); "" = the config's own.
    void set_store_dir_override(const godot::String& dir);
    // R6: what the garage knows about the next vehicle to load (kept until changed or
    // cleared with {}): {mass_kg, half_extents (Vector3, ISO x/y/z), z_m,
    // engine_map_cache_dir}. Without "mass_kg"/"half_extents"/"z_m" the filename
    // defaults of configure_vehicle_chassis apply; without the cache dir the
    // vehicle-path-derived one. Call before initialize()/initialize_terrain().
    void set_vehicle_overrides(const godot::Dictionary& overrides);
    // The cinematic camera wants the road ahead of the car
    // (FrameSnapshot::road_ahead); off costs nothing.
    void set_road_ahead_wanted(bool wanted);
    // {x, y, z, yaw_deg, speed_mps, vx, vy, vz}: the chassis in the SESSION frame (metres
    // east/north/up, yaw 0 = east, counter-clockwise, velocity m/s); {} without a Session.
    [[nodiscard]] godot::Dictionary get_chassis_session_pose() const;
    // The session frame -> the Godot frame the rigs live in (origin-relative,
    // like get_body_transform). Without a Session the input is returned as is.
    [[nodiscard]] godot::Vector3 session_to_godot(const godot::Vector3& session_position) const;
    // {eye_local (chassis frame, ISO: x forward / y left / z up), pitch_down_deg,
    //  fov_deg, source}: the bumper camera just ahead of the visual model's nose
    // (rg::bumper_eye_from_model; rig_json_path = the model's .rig.json,
    // model_offset = the model origin in the chassis frame, ISO), or from the
    // wheels (rg::bumper_eye_local) without a rig file; {} without a Session.
    [[nodiscard]] godot::Dictionary get_bumper_camera(const godot::String& rig_json_path = godot::String(),
                                                      const godot::Vector3& model_offset = godot::Vector3()) const;
    // {sim_time, velocity, forward, left, up (session frame, ISO), compression
    // (PackedFloat64Array, m per wheel)}: the input of RgCameraMotion.update.
    [[nodiscard]] godot::Dictionary get_camera_motion_sample() const;
    // One frame of the cinematic director (rg::CinematicDirector): {serial, cut,
    // source ("road_ahead" | "predicted_path"), side, session_x, session_y,
    // height_above_ground_m, fov_deg}; {} without a Session. The rig converts
    // session_x/y with session_to_godot every frame, so a floating-origin
    // rebase never moves a shot.
    godot::Dictionary update_cinematic(double delta);
    void reset_cinematic();
    void release_cinematic_obstacles();
    void sync_cinematic_obstacles(double car_x, double car_y);

    void start();
    void stop();
    [[nodiscard]] bool is_running() const;

    // --- Terrain mode (R2.2 R7; all zero/false/empty in flat mode or before
    // a successful initialize_terrain()) ---
    [[nodiscard]] bool is_terrain_mode() const;
    [[nodiscard]] godot::Dictionary get_streaming_status() const; // every rg::StreamingStatus field, snake_case
    // Tick-spike diagnostics (rg::Session::drain_tick_spikes): the queued
    // spikes as preformatted lines, oldest first, plus one final
    // "overflow=N" line when spikes were dropped since the last call.
    [[nodiscard]] godot::PackedStringArray drain_tick_spikes();
    // rg::FixedRateLoop::LoopStats, snake_case (empty before start()).
    [[nodiscard]] godot::Dictionary get_loop_stats() const;
    // physics.terrain_surface's configured name (G2.5a-grip R-c HUD); empty
    // in flat mode. See rg::Session::terrain_surface_name().
    [[nodiscard]] godot::String get_terrain_surface_name() const;
    [[nodiscard]] godot::Vector3 get_render_origin_session() const; // RAW session-frame (east, north, up)
    void retry_failed_tiles();
    // rg::Session::request_relocate / request_reset_to_spawn (R2.2 R9):
    // move the car (session XY, yaw in degrees about +Z, 0 = east) - it
    // freezes through the terrain gate until the target is resident. Both
    // modes; no-op without a Session.
    // speed_mps: the speed the player leaves the target with (0 = at rest, ring-only gate; see Session::request_relocate).
    void relocate_vehicle(double session_x, double session_y, double yaw_deg, double speed_mps = 0.0);
    void reset_vehicle_to_spawn();
    // rg::Session::request_flip_upright: put the car back on its wheels
    // WHERE IT IS, keeping its heading - unlike reset_vehicle_to_spawn, never
    // moves it back to spawn. No-op without a Session.
    void flip_vehicle_upright();

    [[nodiscard]] std::int64_t get_step_count() const;
    [[nodiscard]] double get_sim_time() const;
    [[nodiscard]] double get_tick_rate_hz() const;
    [[nodiscard]] std::int64_t get_body_count() const; // always 2 in R0 (ground, chassis)
    [[nodiscard]] godot::String get_last_error() const { return last_error_; }

    // Reports whether THIS DLL was built optimised, e.g. "optimized=yes
    // build_type=RelWithDebInfo" - a debug build makes the physics ~10x
    // slower (tick stalls while driving), and game/bin/librg_godot.dll can
    // be silently left over from a different preset's build (see
    // tools/run.ps1's stale-DLL guard) - main.gd prints this once so the
    // build type is always visible in the log, not just inferable from
    // which build dir was last touched. No Session needed - reports the
    // DLL's own compile-time config, not anything session state.
    [[nodiscard]] godot::String get_build_info() const;

    // --- Floating origin (PLAN.md 11.3: "only the active camera rebases") ---
    [[nodiscard]] godot::Vector3 get_world_origin_godot_position() const;
    godot::Vector3 rebase_focus(const godot::Vector3& focus_godot_position);

    // --- Adapter frame-time accounting (chase_cam.gd's own HUD counter -
    // plain accumulation, no core involvement, see .cpp) ---
    void add_adapter_time_us(std::int64_t us);
    [[nodiscard]] std::int64_t consume_adapter_frame_time_us();

    // --- Body transforms. "ground"/"chassis"/"npc_truck". The chassis is
    // render-time interpolated on the sim's NOMINAL clock (render_chassis_pose,
    // physics_sim 2d8f0b8 port) - the follow-camera shake fix; the truck still
    // reads the latest published FrameSnapshot as-is. ---
    [[nodiscard]] godot::Transform3D get_body_transform(const godot::String& body_name) const;
    // Render-interpolation tuning/diagnostics (main thread). Delay D in ticks (default 2.0, covers the
    // sim's publish lateness); off = the old latest-snapshot read, kept for A/B. Diagnostics: frames
    // sampled/late/early/stepped (cumulative since the loop started), the last blend, the delay in use.
    void set_render_delay_ticks(double ticks) { render_delay_ticks_ = ticks; }
    void set_render_interpolation(bool enabled) { render_interpolation_ = enabled; }
    [[nodiscard]] godot::Dictionary get_render_diagnostics() const;
    godot::Dictionary get_aero_state() const;
    // V8 weather: the RgSky whose clock/weather/climate the NEXT initialize()/initialize_terrain() installs as the
    // physics environment (null = none), and the per-tick feed of its clock and weather into the running Session
    // (sky_controller.gd calls sync_weather at its update rate; returns rg::WeatherSync::Sent bits).
    void set_weather_source(const godot::Ref<RgSky>& sky);
    int sync_weather();
    // {installed, env_time_s, air_temp_c, precip_mm_h, cloud_cover, rh, lightning_per_min, wheel_surface,
    //  wheel_water_mm, wheel_snow_mm, wheel_ice_mm, wheel_condition_factor}; {} without a Session.
    godot::Dictionary get_weather_state() const;
    // Weather cheats (rg/weather_cheat.h). Each returns "" on success, else the reason (server-authoritative weather,
    // no physics weather, or a bad value). apply_weather_cheat takes {rain_mm_h, type, air_temp_c, visibility_m, wind_m_s,
    // wind_dir_deg, gust_factor, cloud_pct, rh_pct, lightning_per_min}; missing keys keep the CustomWeather defaults.
    godot::String apply_weather_cheat(const godot::Dictionary& values);
    godot::String set_snow_depth_cm(double depth_cm);
    godot::String normal_weather();
    // Wet look (rg/wet_look.h): load_wet_look(data/world/wet_look.json) -> "" or the loader error; get_wet_look(dt)
    // advances the smoothing filter on the current weather snapshot -> {wetness, puddles, drops, flakes, snow, tier_snow}
    // (all 0 with no Session or no physics weather); tier_snow = PackedFloat32Array(6): the 0..1 snow cover of the road
    // clearing tiers T1..T6 (rg/road_tiers.h), unsmoothed (it is the physics value), zeros without road tiers.
    godot::String load_wet_look(const godot::String& path);
    godot::Dictionary get_wet_look(double dt_s);
    // Snow look (rg/snow_look.h): load_snow_look(data/world/snow_look.json) -> "" or the loader error. get_wet_look then also
    // returns "snow_look" = PackedFloat32Array(56): 7 classes (ground, road tiers T1..T6) x 8 values (cover, tracks,
    // relief_scale, soften, albedo r g b, roughness) = snow_look_pack(), unsmoothed physics values; empty before the load.
    godot::String load_snow_look(const godot::String& path);
    // The same 56 values for a given snow pack (mm), water film (mm) and air temperature, every class at that pack: for
    // screenshots / previews (game/scripts/snow_look_shots.gd). Empty before load_snow_look.
    // The constant shader parameters of the road class (snow_look_static): 12 floats, empty before the load.
    godot::PackedFloat32Array get_snow_look_static() const;
    godot::PackedFloat32Array get_snow_look_at(double snow_mm, double water_mm, double air_temp_c) const;
    // Tyre smoke (rg/tyre_smoke.h, RACE-17): load_tyre_smoke(data/world/tyre_smoke.json) -> "" or the error;
    // get_tyre_smoke_config() -> the render constants {lifetime_s, pool, size_start_m, size_end_m, rise_mps2, drag_per_s,
    // scene_particle_budget, ...}; update_tyre_smoke(vehicle, wetness, dt, ratio_cap, size_boost) -> one Dictionary per wheel
    // {intensity, rate_per_s, amount_ratio, opacity, size_scale, rgb (Color), exit_speed_mps, lateral_centre, lateral_half,
    // puff, puff_particles, puff_size_m, puff_opacity} (empty without a vehicle or config); allocate_tyre_smoke_budget(cars
    // [{emitters, distance_m, visible, player}]) -> [{ratio_cap, size_boost}]; get_tyre_smoke_cabin(model_id, aabb_min,
    // aabb_max) -> {centre, half} in the model's axes.
    godot::Vector3 get_wind_godot() const; // the air's wind in Godot axes (m/s)
    godot::String load_tyre_smoke(const godot::String& path);
    godot::Dictionary get_tyre_smoke_config() const;
    godot::Array update_tyre_smoke(const godot::String& vehicle_name, double wetness, double dt_s, double ratio_cap, double size_boost);
    godot::Array allocate_tyre_smoke_budget(const godot::Array& cars) const;
    godot::Dictionary get_tyre_smoke_cabin(const godot::String& model_id, const godot::Vector3& aabb_min, const godot::Vector3& aabb_max) const;
    // S2: the smoke runs on the session's stepping thread (rg/smoke_runtime.h). get_tyre_smoke_grids() returns one
    // Dictionary per finished grid {empty, car, origin (Godot, origin-relative), x_axis, y_axis, cell_m, nx, ny, nz,
    // rgba (PackedByteArray)}; the renderer only uploads them. get_tyre_smoke_cost() reports the sim-thread cost.
    // set_tyre_smoke_wetness feeds the law's rain suppression. sync_tyre_smoke_world() keeps the building footprints
    // loaded around the car so the static SDF has them (flat world: no-op).
    // Tyre spray (rg/tyre_spray.h): load_tyre_spray(data/world/tyre_spray.json) -> "" or the error; get_tyre_spray_config() ->
    // {scene_particle_budget, pools [water, mist, snow, dust]}; update_tyre_spray(dt) -> one Dictionary per wheel
    // {rear, surface, channels: [4 x {name, amount, rate_per_s, ratio, size_m, size_end_m, exit_speed_mps, elevation_deg,
    // spread_deg, side, lifetime_s, opacity, gravity_scale, drag_per_s, rgb, pool}]} (empty without a vehicle or config).
    godot::String load_tyre_spray(const godot::String& path);
    godot::Dictionary get_tyre_spray_config() const;
    godot::Array update_tyre_spray(double dt_s);
    // Shots / tests only: replace the water film and the snow depth under every wheel (negative = off, the physics values).
    void set_tyre_spray_override(double water_film_mm, double snow_depth_mm);
    godot::Array get_tyre_smoke_grids();
    godot::Dictionary get_tyre_smoke_cost() const;
    void set_tyre_smoke_wetness(double wetness);
    void set_tyre_smoke_camera_distance(double distance_m);
    void set_tyre_smoke_player_cabin(const godot::Vector3& centre, const godot::Vector3& half);
    void clear_tyre_smoke();
    void sync_tyre_smoke_world();
    // Shots/bench only: a flat-world test building ahead of the car as a smoke obstacle (the physics world has none here).
    // Returns {centre (Godot, origin-relative), size (Godot axes)} for a matching visible box, or {} without a session.
    godot::Dictionary add_tyre_smoke_test_building(double ahead_m, double half_width_m, double half_length_m, double height_m);
    void clear_tyre_smoke_test_building();
    void configure_traffic(double density,double radius,double minimum,double grip,int maximum);
    void set_visible_traffic(const godot::Array& ids);
    godot::Dictionary get_traffic_state() const;
    godot::Dictionary update_traffic_render(const godot::Array& cars, const godot::Array& trucks, const godot::Array& planes, bool report_visibility);
    void request_npc_truck(bool enabled,double speed_kph);
    godot::Dictionary get_npc_truck_state() const;
    [[nodiscard]] godot::Dictionary get_steering_kinematics() const;
    [[nodiscard]] godot::Variant get_camera_ground_height(godot::Vector3 position) const;
    [[nodiscard]] float get_body_speed_mps(const godot::String& body_name) const;
    // Speed of the chassis relative to the AIR in m/s (the aero airspeed when the vehicle has an aero model - wind, gusts and
    // slipstream included - else |chassis velocity - environment wind|). Cheap: the wind-noise layer reads it every frame.
    [[nodiscard]] float get_airspeed_mps() const;

    // --- Named control channels (PLAN.md P2) ---
    void set_control(const godot::String& channel, double value);
    [[nodiscard]] double get_control(const godot::String& channel) const;

    // --- Vehicle / wheel telemetry. vehicle_name is unused beyond
    // validating it equals the one vehicle R0 ever creates ("car",
    // game/scripts/main.gd) - kept as a parameter for API parity with
    // physics_sim's own multi-vehicle-shaped methods, so a later milestone
    // adding a second vehicle needs no signature change here. ---
    [[nodiscard]] godot::PackedStringArray get_vehicle_names() const;
    [[nodiscard]] std::int64_t get_vehicle_wheel_count(const godot::String& vehicle_name) const;
    [[nodiscard]] godot::String get_wheel_name(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] float get_wheel_load_n(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] float get_wheel_slip_ratio(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] float get_wheel_slip_angle(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] godot::String get_wheel_surface_name(const godot::String& vehicle_name, std::int64_t wheel_index) const;

    [[nodiscard]] float get_wheel_omega(const godot::String& vehicle_name, std::int64_t wheel_index) const;

    [[nodiscard]] float get_wheel_fx(const godot::String& vehicle_name, std::int64_t wheel_index) const;

    [[nodiscard]] float get_wheel_fy(const godot::String& vehicle_name, std::int64_t wheel_index) const;

    [[nodiscard]] float get_wheel_radius(const godot::String& vehicle_name, std::int64_t wheel_index) const;

    // --- Vehicle visual (carvis brief, 2026-09-26): everything
    // game/scripts/vehicle_visual.gd (ported from physics_sim's own
    // adapters/godot/demo/scripts/vehicle_visual.gd) needs to place and
    // animate the real car_sedan.glb art instead of the red placeholder box.
    // Static geometry (attachment_local/steered/is_front) comes straight
    // from rg::Session::vehicle_desc() (cached at spawn, mirrors
    // physics_sim's own ps_simulation.h wheel_desc() pattern); the per-frame
    // fields (compression/spin_angle/steer_angle) come from
    // rg::Session::snapshot().wheels[i].state - the SAME race-free
    // FrameSnapshot get_wheel_load_n/slip_ratio/slip_angle above already
    // read (rg::Session::capture_frame_snapshot() fills it, on the sim
    // thread, from ps::World::wheel_state - never called live from here). ---
    [[nodiscard]] float get_wheel_width(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] godot::Vector3 get_wheel_attachment_local(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] bool get_wheel_steered(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] bool get_wheel_is_front(const godot::String& vehicle_name, std::int64_t wheel_index) const;
    [[nodiscard]] float get_wheel_compression(const godot::String& vehicle_name, std::int64_t wheel_index) const; // m, suspension_travel: 0 = full extension
    [[nodiscard]] float get_wheel_spin_angle(const godot::String& vehicle_name, std::int64_t wheel_index) const; // rad, integrated, unbounded
    [[nodiscard]] float get_wheel_steer_angle(const godot::String& vehicle_name, std::int64_t wheel_index) const; // rad, this wheel's own post-Ackermann angle

    [[nodiscard]] godot::Dictionary get_vehicle_gauge_info(const godot::String& vehicle_name) const;
    // data/controls/dashboard.json (battery thresholds, inner motor scale); main.gd passes it once after instantiating.
    void configure_dashboard(const godot::Dictionary& d);
    [[nodiscard]] godot::Dictionary get_vehicle_speed_limit(const godot::String& vehicle_name) const;
    [[nodiscard]] godot::Dictionary get_vehicle_powertrain(const godot::String& vehicle_name) const;
    // Nitrous kit state for the HUD; {present: false} for a car without a kit (see the .cpp).
    [[nodiscard]] godot::Dictionary get_vehicle_nitrous(const godot::String& vehicle_name) const;
    // Damage model (rg/damage.h): rg_damage_convert.h's dictionary for the running car plus state_path ("" = none) and
    // thermal (the car has the thermal model). Polled by the HUD; also saves a changed state every
    // DamageConfig::save_interval_s (the state is also saved when the world is torn down and on exit).
    godot::Dictionary get_damage_state();
    // The garage repaired the car whose state file is `state_path`: if that is the running car, its parts are healthy
    // from the next tick (free, owner rule). Returns true when the running car was repaired.
    // "" = the running car, whatever its file (the pause menu's "Repair car").
    bool repair_damage(const godot::String& state_path);
    // difficulty.mechanical_damage: false = nothing wears and the stored damage has no effect (kept on disk). Applies to
    // the running car at its next tick and to every later load.
    void set_damage_enabled(bool enabled);
    // difficulty.tyre_wear / tyre_wear_multiplier / tyre_wear_visual_scale: stored, used when the next world loads.
    void set_tyre_wear(bool enabled, double multiplier, double visual_scale, bool zones);
    [[nodiscard]] bool is_damage_enabled() const { return vehicle_overrides_.damage_enabled; }
    // Engine temperature for dashboards (rg::engine_thermal_hud); {present: false} for a car without a thermal model.
    [[nodiscard]] godot::Dictionary get_vehicle_thermal(const godot::String& vehicle_name) const;
    [[nodiscard]] float get_vehicle_ground_speed_mps(const godot::String& vehicle_name) const;
    // Telemetry overlay (RACE-13, rg/telemetry_model.h): the model built from this frame's published snapshot, only when
    // asked (the overlay calls it while it is visible; nothing is built otherwise). {valid, values..., raw, assists, wheels,
    // missing}: a field the car does not have is a MISSING KEY, never a zero. {} without a Session or for another vehicle.
    [[nodiscard]] godot::Dictionary get_telemetry(const godot::String& vehicle_name) const;
    [[nodiscard]] godot::PackedStringArray get_telemetry_tab_names() const;
    // rg::telemetry_format_number: the overlay's number formatting (no "-0").
    [[nodiscard]] godot::String format_number(double value, std::int64_t decimals, bool plus) const;
    [[nodiscard]] std::int64_t step_telemetry_tab(std::int64_t tab, std::int64_t delta) const; // wraps, a bad tab = the first
    // --- Towing (rg/trailer.h, data/trailers/trailers.json). The logic is rg_core's; this is the thin binding.
    // set_trailer_config: absolute path of trailers.json ("" = no trailer rig) plus the file the player's trailer is kept in
    // between worlds and runs (<user dir>/trailer.json); applies to every Session created after the call.
    // Returns "" on success, else the loader's message.
    godot::String set_trailer_config(const godot::String& config_path, const godot::String& state_path);
    [[nodiscard]] bool has_trailer_config() const { return trailer_config_ != nullptr; }
    // Any thread; consumed by the sim on its next tick. The outcome is get_trailer_state()["message"].
    void request_trailer_spawn(const godot::String& kind, const godot::String& load, bool coupled);
    void request_trailer_attach();
    void request_trailer_detach();
    void request_trailer_remove();
    void request_trailer_recover();
    // {present, state ("none"|"standing"|"coupled"), kind, load, name, serial, wheels:[{name, spin_angle, compression,
    // load, steer_angle}], mass_kg, towed_mass_kg, tongue_load_n, hitch_force_n, break_force_n, yaw/pitch/roll_deg,
    // socket_error_m, tow_brake, latch_progress, class, hookup_distance_m, hookup_ok, hookup_verdict, message, findings:[text],
    // model_offset (Vector3, ISO), model_file, jack_down, attaches, detaches, overloads}
    [[nodiscard]] godot::Dictionary get_trailer_state() const;
    // The trailer's render-interpolated transform (origin-relative like get_body_transform; identity without a trailer).
    [[nodiscard]] godot::Transform3D get_trailer_transform() const;


protected:
    static void _bind_methods();

private:
    godot::Ref<RgSky> weather_sky_;
    std::shared_ptr<const rg::SessionWeather> next_weather_; // written before an init worker starts, read by it
    rg::WeatherSync weather_sync_;
    rg::DashboardConfig dashboard_config_;
    rg::WetLookFilter wet_look_;
    std::optional<rg::SnowLookConfig> snow_look_cfg_;
    std::optional<rg::TyreSmokeConfig> tyre_smoke_cfg_;
    rg::Session::WeatherCheatCarry cheat_carry_; // the player's weather cheat, handed from one Session to the next (Change car)
    std::vector<rg::TyreSmokeWheel> tyre_smoke_wheels_;
    std::optional<rg::TyreSprayConfig> tyre_spray_cfg_;
    std::vector<rg::TyreSprayWheel> tyre_spray_wheels_;
    std::vector<bool> tyre_spray_rear_;
    double tyre_spray_override_water_mm_ = -1.0, tyre_spray_override_snow_mm_ = -1.0;
    const void* tyre_spray_owner_ = nullptr;
    const void* tyre_smoke_owner_ = nullptr;
    std::string tyre_smoke_path_; // re-applied to every new Session (load_tyre_smoke runs before the world loads)
    std::unique_ptr<rg::BuildingsStaticSource> smoke_buildings_source_; // wraps cinematic_obstacles_ for the smoke SDF
    std::unique_ptr<rg::BuildingFootprints> smoke_test_footprints_;     // shots/bench test building in the flat world
    std::unique_ptr<rg::BuildingsStaticSource> smoke_test_source_;
    void apply_tyre_smoke_to_session();
    void prepare_weather();
    mutable std::optional<rg::FrameSnapshot> render_snapshot_;
    mutable rg::TelemetryStatic telemetry_static_; // per vehicle, rebuilt when the session or its vehicle changes
    mutable const void* telemetry_static_owner_ = nullptr;
    mutable std::string telemetry_static_vehicle_;
    mutable std::uint64_t render_snapshot_frame_ = static_cast<std::uint64_t>(-1);
    const rg::FrameSnapshot& frame_snapshot() const;
    // The chassis pose at the nominal-clock render time, sampled once per rendered frame; the frame
    // snapshot's own chassis pose when interpolation is off or the history is empty.
    ps::Pose render_chassis_pose() const;
    mutable ps_godot::RenderSample render_sample_;
    mutable ps::Pose render_chassis_pose_{};
    mutable bool render_sample_fresh_ = false; // render_sample_ was taken this frame (render_chassis_pose)
    mutable std::uint64_t render_pose_frame_ = static_cast<std::uint64_t>(-1);
    double render_delay_ticks_ = 2.0;
    bool render_interpolation_ = true;

    friend class RgTerrainView; // shared_world_terrain() below
    friend class RgNavigation;  // ditto

    [[nodiscard]] bool has_vehicle(const godot::String& vehicle_name) const;

    // The Session's shared WorldTerrain (null in flat mode or before a
    // successful initialize_terrain()) - RgTerrainView::initialize_shared()
    // is the one caller, reached across the GDExtension boundary via a
    // friend rather than a bound (GDScript-visible) method, since a raw
    // rg::WorldTerrain is not a Variant-compatible type and has no business
    // being exposed to script (R2.2 R7's "adapter stays thin" rule: this is
    // plumbing between two adapter classes, not game logic).
    [[nodiscard]] std::shared_ptr<rg::WorldTerrain> shared_world_terrain() const {
        return session_ ? session_->world_terrain() : nullptr;
    }

    enum class InitPhase : int { Idle, Loading, Ready, Error };

    VehicleOverrides vehicle_overrides_;
    // Damage persistence (rg_simulation_shell.cpp): the revision of the running Session's damage that is on disk, and when
    // it was last saved.
    void save_damage(); // writes the running Session's damage state when its revision changed since the last write
    std::uint64_t damage_saved_revision_ = 0;
    std::chrono::steady_clock::time_point damage_saved_at_{};
    // Trailer config and the record kept across worlds (rg_simulation_shell.cpp).
    std::shared_ptr<const rg::TrailerConfig> trailer_config_;
    rg::TrailerRecord trailer_restore_{};
    std::string trailer_state_path_;
    void capture_trailer_record(); // from the running Session, into trailer_restore_ and the state file

    struct SpawnOverride {
        double x = 0.0;
        double y = 0.0;
        double yaw_deg = 0.0;
    };
    std::optional<SpawnOverride> spawn_override_;
    std::string store_dir_override_;
    bool paused_ = false;
    bool road_ahead_wanted_ = false;
    rg::CinematicDirector cinematic_{1};
    // Cinematic occlusion (docs/buildings.md "Camera obstacles"): building footprints of the 3 x 3 tiles around the car, loaded
    // by a worker thread, handed to the director; null in the flat world. The terrain is held so the worker cannot outlive it.
    std::shared_ptr<rg::WorldTerrain> cinematic_terrain_;
    std::unique_ptr<rg::BuildingObstacles> cinematic_obstacles_;
    // Pushes the remembered pause / road-ahead flags into a Session that was
    // just adopted (initialize() or a finished terrain init).
    void apply_shell_flags_to_session();

    // Pushes modes_.effective_rules().vehicle_control and the drone-follow
    // target (only while in drone_follow) into session_.
    void apply_mode_to_session();
    // Returns to the own car when the Session reports its followed vehicle lost.
    void poll_drone_follow();
    // Turns the Session's walker answers (entered / spawn failed) into mode changes.
    void poll_walker();

    // Tears down whatever this object currently holds - an in-flight init
    // worker (cancelled, then joined - R2.2 R9) and/or a
    // Session (stopped then destroyed) - leaving the object equivalent to a
    // freshly constructed one. Called at the start of initialize() and
    // initialize_terrain() (the "runtime world switch": R2.2 R7 task 1) and
    // from the destructor; never leaves a thread un-joined or a Session
    // running.
    void teardown_current();

    // reap_init_thread(wait=false): the per-frame poll path
    // (get_init_status()/start()) - peeks init_phase_ first and returns
    // immediately WITHOUT joining while it is still Loading, so a GDScript
    // per-frame poll never blocks the render thread for up to 30 s. Once the
    // worker has reached Ready/Error, joining is a formality (the thread has
    // already returned) - this call then joins and, on Ready, adopts
    // pending_session_ into session_.
    //
    // reap_init_thread(wait=true): the lifecycle points (stop/re-init/
    // destruction) - always joins. Since R2.2 R9 re-init and destruction
    // first set the in-flight start-up's rg::StartupProgress::cancel
    // (cancel_init()), so the join returns within a few gate checks; stop()
    // does not cancel (it waits for the start-up, as in R7).
    void reap_init_thread(bool wait);
    void cancel_init();
    // World teardown only (destructor, teardown_current): stops the height loader's ticket waits so the
    // loader threads join without waiting for in-flight derives. Never from stop() (start() resumes).
    void cancel_terrain_waits();

    // Runs entirely on init_thread_: parses world_config_absolute_path,
    // opens the WorldTerrain, builds a terrain-mode SessionConfig via
    // rg::make_terrain_mode, and constructs rg::Session (the up-to-30 s
    // blocking start-up, via rg::make_session) - every failure (a bad path,
    // a malformed config, a Session exception incl. SessionCancelled) is
    // reported through init_message_/InitPhase::Error. No exception is thrown
    // or caught in this TU: godot-cpp's -D_HAS_EXCEPTIONS=0 makes its
    // `std::exception` a different type (stdext::exception) from rg_core's,
    // so only rg_core itself can catch rg_core's exceptions.
    void run_terrain_init_worker(std::string world_config_path, std::string vehicle_json_path,
                                 std::string surface_table_path, std::shared_ptr<rg::StartupProgress> progress,
                                 std::int64_t fetch_delay_ms, std::optional<SpawnOverride> spawn,
                                 std::string store_dir, VehicleOverrides overrides);

    void run_flat_init_worker(std::string vehicle_json_path, std::string surface_table_path,
                              std::shared_ptr<rg::StartupProgress> progress, VehicleOverrides overrides);
    std::optional<SpawnOverride> pending_flat_spawn_; // relocation applied when a flat init is adopted

    // Access is serialized by init-worker join or Ready acquire. A running
    // world never writes this cache. Different paths invalidate its identity.
    void reuse_vehicle_definition(rg::SessionConfig& config) const;
    void remember_vehicle_definition(const rg::SessionConfig& config, const rg::Session& session);
    std::string rolling_resistance_model_ = "quadratic";
    rg::WalkerConfig walker_config_{};     // set_walker_config; copied into every new Session
    rg::FpvDroneConfig fpv_config_{};      // set_fpv_drone_config; copied into every new Session
    bool fpv_wanted_ = false;              // last FPV spawn/despawn request sent to the Session (per Session)
    std::string aero_map_selection_path_;
    std::string cached_vehicle_path_;
    std::shared_ptr<const ps::vehicle::VehicleDesc> cached_vehicle_definition_;
    std::unique_ptr<rg::Session> session_;
    std::unique_ptr<ps_godot::VehicleVoice> engine_voice_;
    std::uint64_t audio_tick_ = ~std::uint64_t{0};
    godot::String last_error_;
    ps_godot::OriginRebase* origin_rebase_ = nullptr; // points at session_->origin_rebase(), valid once session_ exists
    std::atomic<std::int64_t> adapter_time_us_accum_{0}; // main-thread-only in practice (Godot single main thread)

    // Background terrain-init worker (R2.2 R7). init_message_/pending_session_
    // are plain (non-atomic) fields the worker writes and the main thread
    // reads - safe ONLY because every write happens-before the worker's
    // release-store into init_phase_, and the main thread never reads them
    // until its OWN acquire-load of init_phase_ has observed Ready/Error
    // (the same release/acquire hand-off pattern as
    // rg::TerrainViewStreamer). Never detached - see reap_init_thread().
    std::thread init_thread_;
    std::atomic<InitPhase> init_phase_{InitPhase::Idle};
    std::string init_message_;
    std::unique_ptr<rg::Session> pending_session_;
    std::shared_ptr<rg::StartupProgress> init_progress_; // the in-flight terrain init's (main thread owns the pointer)
    std::int64_t fetch_delay_ms_ = 0;

    rg::PlayerModeMachine modes_{rg::PlayerMode::Drive};
    std::uint64_t world_load_serial_ = 0; // the mode machine's serial of the load this object is running
    std::uint64_t drone_lost_seen_ = 0;   // Session::followed_loss().count already handled (per Session)
    bool walker_wanted_ = false;          // last walker spawn/despawn request sent to the Session (per Session)
    rg::Session::WalkerCounters walker_seen_{}; // counters already handled (per Session)
};

} // namespace rg_godot
