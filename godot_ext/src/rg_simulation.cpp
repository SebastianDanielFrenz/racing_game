#include <filesystem>
#include <cstdio>
#include "rg_simulation.h"

#include "frame_convert.h"
#include "rg/route_check.h"
#include "rg/assist_info.h"
#include "rg/regen_info.h"
#include "rg/dashboard_info.h"
#include "rg/nitrous_info.h"
#include "rg/road_tiers.h"
#include "rg/engine_thermal_info.h"

#include "g2m/phys/height_tile_loader.h"
#include "g2m/world/height_sampler.h"

#include "ps/drivetrain/powertrain_desc.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include <godot_cpp/classes/multi_mesh.hpp>
#include <godot_cpp/variant/plane.hpp>
#include <cmath>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>

#include <chrono>
#include <cstring>
#include <optional>
#include <string>
#include <utility>
#include <variant>

using godot::D_METHOD;
using godot::String;

// godot_ext/CMakeLists.txt sets this via a $<CONFIG> generator expression
// (RgSimulation::get_build_info() below); fall back rather than fail to
// compile if this file is ever built outside that target.
#ifndef RG_BUILD_CONFIG
#define RG_BUILD_CONFIG "unknown"
#endif

namespace rg_godot {

namespace {

// Drone-follow candidates within this distance of the player's car (the NPC
// truck stays within ~200 m of it unless followed; traffic spawns within the
// configured traffic radius, 1200 m by default).
constexpr double kDroneCandidateRangeM = 1500.0;

std::string to_std_string(const String& s) { return std::string(s.utf8().get_data()); }
// Match the supplied hypercar's chassis proxy and authored ride height.
void configure_vehicle_chassis(rg::SessionConfig& config, const VehicleOverrides& overrides) {
    // R6: the garage names the chassis (catalog data) and the engine-map cache of the
    // vehicle the file was materialised from; the filename special case below stays for
    // callers that do not (the old --vehicle-less direct-start path).
    if (!overrides.engine_map_cache_dir.empty()) config.engine_map_cache_dir = overrides.engine_map_cache_dir;
    config.tyre_wear = overrides.tyre_wear;
    config.tyre_wear_multiplier = overrides.tyre_wear_multiplier;
    config.tyre_wear_visual_scale = overrides.tyre_wear_visual_scale;
    config.tyre_wear_zones = overrides.tyre_wear_zones;
    if (!overrides.turbo_map_extension_path.empty()) {
        std::string err;
        if (auto ext = rg::load_turbo_map_extension_config(overrides.turbo_map_extension_path, &err))
            config.turbo_map_extension = std::make_shared<const rg::TurboMapExtensionConfig>(*ext);
        else
            std::fprintf(stderr, "RG_TURBO_MAP policy not loaded: %s\n", err.c_str());
    }
    if (!overrides.damage_config_path.empty()) {
        // Damage model: the rules and this car's saved health (a missing file = healthy; a broken one drives healthy and
        // is left alone until the next save).
        std::string err;
        if (auto cfg = rg::load_damage_config(overrides.damage_config_path, &err)) {
            auto damage = std::make_shared<rg::SessionConfig::Damage>();
            damage->config = std::move(*cfg);
            damage->state_path = overrides.damage_state_path;
            damage->enabled = overrides.damage_enabled;
            if (!overrides.damage_state_path.empty()) {
                if (auto st = rg::load_damage_state(overrides.damage_state_path, &err)) damage->state = std::move(*st);
                else std::fprintf(stderr, "RG_DAMAGE state not loaded (driving healthy): %s\n", err.c_str());
            }
            config.damage = std::move(damage);
        } else {
            std::fprintf(stderr, "RG_DAMAGE config not loaded (no damage model): %s\n", err.c_str());
        }
    }
    if (overrides.has_chassis) {
        config.chassis_mass_kg = overrides.chassis_mass_kg;
        config.chassis_half_extents = overrides.chassis_half_extents;
        config.chassis_z_m = overrides.chassis_z_m;
        config.chassis_collision_path = overrides.chassis_collision_path;
        return;
    }
    const auto slash = config.vehicle_json_path.find_last_of("/\\");
    const auto filename = config.vehicle_json_path.substr(slash == std::string::npos ? 0 : slash + 1);
    if (filename == "car_hyper.json") {
        config.chassis_z_m = 0.50;
        config.chassis_half_extents = ps::Vec3{2.0, 0.4, 0.12};
    }
}

// Mirrors physics_sim's own ps_simulation.cpp::wheel_desc() - the static
// (never changes per tick) wheel geometry a vehicle_visual.gd-style script
// needs, read from rg::Session::vehicle_desc() rather than the per-tick
// FrameSnapshot (see rg_simulation.h's "Vehicle visual" doc comment).
const ps::vehicle::WheelDesc* wheel_desc(const rg::Session& session, std::int64_t wheel_index) {
    const auto& wheels = session.vehicle_desc().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return nullptr;
    return &wheels[static_cast<std::size_t>(wheel_index)];
}

const char* shift_phase_name(ps::drivetrain::ShiftPhase p) {
    using ps::drivetrain::ShiftPhase;
    switch (p) {
        case ShiftPhase::Idle: return "Idle";
        case ShiftPhase::ClutchOpening: return "ClutchOpening";
        case ShiftPhase::Releasing: return "Releasing";
        case ShiftPhase::Selecting: return "Selecting";
        case ShiftPhase::Synchronising: return "Synchronising";
        case ShiftPhase::ClutchClosing: return "ClutchClosing";
    }
    return "Unknown";
}

const char* engine_state_name(ps::drivetrain::EngineState s) {
    using ps::drivetrain::EngineState;
    switch (s) {
        case EngineState::Off: return "Off";
        case EngineState::Stalled: return "Stalled";
        case EngineState::Cranking: return "Cranking";
        case EngineState::Running: return "Running";
    }
    return "Unknown";
}

} // namespace

RgSimulation::~RgSimulation() {
    stop_engine_audio();
    cancel_init();
    reap_init_thread(/*wait=*/true);
    if (session_) session_->stop();
    cancel_terrain_waits(); // before session_.reset() joins the loader threads
    save_damage(); // damage persists until repaired (owner rule)
    capture_trailer_record();
    session_.reset(); // Session's own destructor stops its loop
    origin_rebase_ = nullptr;
}

void RgSimulation::cancel_init() {
    if (init_progress_) init_progress_->cancel.store(true, std::memory_order_relaxed);
}

// Shutdown lever (streaming plan): the height loader's threads wait on derive tickets; without this the world's
// teardown joined them only after every in-flight derive finished (ALT+F4 took ~15 s). Running pool jobs still
// finish inside ~TerrainService, but the loaders no longer queue behind them.
void RgSimulation::cancel_terrain_waits() {
    if (!session_) return;
    if (const std::shared_ptr<rg::WorldTerrain> terrain = session_->world_terrain()) terrain->cancel_waits();
}

void RgSimulation::teardown_current() {
    render_snapshot_.reset();
    stop_engine_audio();
    // A new Session is a new world: its vehicle ids mean nothing to the old
    // follow target, and its loss counter restarts at 0.
    drone_lost_seen_ = 0;
    walker_wanted_ = false; // the next Session starts without a walker; apply_mode_to_session() re-requests it
    walker_seen_ = {};
    fpv_wanted_ = false;
    modes_.set_drone_target(std::nullopt);
    cancel_init();                   // R2.2 R9: cancel-then-join
    reap_init_thread(/*wait=*/true); // joins any in-flight worker first (see its own doc comment)
    if (session_) cheat_carry_ = session_->weather_cheat_carry(); // a Change car keeps the cheat the player set
    if (session_) session_->stop();
    cancel_terrain_waits(); // before session_.reset() joins the loader threads
    save_damage(); // a world reload / Change car of the same car reloads it from this file
    capture_trailer_record();
    session_.reset();
    damage_saved_revision_ = 0;
    origin_rebase_ = nullptr;
    init_phase_.store(InitPhase::Idle, std::memory_order_relaxed);
    init_message_.clear();
    pending_flat_spawn_.reset();
}

void RgSimulation::reap_init_thread(bool wait) {
    if (!init_thread_.joinable()) return;
    if (!wait) {
        // Non-blocking peek: never join while the worker might still be
        // inside rg::Session's blocking terrain start-up (up to 30 s) - a
        // per-frame GDScript poll (get_init_status()/start()) must never
        // stall the render thread.
        if (init_phase_.load(std::memory_order_acquire) == InitPhase::Loading) return;
    }
    init_thread_.join(); // wait==true: blocks until the worker returns; wait==false: already finished, returns at once
    const bool ready = init_phase_.load(std::memory_order_acquire) == InitPhase::Ready;
    if (ready) {
        session_ = std::move(pending_session_);
        origin_rebase_ = &session_->origin_rebase();
        apply_shell_flags_to_session();
        apply_tyre_smoke_to_session();
        session_->restore_weather_cheat(cheat_carry_); // queued before the first step: the car soaks at the cheated air
        if (pending_flat_spawn_) {
            session_->request_relocate(pending_flat_spawn_->x, pending_flat_spawn_->y,
                                       pending_flat_spawn_->yaw_deg * (3.14159265358979323846 / 180.0));
        }
    } else {
        last_error_ = String(init_message_.c_str());
    }
    pending_flat_spawn_.reset();
    pending_session_.reset(); // no-op on the Ready path (already moved out); frees nothing on Error (never set)
    init_progress_.reset();
    modes_.finish_world_load(world_load_serial_, ready); // ignored when a newer load superseded it
    apply_mode_to_session();
}

void RgSimulation::apply_mode_to_session() {
    if (!session_) return;
    session_->set_vehicle_control(modes_.effective_rules().vehicle_control);
    // The Session keeps a followed vehicle alive and its terrain resident only
    // while the drone camera trails it.
    session_->set_followed_vehicle(modes_.mode() == rg::PlayerMode::DroneFollow ? modes_.drone_target()
                                                                                 : std::nullopt);
    // On foot (R9c): the walker exists exactly while the mode is OnFoot. Only a
    // change is sent (a repeated spawn request after a get-in could re-spawn it).
    const bool want_walker = modes_.mode() == rg::PlayerMode::OnFoot;
    if (want_walker != walker_wanted_) {
        walker_wanted_ = want_walker;
        if (want_walker) {
            session_->request_walker_spawn();
        } else {
            session_->request_walker_despawn();
        }
    }
    // FPV drone: the flyer exists exactly while the mode is FpvDrone.
    const bool want_fpv = modes_.mode() == rg::PlayerMode::FpvDrone;
    if (want_fpv != fpv_wanted_) {
        fpv_wanted_ = want_fpv;
        if (want_fpv) {
            session_->request_fpv_spawn();
        } else {
            session_->request_fpv_despawn();
        }
    }
}

void RgSimulation::poll_walker() {
    if (!session_) return;
    const rg::Session::WalkerCounters c = session_->walker_counters();
    const bool entered = c.entered != walker_seen_.entered;
    const bool failed = c.spawn_failed != walker_seen_.spawn_failed;
    walker_seen_.entered = c.entered;
    walker_seen_.spawn_failed = c.spawn_failed;
    if (!(entered || failed) || modes_.mode() != rg::PlayerMode::OnFoot) return;
    // Back into the car (leaving OnFoot is never speed-gated). A failed spawn
    // (no vehicle yet) also falls back to driving.
    modes_.request_mode(rg::PlayerMode::Drive);
    apply_mode_to_session();
}

void RgSimulation::poll_drone_follow() {
    if (!session_) return;
    const rg::Session::FollowLoss loss = session_->followed_loss();
    if (loss.count == drone_lost_seen_) return;
    drone_lost_seen_ = loss.count;
    // The Session already cleared its own follow; only a loss of the CURRENT
    // target matters (an older one may arrive late after a re-target).
    if (modes_.drone_target() == std::optional<std::uint64_t>{loss.id}) {
        modes_.set_drone_target(std::nullopt);
        apply_mode_to_session(); // the own car drives again
    }
}
void RgSimulation::run_terrain_init_worker(std::string world_config_path, std::string vehicle_json_path,
                                           std::string surface_table_path,
                                           std::shared_ptr<rg::StartupProgress> progress,
                                           std::int64_t fetch_delay_ms, std::optional<SpawnOverride> spawn,
                                           std::string store_dir, VehicleOverrides overrides) {
    // No C++ exception may be thrown or caught here: this TU is built with
    // godot-cpp's -D_HAS_EXCEPTIONS=0, where `std::exception` names
    // stdext::exception, so a `catch (const std::exception&)` here would never
    // match what rg_core throws (the R9 cancel-during-load crash:
    // SessionCancelled ended in std::terminate, exit 0xC0000409).
    // rg::make_session catches inside rg_core instead.
    const auto fail = [this](std::string message) {
        pending_session_.reset();
        init_message_ = std::move(message);
        init_phase_.store(InitPhase::Error, std::memory_order_release);
    };
    std::string err;
    std::optional<rg::WorldConfig> world_config = rg::load_world_config(world_config_path, &err);
    if (!world_config.has_value()) {
        fail("load_world_config: " + err);
        return;
    }

    // R5: the settings screen's map data folder and the picked spawn, applied
    // to the loaded config BEFORE the store is opened / the car is placed.
    rg::apply_store_dir_override(*world_config, store_dir);
    if (spawn) {
        world_config->spawn.e = world_config->session_origin_utm.e0 + spawn->x;
        world_config->spawn.n = world_config->session_origin_utm.n0 + spawn->y;
        world_config->spawn.yaw_deg = spawn->yaw_deg;
    }

    const auto cancelled = [&progress] { return progress && progress->cancel.load(std::memory_order_relaxed); };
    if (cancelled()) {
        fail("Session: terrain start-up cancelled");
        return;
    }
    std::string open_err;
    std::shared_ptr<rg::WorldTerrain> terrain(rg::WorldTerrain::open(*world_config, &open_err));
    if (terrain == nullptr) {
        fail("WorldTerrain::open: " + open_err);
        return;
    }

    if (cancelled()) { // opening the WorldTerrain cannot be interrupted; check right after it
        fail("Session: terrain start-up cancelled");
        return;
    }

    rg::SessionConfig config;
    const auto path_end=world_config_path.find_last_of("/\\");
    auto environment=rg::load_environment_config(world_config_path.substr(0,path_end+1)+"environment.json",&err);
    if(!environment){fail("load_environment: "+err);return;}
    config.environment=*environment;
    config.engine_map_cache_enabled = world_config->physics.engine_map_cache_enabled;
    config.vehicle_json_path = std::move(vehicle_json_path);
    configure_vehicle_chassis(config, overrides);
    reuse_vehicle_definition(config);
    config.fpv_drone = fpv_config_;
    config.walker = walker_config_;
    config.trailer = trailer_config_;
    config.trailer_restore = trailer_restore_;
    config.rolling_resistance_model=rolling_resistance_model_;
    config.aero_map_selection_path=aero_map_selection_path_;
    {   // data/settings/engine_soak.json sits beside data/surfaces/: a soaked engine follows a temperature cheat
        const std::filesystem::path soak = std::filesystem::path(surface_table_path).parent_path().parent_path() / "settings" / "engine_soak.json";
        std::error_code ec;
        if (std::filesystem::exists(soak, ec)) config.engine_soak_path = soak.string();
        const std::filesystem::path hp = std::filesystem::path(surface_table_path).parent_path().parent_path() / "settings" / "hud_power.json";
        if (std::filesystem::exists(hp, ec)) config.drive_power_path = hp.string();
    }
    config.surface_table_path = std::move(surface_table_path);
    config.weather = next_weather_;
    config.terrain = rg::make_terrain_mode(*world_config, terrain); // start-up blocks inside make_session below
    config.startup = progress;
    if (fetch_delay_ms > 0) {
        config.terrain->fetch = std::make_shared<g2m::phys::DelayedFetch>(
            config.terrain->fetch, std::chrono::milliseconds(fetch_delay_ms), 7u);
    }

    std::string session_err;
    std::unique_ptr<rg::Session> session = rg::make_session(config, &session_err);
    if (session == nullptr) {
        fail(std::move(session_err)); // includes "Session: terrain start-up cancelled"
        return;
    }
    remember_vehicle_definition(config, *session);
    pending_session_ = std::move(session);
    init_message_ = "ready";
    init_phase_.store(InitPhase::Ready, std::memory_order_release);
}

void RgSimulation::set_rolling_resistance_model(const String& model) {
    if(session_ || init_phase_.load()==InitPhase::Loading) { last_error_="set rolling resistance before initialization";return; }
    const auto value=to_std_string(model);
    if(value!="quadratic" && value!="fourth_power") { last_error_="rolling resistance must be quadratic or fourth_power";return; }
    rolling_resistance_model_=value;
}
void RgSimulation::set_aero_map_selection_path(const String& path) {
    if(session_ || init_phase_.load()==InitPhase::Loading) { last_error_="set aero map selection before initialization";return; }
    aero_map_selection_path_=to_std_string(path);
}
void RgSimulation::reuse_vehicle_definition(rg::SessionConfig& config) const {
    if (config.vehicle_json_path == cached_vehicle_path_)
        config.vehicle_definition = cached_vehicle_definition_;
}

void RgSimulation::remember_vehicle_definition(const rg::SessionConfig& config, const rg::Session& session) {
    if (!cached_vehicle_definition_ || config.vehicle_json_path != cached_vehicle_path_) {
        cached_vehicle_definition_ = std::make_shared<const ps::vehicle::VehicleDesc>(session.vehicle_desc());
        cached_vehicle_path_ = config.vehicle_json_path;
    }
}

void RgSimulation::run_flat_init_worker(std::string vehicle_json_path, std::string surface_table_path,
                                        std::shared_ptr<rg::StartupProgress> progress, VehicleOverrides overrides) {
    // Same exception rule as run_terrain_init_worker: rg::make_session catches inside rg_core.
    rg::SessionConfig config;
    config.vehicle_json_path = std::move(vehicle_json_path);
    configure_vehicle_chassis(config, overrides);
    reuse_vehicle_definition(config);
    config.fpv_drone = fpv_config_;
    config.walker = walker_config_;
    config.trailer = trailer_config_;
    config.trailer_restore = trailer_restore_;
    config.rolling_resistance_model = rolling_resistance_model_;
    config.aero_map_selection_path = aero_map_selection_path_;
    {   // data/settings/hud_power.json: the HUD drive power low-pass
        const std::filesystem::path hp = std::filesystem::path(surface_table_path).parent_path().parent_path() / "settings" / "hud_power.json";
        std::error_code ec;
        if (std::filesystem::exists(hp, ec)) config.drive_power_path = hp.string();
    }
    config.surface_table_path = std::move(surface_table_path);
    config.weather = next_weather_;
    config.startup = progress;
    std::string err;
    std::unique_ptr<rg::Session> session = rg::make_session(config, &err);
    if (session == nullptr) {
        pending_session_.reset();
        init_message_ = std::move(err);
        init_phase_.store(InitPhase::Error, std::memory_order_release);
        return;
    }
    remember_vehicle_definition(config, *session);
    pending_session_ = std::move(session);
    init_message_ = "ready";
    init_phase_.store(InitPhase::Ready, std::memory_order_release);
}

bool RgSimulation::initialize(const String& vehicle_json_absolute_path, const String& surface_table_absolute_path) {
    teardown_current();
    prepare_weather();
    last_error_ = String();
    init_message_.clear();
    world_load_serial_ = modes_.begin_world_load(rg::WorldKind::Flat);
    init_progress_ = std::make_shared<rg::StartupProgress>();
    init_phase_.store(InitPhase::Loading, std::memory_order_release);
    // A "Change car" respawn (PLAN.md R6c): the new car starts where the old one stood. Applied when the
    // Session is adopted (reap_init_thread); the flat world has no terrain gate, so it lands on the first ticks.
    pending_flat_spawn_ = spawn_override_;
    spawn_override_.reset();
    init_thread_ = std::thread([this, vehicle_json_path = to_std_string(vehicle_json_absolute_path),
                               surface_table_path = to_std_string(surface_table_absolute_path),
                               progress = init_progress_, overrides = vehicle_overrides_]() mutable {
        run_flat_init_worker(std::move(vehicle_json_path), std::move(surface_table_path), std::move(progress),
                             std::move(overrides));
    });
    return true; // started, not necessarily succeeded - see get_init_status()
}

bool RgSimulation::initialize_terrain(const String& world_config_absolute_path,
                                      const String& vehicle_json_absolute_path,
                                      const String& surface_table_absolute_path) {
    teardown_current();
    prepare_weather();
    last_error_ = String();
    init_message_.clear();
    world_load_serial_ = modes_.begin_world_load(rg::WorldKind::RealWorld);
    init_progress_ = std::make_shared<rg::StartupProgress>();
    init_phase_.store(InitPhase::Loading, std::memory_order_release);

    std::string world_config_path = to_std_string(world_config_absolute_path);
    std::string vehicle_json_path = to_std_string(vehicle_json_absolute_path);
    std::string surface_table_path = to_std_string(surface_table_absolute_path);
    // The picked spawn belongs to this load only (a later load without a new
    // pick goes back to the world config's own spawn).
    const std::optional<SpawnOverride> spawn = spawn_override_;
    spawn_override_.reset();
    init_thread_ = std::thread([this, world_config_path = std::move(world_config_path),
                               vehicle_json_path = std::move(vehicle_json_path),
                               surface_table_path = std::move(surface_table_path), progress = init_progress_,
                               delay = fetch_delay_ms_, spawn, store_dir = store_dir_override_,
                               overrides = vehicle_overrides_]() mutable {
        run_terrain_init_worker(std::move(world_config_path), std::move(vehicle_json_path),
                                std::move(surface_table_path), std::move(progress), delay, spawn,
                                std::move(store_dir), std::move(overrides));
    });
    return true; // started, not necessarily succeeded - see get_init_status()
}

godot::Dictionary RgSimulation::get_init_status() {
    reap_init_thread(/*wait=*/false);
    godot::Dictionary d;
    const InitPhase phase = init_phase_.load(std::memory_order_acquire);
    const char* state = "idle";
    switch (phase) {
        case InitPhase::Idle: state = "idle"; break;
        case InitPhase::Loading: state = "loading"; break;
        case InitPhase::Ready: state = "ready"; break;
        case InitPhase::Error: state = "error"; break;
    }
    d["state"] = String(state);
    d["message"] = String(init_message_.c_str());
    std::int64_t resident = 0, missing = 0, inflight = 0, failed = 0, prime_done = 0, prime_total = 0, gate_total = 0;
    const char* stage = "done";
    if (phase == InitPhase::Ready && session_) {
        const rg::StreamingStatus s = session_->streaming_status();
        resident = s.resident_l0;
        missing = s.missing_required;
        inflight = s.inflight;
        failed = s.failed;
        prime_done = prime_total = s.prime_ticks;
    } else if (phase == InitPhase::Loading && init_progress_) {
        const rg::StartupProgress& p = *init_progress_;
        resident = p.resident_l0.load(std::memory_order_relaxed);
        missing = p.missing_required.load(std::memory_order_relaxed);
        gate_total = p.gate_total.load(std::memory_order_relaxed);
        inflight = p.inflight.load(std::memory_order_relaxed);
        failed = p.failed.load(std::memory_order_relaxed);
        prime_done = p.prime_done.load(std::memory_order_relaxed);
        prime_total = p.prime_total.load(std::memory_order_relaxed);
        switch (p.stage.load(std::memory_order_relaxed)) {
            case rg::StartupProgress::NotStarted: stage = "opening"; break;
            case rg::StartupProgress::WaitingForGate: stage = "waiting_for_gate"; break;
            case rg::StartupProgress::Priming: stage = "priming"; break;
            case rg::StartupProgress::Spawning: stage = "spawning"; break;
            case rg::StartupProgress::EngineMaps: stage = "engine_maps"; break;
            default: stage = "done"; break;
        }
    }
    d["resident_l0"] = resident;
    d["missing_required"] = missing;
    d["gate_total"] = gate_total;
    d["inflight"] = inflight;
    d["failed"] = failed;
    d["stage"] = String(stage);
    d["prime_done"] = prime_done;
    d["prime_total"] = prime_total;
    d["engine_maps_done"] = init_progress_ ? static_cast<std::int64_t>(init_progress_->engine_maps_done.load(std::memory_order_relaxed)) : 0;
    d["engine_maps_total"] = init_progress_ ? static_cast<std::int64_t>(init_progress_->engine_maps_total.load(std::memory_order_relaxed)) : 0;
    return d;
}

void RgSimulation::start() {
    reap_init_thread(/*wait=*/false); // opportunistically adopt a just-finished terrain init
    if (session_) session_->start();
}

void RgSimulation::stop() {
    stop_engine_audio();
    reap_init_thread(/*wait=*/true); // per brief: join the init thread on stop
    if (session_) session_->stop();
}

bool RgSimulation::is_running() const { return session_ && session_->running(); }

bool RgSimulation::is_terrain_mode() const { return session_ && session_->terrain_mode(); }

godot::Dictionary RgSimulation::get_streaming_status() const {
    godot::Dictionary d;
    rg::StreamingStatus s; // default-constructed = every field zero/false, terrain_mode = false
    if (session_) s = session_->streaming_status();
    d["terrain_mode"] = s.terrain_mode;
    d["ready"] = s.ready;
    d["frozen"] = s.frozen;
    d["missing_required"] = static_cast<std::int64_t>(s.missing_required);
    d["inflight"] = static_cast<std::int64_t>(s.inflight);
    d["resident_l0"] = static_cast<std::int64_t>(s.resident_l0);
    d["failed"] = static_cast<std::int64_t>(s.failed);
    d["frozen_attempts"] = static_cast<std::int64_t>(s.frozen_attempts);
    d["freeze_count"] = static_cast<std::int64_t>(s.freeze_count);
    d["fill_misses"] = static_cast<std::int64_t>(s.fill_misses);
    d["floor_catches"] = static_cast<std::int64_t>(s.floor_catches);
    d["nodata_fills"] = static_cast<std::int64_t>(s.nodata_fills);
    d["falls"] = static_cast<std::int64_t>(s.falls);
    d["resident_tiles"] = static_cast<std::int64_t>(s.resident_tiles);
    d["starved_tiles"] = static_cast<std::int64_t>(s.starved_tiles);
    d["relief_overflow"] = static_cast<std::int64_t>(s.relief_overflow);
    d["startup_ms"] = s.startup_ms;
    d["prime_ticks"] = static_cast<std::int64_t>(s.prime_ticks);
    d["relocations"] = static_cast<std::int64_t>(s.relocations);
    d["relocate_failures"] = static_cast<std::int64_t>(s.relocate_failures);
    d["prefetch_enqueued"] = static_cast<std::int64_t>(s.prefetch.enqueued);
    d["prefetch_installed"] = static_cast<std::int64_t>(s.prefetch.installed);
    d["prefetch_late_sync"] = static_cast<std::int64_t>(s.prefetch.late_sync);
    d["prefetch_late_wait"] = static_cast<std::int64_t>(s.prefetch.late_wait);
    d["prefetch_late_wait_ns_total"] = static_cast<std::int64_t>(s.prefetch.late_wait_ns_total);
    d["prefetch_late_wait_ns_max"] = static_cast<std::int64_t>(s.prefetch.late_wait_ns_max);
    d["prefetch_stale_inputs"] = static_cast<std::int64_t>(s.prefetch.stale_inputs);
    d["prefetch_cancelled"] = static_cast<std::int64_t>(s.prefetch.cancelled);
    d["prefetch_skipped_suppression"] = static_cast<std::int64_t>(s.prefetch.skipped_suppression);
    d["road_surfaces"] = s.road_surfaces;
    d["osm_ok"] = static_cast<std::int64_t>(s.osm_ok);
    d["osm_fail"] = static_cast<std::int64_t>(s.osm_fail);
    d["followed_id"] = static_cast<std::int64_t>(s.followed_id);
    d["followed_lost"] = static_cast<std::int64_t>(s.followed_lost);
    d["followed_lost_id"] = static_cast<std::int64_t>(s.followed_lost_id);
    d["interest_points"] = static_cast<std::int64_t>(s.interest_points);
    return d;
}

godot::PackedStringArray RgSimulation::drain_tick_spikes() {
    godot::PackedStringArray out;
    if (!session_) return out;
    std::uint64_t overflow = 0;
    for (const rg::Session::TickSpike& s : session_->drain_tick_spikes(&overflow)) {
        out.push_back(String(rg::Session::format_tick_spike(s).c_str()));
    }
    if (overflow > 0) out.push_back(String(("overflow=" + std::to_string(overflow)).c_str()));
    return out;
}

godot::Dictionary RgSimulation::get_loop_stats() const {
    godot::Dictionary d;
    if (!session_ || !session_->running()) return d;
    const rg::FixedRateLoop::LoopStats s = session_->loop_stats();
    d["achieved_hz"] = s.achieved_hz;
    d["step_p50_ms"] = s.step_p50_ms;
    d["step_p99_ms"] = s.step_p99_ms;
    d["step_max_ms"] = s.step_max_ms;
    d["frozen_ms"] = s.frozen_ms;
    d["freeze_count"] = static_cast<std::int64_t>(s.freeze_count);
    d["stepped_count"] = static_cast<std::int64_t>(s.stepped_count);
    d["dropped_ticks"] = static_cast<std::int64_t>(s.dropped_ticks);
    return d;
}

String RgSimulation::get_terrain_surface_name() const {
    return session_ ? String(session_->terrain_surface_name().c_str()) : String();
}

godot::Vector3 RgSimulation::get_render_origin_session() const {
    if (!origin_rebase_) return godot::Vector3();
    const ps::Vec3 o = origin_rebase_->origin(); // RAW session-frame (east, north, up) - no basis conversion
    return godot::Vector3(static_cast<float>(o.x), static_cast<float>(o.y), static_cast<float>(o.z));
}

void RgSimulation::retry_failed_tiles() {
    if (session_) session_->retry_failed_tiles();
}

void RgSimulation::relocate_vehicle(double session_x, double session_y, double yaw_deg, double speed_mps) {
    if (session_) session_->request_relocate(session_x, session_y, yaw_deg * (3.14159265358979323846 / 180.0), speed_mps);
}

void RgSimulation::reset_vehicle_to_spawn() {
    if (session_) session_->request_reset_to_spawn();
}

void RgSimulation::flip_vehicle_upright() {
    if (session_) session_->request_flip_upright();
}

std::int64_t RgSimulation::get_step_count() const {
    return session_ ? static_cast<std::int64_t>(frame_snapshot().tick) : 0;
}

double RgSimulation::get_sim_time() const { return session_ ? frame_snapshot().sim_time : 0.0; }

double RgSimulation::get_tick_rate_hz() const { return session_ ? session_->world().dt() > 0.0 ? 1.0 / session_->world().dt() : 0.0 : 0.0; }

std::int64_t RgSimulation::get_body_count() const { return session_ ? 2 : 0; }

godot::String RgSimulation::get_build_info() const {
    // NDEBUG matches CMake's own Release/RelWithDebInfo default flags (both
    // define it, Debug does not) - the same signal an optimised-vs-debug
    // build reports itself with everywhere else in this codebase.
#ifdef NDEBUG
    const bool optimized = true;
#else
    const bool optimized = false;
#endif
    std::string info = "optimized=";
    info += optimized ? "yes" : "no";
    info += " build_type=";
    info += RG_BUILD_CONFIG;
    info += " source_revision=";
    info += RG_SOURCE_REV;
    return String(info.c_str());
}

godot::Vector3 RgSimulation::get_world_origin_godot_position() const {
    if (!origin_rebase_) return godot::Vector3();
    return iso_to_godot(ps::Vec3{0.0, 0.0, 0.0}, origin_rebase_->origin());
}

godot::Vector3 RgSimulation::rebase_focus(const godot::Vector3& focus_godot_position) {
    if (!origin_rebase_) return focus_godot_position;
    const ps::Vec3 absolute = godot_to_iso(focus_godot_position, origin_rebase_->origin());
    origin_rebase_->update(absolute);
    return iso_to_godot(absolute, origin_rebase_->origin());
}

void RgSimulation::add_adapter_time_us(std::int64_t us) {
    adapter_time_us_accum_.fetch_add(us, std::memory_order_relaxed);
}

std::int64_t RgSimulation::consume_adapter_frame_time_us() {
    return adapter_time_us_accum_.exchange(0, std::memory_order_relaxed);
}

const rg::FrameSnapshot& RgSimulation::frame_snapshot() const {
    const auto frame=static_cast<std::uint64_t>(godot::Engine::get_singleton()->get_process_frames());
    if (!render_snapshot_ || render_snapshot_frame_!=frame) {
        // One immutable tick for every camera, model, wheel, HUD and audio
        // presentation reader in this rendered frame. Never change physics.
        render_snapshot_=session_->snapshot();
        render_snapshot_frame_=frame;
    }
    return *render_snapshot_;
}

ps::Pose RgSimulation::render_chassis_pose() const {
    if (!session_) return ps::Pose{};
    const auto frame = static_cast<std::uint64_t>(godot::Engine::get_singleton()->get_process_frames());
    if (render_pose_frame_ == frame) return render_chassis_pose_;
    render_pose_frame_ = frame;
    render_sample_fresh_ = false;
    // Nominal-clock sample (Session::sample_render_poses): at most one per rendered frame, so every
    // reader of the chassis pose in this frame (camera, model, audio listener) sees the same pose.
    if (render_interpolation_ && session_->running()) {
        const auto t = ps_godot::render_time_for(ps_godot::SimClock::now(), session_->tick_period_s(), render_delay_ticks_);
        if (session_->sample_render_poses(t, render_sample_) && render_sample_.valid && !render_sample_.poses.empty()) {
            render_chassis_pose_ = render_sample_.poses[0];
            render_sample_fresh_ = true;
            return render_chassis_pose_;
        }
    }
    render_chassis_pose_ = frame_snapshot().chassis_pose;
    return render_chassis_pose_;
}

godot::Dictionary RgSimulation::get_render_diagnostics() const {
    godot::Dictionary d;
    if (!session_) return d;
    const ps_godot::PoseHistory& h = session_->render_pose_history();
    d["interpolation"] = render_interpolation_;
    d["delay_ticks"] = render_delay_ticks_;
    d["frames_sampled"] = static_cast<std::int64_t>(h.frames_sampled());
    d["frames_late"] = static_cast<std::int64_t>(h.frames_late());
    d["frames_early"] = static_cast<std::int64_t>(h.frames_early());
    d["frames_stepped"] = static_cast<std::int64_t>(h.frames_stepped());
    d["last_alpha"] = render_sample_.alpha;
    return d;
}

godot::Transform3D RgSimulation::get_body_transform(const String& body_name) const {
    if (!session_) return godot::Transform3D();
    const std::string name = to_std_string(body_name);
    ps::Pose pose;
    if (name == "chassis") {
        pose = render_chassis_pose();
    } else if (name == "npc_truck") {
        pose=frame_snapshot().truck.pose;
    } else if (name == "ground") {
        pose = ps::Pose::identity(); // static, built at the origin (session.cpp)
    } else {
        return godot::Transform3D();
    }
    return iso_to_godot_transform(pose, origin_rebase_ ? origin_rebase_->origin() : ps::Vec3{});
}

godot::Variant RgSimulation::get_camera_ground_height(godot::Vector3 position) const {
    if (!session_) return {};
    const auto origin=origin_rebase_?origin_rebase_->origin():ps::Vec3{};
    const auto terrain=session_->world_terrain();
    if (!terrain) return -origin.z;
    const auto p=godot_to_iso(position,origin);
    const auto height=g2m::world::sample_height_bilinear([&terrain](const auto& key){return terrain->cached_height_tile(key);},terrain->frame().zone(),terrain->frame().e0_m(),terrain->frame().n0_m(),p.x,p.y);
    return height?godot::Variant(*height-origin.z):godot::Variant{};
}

godot::Dictionary RgSimulation::get_aero_state() const {
    godot::Dictionary d;if(!session_)return d;const auto& a=frame_snapshot().aero;
    d["coefficient_map_active"]=a.coefficient_map_active;d["coefficient_map_ground_missing"]=a.coefficient_map_ground_missing;d["coefficient_map_clamped_axes"]=a.coefficient_map_clamped_axes;
    godot::Array map_inputs,map_coefficients;for(auto value:a.coefficient_map_inputs)map_inputs.push_back(value);for(auto value:a.coefficient_map_coefficients)map_coefficients.push_back(value);
    d["coefficient_map_inputs"]=map_inputs;d["coefficient_map_coefficients"]=map_coefficients;
    d["enabled"]=a.enabled;d["airspeed_m_s"]=a.airspeed_m_s;d["drag_n"]=a.drag_n;d["downforce_n"]=a.downforce_n;d["side_force_n"]=a.side_force_n;
    d["front_balance"]=a.front_balance;d["wing_pitch_offset_deg"]=a.wing_pitch_offset_deg;d["wing_lift_m"]=a.wing_lift_m;
    d["fan_power_w"]=a.fan_power_w;d["wake_factor"]=a.wake_factor;d["air_density"]=a.environment.air_density;d["temperature_k"]=a.environment.temperature_k;d["pressure_pa"]=a.environment.pressure_pa;
    d["wind_world_m_s"]=godot::Vector3(a.environment.wind_world_m_s.x,a.environment.wind_world_m_s.y,a.environment.wind_world_m_s.z);
    d["force_world_n"]=godot::Vector3(a.force_world.x,a.force_world.y,a.force_world.z);d["moment_world_nm"]=godot::Vector3(a.moment_world.x,a.moment_world.y,a.moment_world.z);
    d["fan_energy_remaining_j"]=a.fan_energy_remaining_j;
    godot::Array surfaces;for(const auto& st:a.surfaces){godot::Dictionary surface;surface["name"]=String(st.name.c_str());surface["alpha_deg"]=st.alpha_rad*180/3.141592653589793;surface["beta_deg"]=st.beta_rad*180/3.141592653589793;surface["cl"]=st.cl;surface["cd"]=st.cd;surface["clearance_m"]=st.clearance_m;surface["ground_multiplier"]=st.ground_multiplier;surface["dynamic_pressure_pa"]=st.dynamic_pressure_pa;surface["force_world_n"]=godot::Vector3(st.force_world.x,st.force_world.y,st.force_world.z);surfaces.append(surface);}d["surfaces"]=surfaces;
    return d;
}

void RgSimulation::set_weather_source(const godot::Ref<RgSky>& sky) { weather_sky_ = sky; }

void RgSimulation::prepare_weather() {
    weather_sync_.reset();
    next_weather_.reset();
    const rg::TimeWeather* tw = weather_sky_.is_valid() ? weather_sky_->time_weather() : nullptr;
    if (tw == nullptr || !tw->climate()) return;
    std::string err;
    auto w = rg::session_weather_for(*tw, &err);
    if (!w) {
        godot::UtilityFunctions::push_warning(String("weather: ") + String::utf8(err.c_str()) + " (no physics weather this load)");
        return;
    }
    next_weather_ = std::make_shared<const rg::SessionWeather>(std::move(*w));
}

int RgSimulation::sync_weather() {
    const rg::TimeWeather* tw = weather_sky_.is_valid() ? weather_sky_->time_weather() : nullptr;
    if (!session_ || tw == nullptr) return 0;
    return weather_sync_.sync(*tw, frame_snapshot().weather, *session_);
}

godot::String RgSimulation::load_wet_look(const godot::String& path) {
    std::string err;
    auto cfg = rg::load_wet_look_config(std::string(path.utf8().get_data()), &err);
    if (!cfg) return godot::String::utf8(err.c_str());
    wet_look_ = rg::WetLookFilter(*cfg);
    return godot::String();
}

godot::String RgSimulation::load_snow_look(const godot::String& path) {
    std::string err;
    auto cfg = rg::load_snow_look_config(std::string(path.utf8().get_data()), &err);
    if (!cfg) return godot::String::utf8(err.c_str());
    snow_look_cfg_ = *cfg;
    return godot::String();
}

godot::PackedFloat32Array RgSimulation::get_snow_look_static() const {
    godot::PackedFloat32Array out;
    if (!snow_look_cfg_) return out;
    for (const float f : rg::snow_look_static(snow_look_cfg_->road)) out.append(f);
    return out;
}

godot::PackedFloat32Array RgSimulation::get_snow_look_at(double snow_mm, double water_mm, double air_temp_c) const {
    godot::PackedFloat32Array look;
    if (!snow_look_cfg_) return look;
    for (int i = 0; i < 1 + rg::kRoadTierCount; ++i) {
        const rg::SnowClassConfig& cls = i == 0 ? snow_look_cfg_->ground : snow_look_cfg_->road;
        for (const float f : rg::snow_look_pack(rg::snow_look(cls, *snow_look_cfg_, snow_mm, water_mm, air_temp_c))) look.append(f);
    }
    return look;
}

godot::Dictionary RgSimulation::get_wet_look(double dt_s) {
    double water = 0.0, precip = 0.0, temp = 15.0, snow = 0.0;
    std::array<double, rg::kRoadTierCount> tier_snow_mm{};
    if (session_) {
        const rg::WeatherSnapshot& w = frame_snapshot().weather;
        if (w.installed) {
            water = w.wheel_water_mm; precip = w.precip_mm_h; temp = w.air_temp_c; snow = w.wheel_snow_mm;
            tier_snow_mm = w.road_tier_snow_mm;
        }
    }
    const rg::WetLook& v = wet_look_.update(water, precip, temp, dt_s, snow);
    godot::Dictionary d;
    d["wetness"] = v.wetness;
    d["puddles"] = v.puddles;
    d["drops"] = v.drops;
    d["flakes"] = v.flakes;
    d["snow"] = v.snow;
    // Road clearing tiers: snow_cover() (the same 0..1 normalisation as "snow") of the physics classes road_t1 .. road_t6,
    // the values of the shader globals rg_snow_t1 .. rg_snow_t6 (SurfaceMaterials.set_tier_snow). Six zeros without tiers.
    const auto tier_cover = rg::road_tier_snow_cover(tier_snow_mm, wet_look_.config());
    godot::PackedFloat32Array tiers;
    for (const double c : tier_cover) tiers.append(static_cast<float>(c));
    d["tier_snow"] = tiers;
    if (snow_look_cfg_) {
        godot::PackedFloat32Array look;
        auto push = [&](const rg::SnowClassConfig& cls, double mm) {
            for (const float f : rg::snow_look_pack(rg::snow_look(cls, *snow_look_cfg_, mm, water, temp))) look.append(f);
        };
        push(snow_look_cfg_->ground, snow);
        for (const double mm : tier_snow_mm) push(snow_look_cfg_->road, mm);
        d["snow_look"] = look;
    }
    return d;
}

namespace {
godot::String cheat_blocked(const rg::Session* session, const godot::Ref<RgSky>& sky) {
    if (!session) return "no session";
    if (!session->weather_installed()) return "no physics weather";
    if (sky.is_valid() && sky->is_server_authoritative()) return "the world server decides the weather";
    return {};
}
double dict_number(const godot::Dictionary& d, const char* key, double fallback) {
    const godot::String k(key);
    return d.has(k) ? static_cast<double>(d[k]) : fallback;
}
} // namespace

godot::Vector3 RgSimulation::get_wind_godot() const {
    if (!session_) return godot::Vector3();
    const ps::Vec3& w = frame_snapshot().aero.environment.wind_world_m_s;
    return godot::Vector3(static_cast<float>(-w.y), static_cast<float>(w.z), static_cast<float>(-w.x));
}

godot::String RgSimulation::load_tyre_smoke(const godot::String& path) {
    std::string err;
    auto cfg = rg::load_tyre_smoke_config(std::string(path.utf8().get_data()), &err);
    if (!cfg) return godot::String::utf8(err.c_str());
    tyre_smoke_cfg_ = *cfg;
    tyre_smoke_wheels_.clear();
    tyre_smoke_path_ = std::string(path.utf8().get_data());
    if (session_) {
        const std::string e = session_->load_tyre_smoke(tyre_smoke_path_);
        if (!e.empty()) return godot::String::utf8(e.c_str());
    }
    return godot::String();
}

void RgSimulation::apply_tyre_smoke_to_session() {
    if (!session_) return;
    if (!tyre_smoke_path_.empty()) {
        const std::string e = session_->load_tyre_smoke(tyre_smoke_path_);
        if (!e.empty()) godot::UtilityFunctions::push_warning(godot::String::utf8(e.c_str()));
    }
    rg::ISmokeStaticSource* src = smoke_test_source_ ? smoke_test_source_.get() : (smoke_buildings_source_ ? smoke_buildings_source_.get() : nullptr);
    session_->set_tyre_smoke_external_source(src);
}

godot::Array RgSimulation::get_tyre_smoke_grids() {
    godot::Array out;
    if (!session_) return out;
    const ps::Vec3 origin = origin_rebase_ ? origin_rebase_->origin() : ps::Vec3{};
    const int count = session_->tyre_smoke_grid_count();
    for (int i = 0; i < count; ++i) {
        rg::SmokeGridView v;
        session_->tyre_smoke_grid_view(i, v);
        if (!v.valid) continue;
        godot::Dictionary d;
        d["empty"] = v.empty;
        d["car"] = v.car;
        const ps::Vec3 abs{v.origin[0], v.origin[1], v.origin[2]};
        d["origin"] = rg_godot::iso_to_godot(abs, origin);
        // The grid's own axes in Godot: iso (cos, sin, 0) and (-sin, cos, 0) through iso_to_godot_dir's map.
        d["x_axis"] = godot::Vector3(static_cast<float>(-v.sin_yaw), 0.0f, static_cast<float>(-v.cos_yaw));
        d["y_axis"] = godot::Vector3(static_cast<float>(-v.cos_yaw), 0.0f, static_cast<float>(v.sin_yaw));
        d["cell_m"] = v.cell_m;
        d["nx"] = v.nx;
        d["ny"] = v.ny;
        d["nz"] = v.nz;
        godot::PackedByteArray bytes;
        if (v.bytes && v.rgba) {
            bytes.resize(static_cast<std::int64_t>(v.bytes));
            std::memcpy(bytes.ptrw(), v.rgba, v.bytes);
        }
        d["rgba"] = bytes;
        out.push_back(d);
    }
    return out;
}

godot::Dictionary RgSimulation::get_tyre_smoke_cost() const {
    godot::Dictionary d;
    if (!session_) return d;
    const rg::TyreSmokeCost c = session_->tyre_smoke_cost();
    d["sim_ms"] = c.sim_ms;
    d["splat_ms"] = c.splat_ms;
    d["sdf_ms"] = c.sdf_ms;
    d["alive"] = static_cast<int>(c.alive);
    d["emitted"] = static_cast<int>(c.emitted);
    d["sdf_valid"] = c.sdf_valid;
    d["sdf_building"] = c.sdf_building;
    return d;
}

void RgSimulation::set_tyre_smoke_wetness(double wetness) {
    if (session_) session_->set_tyre_smoke_wetness(wetness);
}

void RgSimulation::set_tyre_smoke_camera_distance(double distance_m) {
    if (session_) session_->set_tyre_smoke_camera_distance(distance_m);
}

void RgSimulation::clear_tyre_smoke() {
    if (session_) session_->clear_tyre_smoke();
}

void RgSimulation::set_tyre_smoke_player_cabin(const godot::Vector3& centre, const godot::Vector3& half) {
    if (!session_) return;
    const double c[3] = {centre.x, centre.y, centre.z};
    const double h[3] = {half.x, half.y, half.z};
    session_->set_tyre_smoke_player_cabin(c, h);
}

void RgSimulation::sync_tyre_smoke_world() {
    if (!session_) return;
    const rg::FrameSnapshot& f = frame_snapshot();
    sync_cinematic_obstacles(f.chassis_pose.position.x, f.chassis_pose.position.y);
}

godot::Dictionary RgSimulation::add_tyre_smoke_test_building(double ahead_m, double half_width_m, double half_length_m, double height_m) {
    godot::Dictionary out;
    if (!session_) return out;
    const rg::FrameSnapshot& f = frame_snapshot();
    const ps::Vec3 fwd3 = f.chassis_pose.orientation.rotate(ps::Vec3::unit_x());
    const double flat = std::sqrt(fwd3.x * fwd3.x + fwd3.y * fwd3.y);
    const ps::Vec3 fwd = flat > 1e-6 ? ps::Vec3{fwd3.x / flat, fwd3.y / flat, 0.0} : ps::Vec3{1.0, 0.0, 0.0};
    const ps::Vec3 car = f.chassis_pose.position;
    const double cx = car.x + fwd.x * ahead_m, cy = car.y + fwd.y * ahead_m;
    const double hw = std::max(half_width_m, 0.5), hl = std::max(half_length_m, 0.5), h = std::max(height_m, 1.0);
    smoke_test_footprints_ = std::make_unique<rg::BuildingFootprints>();
    smoke_test_footprints_->add({{cx - hw, cy - hl}, {cx + hw, cy - hl}, {cx + hw, cy + hl}, {cx - hw, cy + hl}}, car.z - 1.0, car.z - 1.0 + h);
    smoke_test_source_ = std::make_unique<rg::BuildingsStaticSource>(*smoke_test_footprints_);
    session_->set_tyre_smoke_external_source(smoke_test_source_.get());
    const ps::Vec3 origin = origin_rebase_ ? origin_rebase_->origin() : ps::Vec3{};
    const ps::Vec3 centre{cx, cy, car.z - 1.0 + h * 0.5};
    out["centre"] = rg_godot::iso_to_godot(centre, origin);
    // Godot axes: x = -session y, y = session z, z = -session x.
    out["size"] = godot::Vector3(static_cast<float>(2.0 * hl), static_cast<float>(h), static_cast<float>(2.0 * hw));
    return out;
}

void RgSimulation::clear_tyre_smoke_test_building() {
    if (session_) session_->set_tyre_smoke_external_source(smoke_buildings_source_ ? smoke_buildings_source_.get() : nullptr);
    smoke_test_source_.reset();
    smoke_test_footprints_.reset();
}

godot::Dictionary RgSimulation::get_tyre_smoke_config() const {
    godot::Dictionary d;
    if (!tyre_smoke_cfg_) return d;
    const rg::TyreSmokeConfig& c = *tyre_smoke_cfg_;
    d["lifetime_s"] = c.lifetime_s;
    d["pool"] = rg::tyre_smoke_pool(c);
    d["max_rate_per_s"] = c.max_rate_per_s;
    d["scene_particle_budget"] = c.scene_particle_budget;
    d["size_start_m"] = c.size_start_m;
    d["size_end_m"] = c.size_end_m;
    d["rise_mps2"] = c.rise_mps2;
    d["drag_per_s"] = c.drag_per_s;
    d["exit_speed_max_mps"] = c.exit_speed_max_mps;
    d["sigma_per_m"] = c.sigma_per_m;
    d["g_forward"] = c.g_forward;
    d["light_gain"] = c.light_gain;
    d["light_ambient_min"] = c.light_ambient_min;
    d["light_sun_iso"] = c.light_sun_iso;
    d["soft_m"] = c.soft_m;
    d["exit_spread_deg"] = c.exit_spread_deg;
    d["fade_in_s"] = c.fade_in_s;
    d["collision_bounce"] = c.collision_bounce;
    d["collision_friction"] = c.collision_friction;
    d["burst_particles"] = c.burst_particles;
    d["burst_size_m"] = c.burst_size_m;
    d["grid_max_grids"] = c.grid_max_grids;
    d["grid_cells_x"] = c.grid_cells_x;
    d["grid_cells_y"] = c.grid_cells_y;
    d["grid_cells_z"] = c.grid_cells_z;
    d["grid_density_full"] = c.grid_density_full;
    d["grid_edge_fade_cells"] = c.grid_edge_fade_cells;
    d["grid_noise_scale"] = c.grid_noise_scale;
    d["grid_noise_strength"] = c.grid_noise_strength;
    d["grid_noise_wind"] = c.grid_noise_wind;
    d["grid_noise_rise_per_s"] = c.grid_noise_rise_per_s;
    d["grid_detail_scale"] = c.grid_detail_scale;
    d["grid_wisp_strength"] = c.grid_wisp_strength;
    d["light_multi_scatter"] = c.light_multi_scatter;
    d["grid_raymarch_steps_near"] = c.grid_raymarch_steps_near;
    d["grid_raymarch_steps_far"] = c.grid_raymarch_steps_far;
    d["grid_raymarch_far_distance_m"] = c.grid_raymarch_far_distance_m;
    d["grid_shadow_steps"] = c.grid_shadow_steps;
    d["grid_shadow_distance_m"] = c.grid_shadow_distance_m;
    return d;
}

godot::Array RgSimulation::update_tyre_smoke(const String& vehicle_name, double wetness, double dt_s, double ratio_cap, double size_boost) {
    godot::Array out;
    if (!tyre_smoke_cfg_ || !has_vehicle(vehicle_name)) return out;
    const std::string name = session_->vehicle_desc().name;
    if (telemetry_static_owner_ != session_.get() || telemetry_static_vehicle_ != name) {
        telemetry_static_ = rg::telemetry_static(session_->vehicle_desc(), &session_->surface_table());
        telemetry_static_owner_ = session_.get();
        telemetry_static_vehicle_ = name;
    }
    const rg::FrameSnapshot& snap = frame_snapshot();
    const std::vector<rg::TyreSmokeInput> inputs = rg::tyre_smoke_inputs(snap, telemetry_static_, wetness);
    if (tyre_smoke_owner_ != session_.get() || tyre_smoke_wheels_.size() != inputs.size()) {
        tyre_smoke_wheels_.assign(inputs.size(), rg::TyreSmokeWheel{});
        tyre_smoke_owner_ = session_.get();
    }
    const rg::TyreSmokeShare share{ratio_cap, size_boost};
    for (std::size_t i = 0; i < inputs.size(); ++i) {
        const rg::TyreSmokeOutput o = tyre_smoke_wheels_[i].update(inputs[i], *tyre_smoke_cfg_, share, dt_s);
        godot::Dictionary e;
        e["intensity"] = o.intensity;
        e["rate_per_s"] = o.rate_per_s;
        e["amount_ratio"] = o.amount_ratio;
        e["opacity"] = o.opacity;
        e["size_scale"] = o.size_scale;
        e["rgb"] = godot::Color(static_cast<float>(o.rgb[0]), static_cast<float>(o.rgb[1]), static_cast<float>(o.rgb[2]));
        e["exit_speed_mps"] = o.exit_speed_mps;
        e["lateral_centre"] = o.lateral_centre;
        e["lateral_half"] = o.lateral_half;
        e["hottest_c"] = o.hottest_c;
        e["slip_power_w"] = inputs[i].slip_power_w;
        e["puff"] = o.puff;
        e["puff_particles"] = o.puff_particles;
        e["puff_size_m"] = o.puff_size_m;
        e["puff_opacity"] = o.puff_opacity;
        out.push_back(e);
    }
    return out;
}

godot::String RgSimulation::load_tyre_spray(const godot::String& path) {
    std::string err;
    auto cfg = rg::load_tyre_spray_config(std::string(path.utf8().get_data()), &err);
    if (!cfg) return godot::String::utf8(err.c_str());
    tyre_spray_cfg_ = *cfg;
    tyre_spray_wheels_.clear();
    return {};
}

void RgSimulation::set_tyre_spray_override(double water_film_mm, double snow_depth_mm) {
    tyre_spray_override_water_mm_ = water_film_mm;
    tyre_spray_override_snow_mm_ = snow_depth_mm;
}

godot::Dictionary RgSimulation::get_tyre_spray_config() const {
    godot::Dictionary d;
    if (!tyre_spray_cfg_) return d;
    godot::Array pools;
    for (int m = 0; m < rg::kSprayMaterialCount; ++m) pools.push_back(rg::tyre_spray_pool(*tyre_spray_cfg_, static_cast<rg::SprayMaterial>(m)));
    d["pools"] = pools;
    d["scene_particle_budget"] = tyre_spray_cfg_->scene_particle_budget;
    return d;
}

godot::Array RgSimulation::update_tyre_spray(double dt_s) {
    godot::Array out;
    if (!tyre_spray_cfg_ || !session_) return out;
    const std::string name = session_->vehicle_desc().name;
    if (telemetry_static_owner_ != session_.get() || telemetry_static_vehicle_ != name) {
        telemetry_static_ = rg::telemetry_static(session_->vehicle_desc(), &session_->surface_table());
        telemetry_static_owner_ = session_.get();
        telemetry_static_vehicle_ = name;
    }
    const rg::FrameSnapshot& snap = frame_snapshot();
    if (tyre_spray_owner_ != session_.get() || tyre_spray_wheels_.size() != snap.wheels.size()) {
        tyre_spray_wheels_.assign(snap.wheels.size(), rg::TyreSprayWheel{});
        std::vector<double> xs;
        for (const auto& w : session_->vehicle_desc().wheels) xs.push_back(static_cast<double>(w.attachment_local.x));
        tyre_spray_rear_ = rg::tyre_spray_rear_flags(xs);
        tyre_spray_owner_ = session_.get();
    }
    std::vector<rg::TyreSprayInput> inputs = rg::tyre_spray_inputs(snap, telemetry_static_, tyre_spray_rear_);
    for (rg::TyreSprayInput& in : inputs) {
        if (tyre_spray_override_water_mm_ >= 0.0) in.water_film_mm = tyre_spray_override_water_mm_;
        if (tyre_spray_override_snow_mm_ >= 0.0) in.snow_depth_mm = tyre_spray_override_snow_mm_;
    }
    for (std::size_t i = 0; i < inputs.size() && i < tyre_spray_wheels_.size(); ++i) {
        const rg::TyreSprayOutput o = tyre_spray_wheels_[i].update(inputs[i], *tyre_spray_cfg_, dt_s);
        godot::Dictionary e;
        e["rear"] = inputs[i].rear;
        e["surface"] = godot::String::utf8(inputs[i].surface.c_str());
        godot::Array chans;
        for (int m = 0; m < rg::kSprayMaterialCount; ++m) {
            const rg::SprayChannel& c = o.ch[static_cast<std::size_t>(m)];
            godot::Dictionary cd;
            cd["name"] = godot::String(rg::spray_material_name(static_cast<rg::SprayMaterial>(m)));
            cd["amount"] = c.amount;
            cd["rate_per_s"] = c.rate_per_s;
            cd["ratio"] = c.ratio;
            cd["size_m"] = c.size_m;
            cd["size_end_m"] = c.size_end_m;
            cd["exit_speed_mps"] = c.exit_speed_mps;
            cd["carry"] = c.carry;
            cd["elevation_deg"] = c.elevation_deg;
            cd["spread_deg"] = c.spread_deg;
            cd["side"] = c.side;
            cd["lifetime_s"] = c.lifetime_s;
            cd["opacity"] = c.opacity;
            cd["gravity_scale"] = c.gravity_scale;
            cd["drag_per_s"] = c.drag_per_s;
            cd["rgb"] = godot::Color(static_cast<float>(c.rgb[0]), static_cast<float>(c.rgb[1]), static_cast<float>(c.rgb[2]));
            cd["pool"] = rg::tyre_spray_pool(*tyre_spray_cfg_, static_cast<rg::SprayMaterial>(m));
            chans.push_back(cd);
        }
        e["channels"] = chans;
        out.push_back(e);
    }
    return out;
}

godot::Array RgSimulation::allocate_tyre_smoke_budget(const godot::Array& cars) const {
    godot::Array out;
    if (!tyre_smoke_cfg_) return out;
    std::vector<rg::TyreSmokeCar> in;
    for (int i = 0; i < cars.size(); ++i) {
        const godot::Dictionary c = cars[i];
        rg::TyreSmokeCar car;
        car.emitters = static_cast<int>(dict_number(c, "emitters", 4.0));
        car.distance_m = dict_number(c, "distance_m", 0.0);
        car.visible = c.has("visible") ? static_cast<bool>(c["visible"]) : true;
        car.player = c.has("player") ? static_cast<bool>(c["player"]) : false;
        in.push_back(car);
    }
    for (const rg::TyreSmokeShare& s : rg::allocate_tyre_smoke_budget(*tyre_smoke_cfg_, in)) {
        godot::Dictionary e;
        e["ratio_cap"] = s.ratio_cap;
        e["size_boost"] = s.size_boost;
        out.push_back(e);
    }
    return out;
}

godot::Dictionary RgSimulation::get_tyre_smoke_cabin(const godot::String& model_id, const godot::Vector3& lo, const godot::Vector3& hi) const {
    godot::Dictionary d;
    if (!tyre_smoke_cfg_) return d;
    const double a[3] = {lo.x, lo.y, lo.z};
    const double b[3] = {hi.x, hi.y, hi.z};
    const rg::TyreSmokeBox box = rg::cabin_volume(a, b, rg::tyre_smoke_cabin(*tyre_smoke_cfg_, std::string(model_id.utf8().get_data())));
    d["centre"] = godot::Vector3(static_cast<float>(box.centre[0]), static_cast<float>(box.centre[1]), static_cast<float>(box.centre[2]));
    d["half"] = godot::Vector3(static_cast<float>(box.half[0]), static_cast<float>(box.half[1]), static_cast<float>(box.half[2]));
    return d;
}

godot::String RgSimulation::apply_weather_cheat(const godot::Dictionary& v) {
    if (const godot::String why = cheat_blocked(session_.get(), weather_sky_); !why.is_empty()) return why;
    rg::CustomWeather c;
    c.rain_mm_h = dict_number(v, "rain_mm_h", c.rain_mm_h);
    if (v.has("type")) c.type = std::string(godot::String(v["type"]).utf8().get_data());
    c.air_temp_c = dict_number(v, "air_temp_c", c.air_temp_c);
    c.visibility_m = dict_number(v, "visibility_m", c.visibility_m);
    c.wind_m_s = dict_number(v, "wind_m_s", c.wind_m_s);
    c.wind_dir_deg = dict_number(v, "wind_dir_deg", c.wind_dir_deg);
    c.gust_factor = dict_number(v, "gust_factor", c.gust_factor);
    c.cloud_pct = dict_number(v, "cloud_pct", c.cloud_pct);
    c.rh_pct = dict_number(v, "rh_pct", c.rh_pct);
    c.lightning_per_min = dict_number(v, "lightning_per_min", c.lightning_per_min);
    std::string err;
    const auto preset = rg::custom_weather_preset(c, &err);
    if (!preset) return godot::String::utf8(err.c_str());
    session_->set_custom_weather(*preset);
    return {};
}

godot::String RgSimulation::set_snow_depth_cm(double depth_cm) {
    if (const godot::String why = cheat_blocked(session_.get(), weather_sky_); !why.is_empty()) return why;
    std::string err;
    const auto m = rg::snow_depth_m(depth_cm, &err);
    if (!m) return godot::String::utf8(err.c_str());
    session_->set_snow_depth_m(*m);
    return {};
}

godot::String RgSimulation::normal_weather() {
    if (const godot::String why = cheat_blocked(session_.get(), weather_sky_); !why.is_empty()) return why;
    session_->restore_normal_weather();
    return {};
}

godot::Dictionary RgSimulation::get_weather_state() const {
    godot::Dictionary d;
    if (!session_) return d;
    const rg::WeatherSnapshot& w = frame_snapshot().weather;
    d["installed"] = w.installed;
    d["env_time_s"] = w.env_time_s;
    d["air_temp_c"] = w.air_temp_c;
    d["precip_mm_h"] = w.precip_mm_h;
    d["cloud_cover"] = w.cloud_cover;
    d["rh"] = w.rh;
    d["lightning_per_min"] = w.lightning_per_min;
    d["visibility_m"] = w.visibility_m;
    d["label"] = godot::String::utf8(rg::physics_weather_label(w.precip_mm_h, w.air_temp_c, w.cloud_cover).c_str());
    d["cheat_active"] = session_->weather_cheat_active();
    d["wheel_surface"] = String(w.wheel_surface.c_str());
    d["wheel_water_mm"] = w.wheel_water_mm;
    d["wheel_snow_mm"] = w.wheel_snow_mm;
    d["wheel_ice_mm"] = w.wheel_ice_mm;
    d["wheel_condition_factor"] = w.wheel_condition_factor;
    d["wheel_condition"] = w.wheel_condition;
    d["wheel_snow_depth_mm"] = w.wheel_snow_depth_mm;
    return d;
}

godot::Dictionary RgSimulation::get_steering_kinematics() const {
    godot::Dictionary result;
    if (!session_) return result;
    const auto& snapshot=frame_snapshot();
    const auto transform=iso_to_godot_transform(snapshot.chassis_pose,ps::Vec3{});
    const auto& v=snapshot.chassis_motion.linear;
    const godot::Vector3 velocity(-v.y,v.z,-v.x);
    result["forward_mps"]=velocity.dot(transform.basis.get_column(0));
    result["left_mps"]=velocity.dot(transform.basis.get_column(1));
    result["yaw_rad_s"]=snapshot.chassis_motion.angular.z;
    result["upright"]=transform.basis.get_column(2).dot(godot::Vector3(0,1,0));
    result["relocations"]=static_cast<std::int64_t>(session_->streaming_status().relocations);
    return result;
}

float RgSimulation::get_body_speed_mps(const String& body_name) const {
    if (!session_ || to_std_string(body_name) != "chassis") return 0.0f;
    return static_cast<float>(frame_snapshot().chassis_motion.linear.length());
}

float RgSimulation::get_airspeed_mps() const {
    if (!session_) return 0.0f;
    const auto& snap = frame_snapshot();
    if (snap.aero.enabled) return static_cast<float>(snap.aero.airspeed_m_s);
    const auto& v = snap.chassis_motion.linear;
    const auto& w = snap.aero.environment.wind_world_m_s;
    const double dx = v.x - w.x, dy = v.y - w.y, dz = v.z - w.z;
    return static_cast<float>(std::sqrt(dx * dx + dy * dy + dz * dz));
}

void RgSimulation::set_control(const String& channel, double value) {
    if (session_) session_->set_control(to_std_string(channel), value);
}

double RgSimulation::get_control(const String& channel) const {
    return session_ ? session_->get_control(to_std_string(channel)) : 0.0;
}

bool RgSimulation::has_vehicle(const String& vehicle_name) const {
    return session_ && to_std_string(vehicle_name) == session_->vehicle_desc().name;
}

godot::PackedStringArray RgSimulation::get_vehicle_names() const {
    godot::PackedStringArray out;
    if (session_) out.push_back(String(session_->vehicle_desc().name.c_str()));
    return out;
}

std::int64_t RgSimulation::get_vehicle_wheel_count(const String& vehicle_name) const {
    if (!has_vehicle(vehicle_name)) return 0;
    return static_cast<std::int64_t>(frame_snapshot().wheels.size());
}

String RgSimulation::get_wheel_name(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return String();
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return String();
    return String(wheels[static_cast<std::size_t>(wheel_index)].name.c_str());
}

float RgSimulation::get_wheel_load_n(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].state.load);
}

float RgSimulation::get_wheel_slip_ratio(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].state.slip_ratio);
}

float RgSimulation::get_wheel_slip_angle(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].state.slip_angle);
}

String RgSimulation::get_wheel_surface_name(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return String();
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return String();
    const ps::SurfaceId surface = wheels[static_cast<std::size_t>(wheel_index)].state.surface;
    return String(session_->surface_table().name_for(surface).c_str());
}

float RgSimulation::get_wheel_width(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto* w = wheel_desc(*session_, wheel_index);
    return w != nullptr ? static_cast<float>(w->wheel_width) : 0.0f;
}

godot::Vector3 RgSimulation::get_wheel_attachment_local(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return godot::Vector3();
    const ps::vehicle::WheelDesc* w = wheel_desc(*session_, wheel_index);
    if (w == nullptr) return godot::Vector3();
    return godot::Vector3(static_cast<float>(w->attachment_local.x), static_cast<float>(w->attachment_local.y),
                          static_cast<float>(w->attachment_local.z));
}

bool RgSimulation::get_wheel_steered(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return false;
    const ps::vehicle::WheelDesc* w = wheel_desc(*session_, wheel_index);
    return w != nullptr && w->steered;
}

bool RgSimulation::get_wheel_is_front(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return false;
    const ps::vehicle::WheelDesc* w = wheel_desc(*session_, wheel_index);
    return w != nullptr && w->is_front;
}

float RgSimulation::get_wheel_compression(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].state.suspension_travel);
}

float RgSimulation::get_wheel_spin_angle(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].state.spin_angle);
}

float RgSimulation::get_wheel_steer_angle(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].state.steer_angle);
}

void RgSimulation::configure_dashboard(const godot::Dictionary& d) {
    rg::DashboardConfig c;
    c.battery_low_soc = d.get("battery_low_soc", c.battery_low_soc);
    c.battery_critical_soc = d.get("battery_critical_soc", c.battery_critical_soc);
    c.motor_dial_tick_krpm = d.get("motor_dial_tick_krpm", c.motor_dial_tick_krpm);
    c.motor_dial_max_krpm = d.get("motor_dial_max_krpm", c.motor_dial_max_krpm);
    dashboard_config_ = c;
}

godot::Dictionary RgSimulation::get_vehicle_gauge_info(const String& vehicle_name) const {
    godot::Dictionary d;
    if (!has_vehicle(vehicle_name)) return d;

    ps::real idle_rpm = 0.0, limiter_rpm = 0.0;
    double fuel_capacity_kg=0, fuel_density_kg_m3=0, clutch_capacity_nm=0;
    std::int64_t gear_count = 0;
    for (const auto& c : session_->vehicle_desc().powertrain.components) {
        if (const auto* engine = std::get_if<ps::drivetrain::TorqueMapEngineDesc>(&c.params)) {
            idle_rpm = engine->idle_rpm;
            limiter_rpm = engine->limiter.rpm;
        } else if (const auto* simulated = std::get_if<ps::drivetrain::SimulatedEngineDesc>(&c.params)) {
            idle_rpm = simulated->idle_rpm;
            limiter_rpm = simulated->limiter.rpm;
        } else if(const auto* motor=std::get_if<ps::drivetrain::ElectricMotorDesc>(&c.params)) {
            (void)motor; // a hybrid keeps the ICE limiter (the traction motor has its own inner scale); a pure EV takes the motor below
            gear_count=1;
        } else if (const auto* tank = std::get_if<ps::drivetrain::FuelTankDesc>(&c.params)) {
            fuel_capacity_kg += tank->capacity_kg;
            fuel_density_kg_m3 = tank->fuel.density_kg_m3;
        } else if (const auto* gearbox = std::get_if<ps::drivetrain::GearboxDesc>(&c.params)) {
            gear_count = static_cast<std::int64_t>(gearbox->forward_ratios.size());
        } else if (const auto* clutch = std::get_if<ps::drivetrain::ClutchDesc>(&c.params)) {
            clutch_capacity_nm = clutch->capacity_nm;
        }
    }
    d["idle_rpm"] = static_cast<float>(idle_rpm);
    const rg::TachScales scales = rg::tach_scales(session_->vehicle_desc(), dashboard_config_);
    if (scales.kind == rg::TachKind::Ev) limiter_rpm = scales.motor_limit_rpm;
    d["limiter_rpm"] = static_cast<float>(limiter_rpm);
    // Tachometer layout (rg/dashboard_info.h): "ice" one dial, "ev" one motor dial, "hybrid" ICE dial + inner motor scale.
    d["tach_kind"] = scales.kind == rg::TachKind::Hybrid ? "hybrid" : (scales.kind == rg::TachKind::Ev ? "ev" : "ice");
    d["motor_limit_rpm"] = scales.motor_limit_rpm;
    d["motor_dial_max_rpm"] = scales.motor_dial_max_rpm;
    d["motor_dial_tick_rpm"] = scales.motor_dial_tick_rpm;
    d["gear_count"] = gear_count;
    d["clutch_capacity_nm"] = clutch_capacity_nm; // kinetic capacity of the (first) clutch
    d["fuel_capacity_kg"] = fuel_capacity_kg;
    d["fuel_density_kg_m3"] = fuel_density_kg_m3;
    godot::PackedStringArray fitted;
    if(session_->vehicle_desc().traction_control.fitted)fitted.push_back("TC"); // physics_sim: the car's own fitment (assist unit / traction_control block)
    d["fitted_assists"] = fitted;
    return d;
}

godot::Dictionary RgSimulation::get_vehicle_powertrain(const String& vehicle_name) const {
    godot::Dictionary d;
    if (!has_vehicle(vehicle_name)) return d;
    const ps::drivetrain::PowertrainSnapshot& p = frame_snapshot().powertrain;

    d["fuel_flow_g_s"] = static_cast<double>(p.fuel_flow_g_s);
    d["fuel_mass_kg"] = static_cast<double>(p.fuel_mass_kg);
    d["boost_bar"] = p.engines.empty()?0.0:static_cast<double>(p.engines[0].boost_bar);
    d["drive_power_kw"] = static_cast<double>(p.drive_power_w / 1000.0); // tick mean of the ledger, low-passed (rg/drive_power.h)
    d["drive_power_instant_kw"] = static_cast<double>(frame_snapshot().drive_power_instant_w / 1000.0);
    bool park_fitted = false;
    for (const auto& component : session_->vehicle_desc().powertrain.components)
        park_fitted = park_fitted || std::holds_alternative<ps::drivetrain::ParkLockDesc>(component.params);
    d["park_lock_fitted"] = park_fitted;
    d["park_lock_engaged"] = p.park_lock_engaged != 0;
    {   // Check-engine lamp (damage model on a car with the thermal engine): lit while the damage changes what the physics does.
        const rg::DamageReport dr = session_->damage_report();
        d["check_engine_fitted"] = dr.present && dr.thermal && dr.enabled;
        d["check_engine"] = dr.check_engine;
    }
    // Automatic gearbox plan A1 (physics automatic_tcu): 0 manual, 1 automatic, 2 dual-clutch.
    d["transmission_kind"] = static_cast<int>(p.transmission_kind);
    d["transmission_selector"] = static_cast<int>(p.transmission_selector);
    d["transmission_manual_mode"] = p.transmission_manual_mode != 0;
    d["transmission_sport_mode"] = p.transmission_sport_mode != 0;
    d["converter_speed_ratio"] = static_cast<double>(p.converter_speed_ratio);
    d["lockup_engagement"] = static_cast<double>(p.lockup_engagement);
    d["gear"] = static_cast<int>(p.gear);
    d["gear_target"] = static_cast<int>(p.gear_target);
    d["shift_phase"] = String(shift_phase_name(p.shift_phase));
    d["rpm"] = static_cast<float>(p.engine_rpm);
    d["engine_state"] = String(engine_state_name(p.engine_state));
    d["speedo_kmh"] = static_cast<float>(p.speedo_mps * 3.6);
    d["clutch_engagement"] = static_cast<float>(p.clutch_engagement);
    d["limiter"] = !p.engines.empty() && p.engines[0].limiter_active;
    d["starter_active"] = !p.engines.empty() && p.engines[0].starter_active;
    d["dfco"] = !p.engines.empty() && p.engines[0].dfco_active;
    d["grind_active"] = p.driveline.grind_active;
    d["assist_auto_clutch"] = (p.assist_active_bits & 1u) != 0;
    d["assist_auto_blip"] = (p.assist_active_bits & 2u) != 0;
    d["assist_auto_shift"] = (p.assist_active_bits & 4u) != 0;
    d["assist_traction_control"] = (p.assist_active_bits & 8u) != 0;
    d["traction_control_intervening"] = p.traction_control_intervening;
    d["traction_torque_fraction"] = p.traction_torque_fraction;
    d["traction_estimated_speed_m_s"] = p.traction_estimated_speed_m_s;
    d["traction_positive_slip"] = p.traction_positive_slip;
    // EV one-pedal B and the hybrid Electric mode (physics_sim docs/electric_drive.md): kW / unit values of the last substep.
    d["b_mode_available"]=p.b_mode_available;d["b_mode_active"]=p.b_mode_active;d["hybrid_electric_mode"]=p.hybrid_electric_mode;
    d["hybrid_electric_leave_reason"]=static_cast<int>(p.hybrid_electric_leave_reason);
    d["b_regen_capacity_kw"]=p.b_regen_capacity_w/1000;d["b_drive_capacity_kw"]=p.b_drive_capacity_w/1000;d["b_power_command_kw"]=p.b_power_command_w/1000;
    d["b_zero_power_pedal"]=p.b_zero_power_pedal;d["b_slip_fraction"]=p.b_slip_fraction;d["b_hold_level"]=p.b_hold_level;
    d["hybrid_fitted"]=p.hybrid_fitted;d["hybrid_charging"]=p.hybrid_charging;d["hybrid_ice_requested"]=p.hybrid_ice_requested;
    d["hybrid_charge_target_soc"]=p.hybrid_charge_target_soc;d["hybrid_requested_power_kw"]=p.hybrid_requested_power_w/1000;d["hybrid_available_power_kw"]=p.hybrid_available_power_w/1000;
    d["fuel_cell_fitted"]=p.fuel_cell_fitted;d["fuel_cell_hydrogen_kg"]=p.fuel_cell_hydrogen_kg;d["fuel_cell_power_kw"]=p.fuel_cell_power_w/1000;
    d["electric_fitted"]=p.electric_fitted;d["electric_ready"]=p.electric_ready;
    d["electric_motor_count"]=p.electric_motor_count;d["motor_rpm"]=p.motor_rpm;
    d["motor_torque_nm"]=p.motor_torque_nm;d["electric_power_kw"]=p.electric_power_w/1000;
    d["battery_soc"]=p.battery_soc;d["battery_capacity_kwh"]=p.battery_capacity_kwh;
    d["battery_power_kw"]=p.battery_power_w/1000;
    // Brake regeneration (rg/regen_info.h): shown only for cars with electric motors.
    const rg::RegenHud rh = rg::regen_hud(p);
    d["regen_fitted"]=rh.fitted;d["regen_active"]=rh.active;d["regen_power_kw"]=rh.power_kw;
    d["regen_brake_share"]=rh.regen_share;d["pad_brake_share"]=rh.pad_share;
    d["regen_brake_torque_nm"]=rh.regen_torque_nm;d["pad_brake_torque_nm"]=rh.pad_torque_nm;
    d["regen_label"]=String(rg::regen_label(rh).c_str());
    // The main rpm stays the combustion engine on a hybrid (outer dial); a pure EV shows its motor. The traction motor has its
    // own value for the hybrid's inner scale (motor_rpm is the max over every machine, incl. the crank generator).
    const rg::TachScales tach = rg::tach_scales(session_->vehicle_desc(), dashboard_config_);
    if(!p.hybrid_fitted&&(p.transmission_kind==4||p.electric_fitted))d["rpm"]=p.motor_rpm;
    d["traction_motor_rpm"]=tach.kind==rg::TachKind::Ice?0.0:rg::traction_motor_rpm(p,tach);
    const rg::BatteryHud battery = rg::battery_hud(p, dashboard_config_);
    d["battery_fitted"]=battery.fitted;d["battery_percent"]=battery.percent;d["battery_level"]=battery.level;
    d["battery_label"]=String(battery.label.c_str());

    // Assist unit (physics_sim assists I1/I5, rg/assist_info.h): modes the car offers (bit n = code n: 0 Off, 1 On,
    // 2 Relaxed, 3 Sport, 4 Drift), the requested and the effective mode, and the rear-wing automation.
    const rg::AssistHud a = rg::assist_hud(p);
    d["assist_fitted_bits"] = static_cast<int>(p.assist_fitted_bits);
    d["traction_control_fitted"] = a.tc_fitted;
    d["traction_modes_available_bits"] = static_cast<int>(a.tc_available_bits);
    d["traction_mode_requested"] = a.tc_requested;
    d["traction_mode_effective"] = a.tc_effective;
    d["traction_mode_name"] = String(rg::traction_mode_name(a.tc_effective));
    // Electronic parking brake (Q3 / I8) and ABS / ESC (I5 part 2 / I6): fitted bits, switched state, interventions.
    d["epb_fitted"] = a.epb_fitted;
    d["epb_state"] = a.epb_state;
    d["epb_refused"] = a.epb_refused;
    d["abs_fitted"] = a.abs_fitted;
    d["abs_on"] = a.abs_on;
    d["abs_active"] = a.abs_intervening;
    d["esc_fitted"] = a.esc_fitted;
    d["esc_modes_available_bits"] = static_cast<int>(a.esc_available_bits);
    d["esc_mode_requested"] = a.esc_requested;
    d["esc_mode_effective"] = a.esc_effective;
    d["esc_mode_name"] = String(rg::esc_mode_name(a.esc_effective));
    d["esc_active"] = a.esc_intervening;
    d["aero_control_fitted"] = a.aero_fitted;
    d["aero_control_active"] = a.aero_active;
    d["aero_control_target_deg"] = a.aero_target_deg;
    // Drive modes (assists I7): 0 eco, 1 normal, 2 sport, 3 racing, 4 electric; bit n of the available bits = code n. All 0/false on a car
    // without a drive_modes part. The effective mode is the one that runs (the theme colour follows it).
    d["drive_mode_fitted"] = a.dm_fitted;
    d["drive_modes_available_bits"] = static_cast<int>(a.dm_available_bits);
    d["drive_mode_requested"] = a.dm_requested;
    d["drive_mode_effective"] = a.dm_effective;
    d["drive_mode_name"] = a.dm_fitted ? String(rg::drive_mode_name(a.dm_effective)) : String();
    // Launch control (assists I4 unit variant or the P8 two-step): launch_phase 0 Idle, 1 Armed, 2 Launch, 3 Handover;
    // launch_lamp = rg::LaunchLamp (0 hidden, 1 off, 2 on, 3 armed, 4 launching) with its text.
    d["launch_control_fitted"] = a.lc != rg::LaunchLamp::Hidden;
    d["launch_phase"] = a.lc_phase;
    d["launch_lamp"] = static_cast<int>(a.lc);
    d["launch_lamp_text"] = String(rg::launch_lamp_text(a.lc));
    // Nitrous kit fitted (rg::nitrous_info): DriverActions' toggle_nitrous state reads it, so the cockpit's N2O arm switch is
    // available (and shown) only on a car with a kit.
    d["nitrous_fitted"] = rg::nitrous_info(session_->vehicle_desc()).present;
    return d;
}

// Nitrous kit state for the HUD (rg::nitrous_hud, physics_sim N2O N1/N2): {present, armed, spraying, state, cut_reason,
// bottle_kg, capacity_kg, bottle_bar, flow_g_s, kit_fuel_g_s, retard_deg, charge_temperature_k, lambda_combined}.
// "present" is false (and nothing else is set) for a car without a kit.
godot::Dictionary RgSimulation::get_vehicle_nitrous(const String& vehicle_name) const {
    godot::Dictionary d;
    if (!has_vehicle(vehicle_name)) return d;
    const rg::NitrousInfo info = rg::nitrous_info(session_->vehicle_desc());
    d["present"] = info.present;
    if (!info.present) return d;
    const rg::NitrousHud h = rg::nitrous_hud(info, frame_snapshot().powertrain, session_->get_control("nitrous_arm"));
    d["armed"] = h.armed;
    d["spraying"] = h.spraying;
    d["solenoid_open"] = h.solenoid_open;
    d["purging"] = h.purging;
    d["flow_fraction"] = h.flow_fraction;
    d["state"] = String(std::string(rg::nitrous_state_label(h.present, h.armed, h.spraying, h.safety_cut, h.purging)).c_str());
    d["cut_reason"] = String(std::string(rg::nitrous_cut_name(h.safety_cut)).c_str());
    d["bottle_kg"] = h.bottle_kg;
    d["capacity_kg"] = h.bottle_capacity_kg;
    d["bottle_bar"] = h.bottle_bar;
    d["flow_g_s"] = h.flow_g_s;
    d["kit_fuel_g_s"] = h.kit_fuel_g_s;
    d["retard_deg"] = h.retard_deg;
    d["charge_temperature_k"] = h.charge_temperature_k;
    d["lambda_combined"] = h.lambda_combined;
    return d;
}

// Engine temperature for the dashboards (rg::engine_thermal_hud): {present, coolant_c, oil_c, gauge, level, level_code,
// fan_on, thermostat_opening, cold_c, hot_c, overheat_c}. "present" is false (and nothing else is set) for a car
// without a thermal model: the dashboard hides the gauge.
godot::Dictionary RgSimulation::get_vehicle_thermal(const String& vehicle_name) const {
    godot::Dictionary d;
    d["present"] = false;
    if (!has_vehicle(vehicle_name)) return d;
    const rg::EngineThermalInfo info = rg::engine_thermal_info(session_->vehicle_desc());
    const rg::EngineThermalHud h = rg::engine_thermal_hud(info, frame_snapshot().powertrain);
    if (!h.present) return d;
    d["present"] = true;
    d["coolant_c"] = h.coolant_c;
    d["oil_c"] = h.oil_c;
    d["gauge"] = h.gauge;
    d["level"] = String(std::string(rg::thermal_level_name(h.level)).c_str());
    d["level_code"] = static_cast<int>(h.level);
    d["fan_on"] = h.fan_on;
    d["thermostat_opening"] = h.thermostat_opening;
    d["cold_c"] = info.cold_c;
    d["hot_c"] = info.hot_c;
    d["overheat_c"] = info.overheat_c;
    return d;
}

godot::Dictionary RgSimulation::get_vehicle_speed_limit(const String& vehicle_name) const {
    godot::Dictionary d;
    if (!has_vehicle(vehicle_name)) return d;
    const auto& match = frame_snapshot().road_speed_limit;
    const auto& limit = match.limit;
    d["kind"] = String(limit.kind == g2m::SpeedLimitKind::Numeric ? "numeric" :
                       limit.kind == g2m::SpeedLimitKind::Unrestricted ? "unrestricted" : "unknown");
    d["kph"] = limit.kph;
    d["conditional"] = limit.conditional;
    d["osm_way_id"] = match.way_id;
    const int rank = frame_snapshot().road_highway_rank;
    d["highway_rank"] = rank;
    // The class name the geo2map tier stands for (a *_link shares its parent's tier; the tiers below tertiary are single classes).
    static const char* const kNames[] = {"track", "service", "living_street", "residential", "unclassified", "tertiary", "secondary", "primary", "trunk", "motorway"};
    d["highway"] = String(rank >= 0 && rank <= 9 ? kNames[rank] : "");
    d["road_found"] = match.way_id != 0;
    return d;
}

float RgSimulation::get_vehicle_ground_speed_mps(const String& vehicle_name) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    return static_cast<float>(frame_snapshot().chassis_motion.linear.length());
}

namespace {

void put(godot::Dictionary& d, const char* key, const rg::TelemetryValue& v) {
    if (v.present) d[key] = v.value;
}

} // namespace

godot::Dictionary RgSimulation::get_telemetry(const String& vehicle_name) const {
    godot::Dictionary d;
    d["valid"] = false;
    if (!has_vehicle(vehicle_name)) return d;
    const std::string name = session_->vehicle_desc().name;
    if (telemetry_static_owner_ != session_.get() || telemetry_static_vehicle_ != name) {
        telemetry_static_ = rg::telemetry_static(session_->vehicle_desc(), &session_->surface_table());
        telemetry_static_owner_ = session_.get();
        telemetry_static_vehicle_ = name;
    }
    rg::TelemetryRawInputs raw;
    raw.steer = session_->get_control("steer");
    raw.throttle = session_->get_control("throttle");
    raw.brake = session_->get_control("brake");
    raw.clutch = session_->get_control("clutch");
    raw.handbrake = session_->get_control("handbrake");
    const rg::TelemetryModel m = rg::build_telemetry(frame_snapshot(), telemetry_static_, raw);
    d["valid"] = m.valid;
    put(d, "speedo_mps", m.speedo_mps);
    put(d, "gps_mps", m.gps_mps);
    put(d, "airspeed_mps", m.airspeed_mps);
    put(d, "accel_long_g", m.accel_long_g);
    put(d, "accel_lat_g", m.accel_lat_g);
    godot::Dictionary r;
    r["steer"] = m.raw.steer; r["throttle"] = m.raw.throttle; r["brake"] = m.raw.brake;
    r["clutch"] = m.raw.clutch; r["handbrake"] = m.raw.handbrake;
    d["raw"] = r;
    put(d, "throttle_command", m.throttle_command);
    put(d, "engine_load", m.engine_load);
    put(d, "clutch_engaged", m.clutch_engaged);
    put(d, "rpm", m.rpm);
    put(d, "gear", m.gear);
    put(d, "crank_power_w", m.crank_power_w);
    put(d, "crank_power_instant_w", m.crank_power_instant_w);
    put(d, "crank_torque_nm", m.crank_torque_nm);
    put(d, "boost_bar", m.boost_bar);
    put(d, "fuel_flow_g_s", m.fuel_flow_g_s);
    put(d, "fuel_kg", m.fuel_kg);
    put(d, "motor_rpm", m.motor_rpm);
    put(d, "motor_torque_nm", m.motor_torque_nm);
    put(d, "electric_power_w", m.electric_power_w);
    put(d, "battery_soc", m.battery_soc);
    put(d, "coolant_c", m.coolant_c);
    put(d, "oil_c", m.oil_c);
    if (m.has_drive_mode) d["drive_mode"] = String(m.drive_mode.c_str());
    godot::Array assists;
    for (const rg::TelemetryAssist& a : m.assists) {
        godot::Dictionary e;
        e["id"] = String(a.id.c_str());
        e["label"] = String(a.label.c_str());
        e["state"] = static_cast<int>(a.state);
        assists.push_back(e);
    }
    d["assists"] = assists;
    godot::Array wheels;
    for (const rg::TelemetryWheel& w : m.wheels) {
        godot::Dictionary e;
        e["name"] = String(w.name.c_str());
        put(e, "rim_speed_mps", w.rim_speed_mps);
        put(e, "ground_speed_mps", w.ground_speed_mps);
        put(e, "slip_ratio", w.slip_ratio);
        put(e, "slip_angle_deg", w.slip_angle_deg);
        put(e, "load_n", w.load_n);
        put(e, "grip_factor", w.grip_factor);
        put(e, "brake_torque_nm", w.brake_torque_nm);
        put(e, "steer_angle_deg", w.steer_angle_deg);
        e["full_bump"] = w.full_bump;
        put(e, "tread_mm", w.tread_mm);
        put(e, "tread_mean_mm", w.tread_mean_mm);
        put(e, "tread_inner_mm", w.zone_tread_mm[0]);
        put(e, "tread_middle_mm", w.zone_tread_mm[1]);
        put(e, "tread_outer_mm", w.zone_tread_mm[2]);
        put(e, "surface_inner_c", w.surface_zone_c[0]);
        put(e, "surface_middle_c", w.surface_zone_c[1]);
        put(e, "surface_outer_c", w.surface_zone_c[2]);
        put(e, "wear_rate_real_mm_h", w.wear_rate_real_mm_h);
        put(e, "wear_rate_applied_mm_h", w.wear_rate_applied_mm_h);
        put(e, "wear_rate_visual_mm_h", w.wear_rate_visual_mm_h);
        put(e, "wear_multiplier", w.wear_multiplier);
        put(e, "live_multiplier", w.live_multiplier);
        put(e, "visual_scale", w.visual_scale);
        put(e, "slip_speed_mps", w.slip_speed_mps);
        put(e, "slip_power_w", w.slip_power_w);
        put(e, "burst", w.burst);
        put(e, "surface_c", w.surface_c);
        put(e, "bulk_c", w.bulk_c);
        put(e, "pressure_kpa", w.pressure_kpa);
        put(e, "cold_pressure_kpa", w.cold_pressure_kpa);
        if (!w.surface.empty()) e["surface"] = String(w.surface.c_str());
        put(e, "travel_m", w.travel_m);
        put(e, "travel_share", w.travel_share);
        wheels.push_back(e);
    }
    d["wheels"] = wheels;
    if (m.engine.present) {
        const rg::TelemetryEngine& g = m.engine;
        godot::Dictionary e;
        e["sim_time_s"] = g.sim_time_s;
        godot::Array ledger;
        for (const rg::TelemetryLoss& l : g.ledger) {
            godot::Dictionary row;
            row["id"] = String(l.id.c_str());
            row["group"] = String(l.group.c_str());
            row["label"] = String(l.label.c_str());
            row["energy_j"] = l.energy_j;
            ledger.push_back(row);
        }
        e["ledger"] = ledger;
        put(e, "drag_power_w", g.drag_power_w);
        put(e, "metal_c", g.metal_c);
        put(e, "thermostat_opening", g.thermostat_opening);
        put(e, "fan_on", g.fan_on);
        put(e, "fan_power_w", g.fan_power_w);
        put(e, "radiator_heat_w", g.radiator_heat_w);
        put(e, "wall_heat_w", g.wall_heat_w);
        put(e, "friction_heat_w", g.friction_heat_w);
        put(e, "coolant_flow_l_min", g.coolant_flow_l_min);
        put(e, "charge_c", g.charge_c);
        put(e, "exhaust_port_c", g.exhaust_port_c);
        put(e, "turbine_inlet_c", g.turbine_inlet_c);
        put(e, "exhaust_wall_c", g.exhaust_wall_c);
        put(e, "wear_friction_scale", g.wear_friction_scale);
        put(e, "radiator_ua_scale", g.radiator_ua_scale);
        put(e, "fan_flow_scale", g.fan_flow_scale);
        d["engine"] = e;
    }
    return d;
}

godot::String RgSimulation::format_number(double value, std::int64_t decimals, bool plus) const {
    return String(rg::telemetry_format_number(value, static_cast<int>(decimals), plus).c_str());
}

godot::PackedStringArray RgSimulation::get_telemetry_tab_names() const {
    godot::PackedStringArray out;
    for (int i = 0; i < rg::kTelemetryTabCount; ++i) out.push_back(String(rg::telemetry_tab_name(i)));
    return out;
}

std::int64_t RgSimulation::step_telemetry_tab(std::int64_t tab, std::int64_t delta) const {
    return rg::telemetry_step_tab(static_cast<int>(tab), static_cast<int>(delta));
}

godot::String RgSimulation::set_player_mode(const String& mode_name) {
    const std::optional<rg::PlayerMode> mode = rg::player_mode_from_string(to_std_string(mode_name));
    if (!mode.has_value()) return String("unknown_mode");
    const double speed = session_ ? frame_snapshot().chassis_motion.linear.length() : 0.0;
    const rg::PlayerModeMachine::Result r = modes_.request_mode(*mode, speed);
    apply_mode_to_session();
    switch (r) {
        case rg::PlayerModeMachine::Result::Refused: return String("refused");
        case rg::PlayerModeMachine::Result::Changed: return String("changed");
        case rg::PlayerModeMachine::Result::NoChange: return String("no_change");
        case rg::PlayerModeMachine::Result::NotImplemented: return String("not_implemented");
    }
    return String("unknown_mode");
}

godot::String RgSimulation::cycle_player_mode() {
    const double speed = session_ ? frame_snapshot().chassis_motion.linear.length() : 0.0;
    const rg::PlayerMode m = modes_.cycle_mode(speed);
    apply_mode_to_session();
    return String(rg::to_string(m));
}

godot::String RgSimulation::get_player_mode() const { return String(rg::to_string(modes_.mode())); }

godot::Dictionary RgSimulation::get_mode_state() {
    reap_init_thread(/*wait=*/false); // a just-finished load updates the world phase
    poll_drone_follow();
    poll_walker();
    const rg::ModeRules r = modes_.effective_rules();
    godot::Dictionary d;
    d["mode"] = String(rg::to_string(modes_.mode()));
    d["implemented"] = r.implemented;
    d["vehicle_control"] = String(rg::to_string(r.vehicle_control));
    d["driving_inputs_live"] = r.driving_inputs_live;
    d["camera_inputs_live"] = r.camera_inputs_live;
    d["camera_rig"] = String(rg::to_string(r.camera_rig));
    d["walking_inputs_live"] = r.walking_inputs_live;
    d["flying_inputs_live"] = r.flying_inputs_live;
    d["get_out_refusals"] = static_cast<std::int64_t>(modes_.get_out_refusals());
    d["walker_enter_refused"] =
        session_ ? static_cast<std::int64_t>(session_->walker_counters().enter_refused) : std::int64_t{0};
    d["world_kind"] = String(rg::to_string(modes_.world_kind()));
    d["world_phase"] = String(rg::to_string(modes_.world_phase()));
    d["other_world"] = String(rg::to_string(modes_.other_world()));
    d["revision"] = static_cast<std::int64_t>(modes_.revision());
    // Drone follow target: id -1 / own = the player's own car.
    const std::optional<std::uint64_t> target = modes_.drone_target();
    d["drone_target_id"] = target ? static_cast<std::int64_t>(*target) : std::int64_t{-1};
    d["drone_target_own"] = !target.has_value();
    bool target_is_lorry = false;
    if (target && session_ && *target != rg::Session::kNpcTruckVehicleId) {
        for (const auto& actor : frame_snapshot().traffic.actors) {
            if (actor.id == *target) {
                target_is_lorry = actor.truck;
                break;
            }
        }
    }
    const String label(rg::drone_target_label(session_ ? target : std::nullopt, rg::Session::kNpcTruckVehicleId, target_is_lorry).c_str());
    d["drone_target_label"] = label;
    return d;
}

bool RgSimulation::set_drone_target(std::int64_t id) {
    const bool ok = modes_.set_drone_target(id < 0 ? std::nullopt : std::optional<std::uint64_t>{static_cast<std::uint64_t>(id)});
    if (ok) apply_mode_to_session();
    return ok;
}

std::int64_t RgSimulation::cycle_drone_target() {
    if (!session_ || modes_.mode() != rg::PlayerMode::DroneFollow) return -1;
    poll_drone_follow();
    const rg::FrameSnapshot& frame = frame_snapshot();
    std::vector<rg::DroneCandidate> candidates;
    candidates.reserve(frame.traffic.actors.size() + 1);
    for (const auto& actor : frame.traffic.actors) {
        candidates.push_back({actor.id, actor.pose.position.x, actor.pose.position.y});
    }
    if (frame.truck.active) {
        candidates.push_back({rg::Session::kNpcTruckVehicleId, frame.truck.pose.position.x, frame.truck.pose.position.y});
    }
    // Ordered by distance to the player's car (not the camera: the camera sits
    // next to the current target, which would make the order ping-pong).
    const std::optional<std::uint64_t> next =
        rg::next_drone_target(modes_.drone_target(), candidates, frame.chassis_pose.position.x,
                              frame.chassis_pose.position.y, kDroneCandidateRangeM);
    modes_.set_drone_target(next);
    apply_mode_to_session();
    return next ? static_cast<std::int64_t>(*next) : std::int64_t{-1};
}

void RgSimulation::set_walker_input(double move_right, double move_forward, const godot::Vector3& look_forward, bool run) {
    if (!session_) return;
    // Godot (x = -iso.y, z = -iso.x)  ->  iso heading of the look direction.
    rg::WalkerInput in;
    in.move_right = move_right;
    in.move_forward = move_forward;
    in.look_yaw_rad = std::atan2(-static_cast<double>(look_forward.x), -static_cast<double>(look_forward.z));
    in.run = run;
    session_->set_walker_input(in);
}

void RgSimulation::request_walker_jump() {
    if (session_) session_->request_walker_jump();
}

void RgSimulation::request_walker_enter() {
    if (session_ && modes_.mode() == rg::PlayerMode::OnFoot) session_->request_walker_enter();
}

godot::Dictionary RgSimulation::get_walker_state() const {
    godot::Dictionary d;
    if (!session_) return d;
    const rg::WalkerSnapshot& w = frame_snapshot().walker;
    if (!w.active) return d;
    const ps::Vec3 origin = origin_rebase_ ? origin_rebase_->origin() : ps::Vec3{};
    d["active"] = true;
    d["position"] = iso_to_godot(w.feet, origin);
    d["velocity"] = godot::Vector3(static_cast<float>(-w.velocity.y), static_cast<float>(w.velocity.z),
                                   static_cast<float>(-w.velocity.x));
    // Facing as a Godot-frame horizontal unit vector: iso (cos yaw, sin yaw) -> (-sin yaw, 0, -cos yaw).
    const double cy = std::cos(w.yaw_rad), sy = std::sin(w.yaw_rad);
    d["facing"] = godot::Vector3(static_cast<float>(-sy), 0.0f, static_cast<float>(-cy));
    d["grounded"] = w.grounded;
    d["hold"] = w.hold;
    d["blocked"] = w.blocked;
    d["can_enter"] = w.can_enter;
    d["enter_distance_m"] = w.enter_distance_m;
    d["car_position"] = iso_to_godot(render_chassis_pose().position, origin);
    return d;
}

String RgSimulation::set_fpv_drone_config(const String& path) {
    std::string err;
    const godot::CharString utf8 = path.utf8();
    const auto c = rg::load_fpv_drone_config(utf8.get_data(), &err);
    if (!c) return String(err.c_str());
    fpv_config_ = *c;
    return String();
}

String RgSimulation::set_walker_config(const String& path) {
    std::string err;
    const godot::CharString utf8 = path.utf8();
    const auto c = rg::load_walker_config(utf8.get_data(), &err);
    if (!c) return String(err.c_str());
    walker_config_ = *c;
    return String();
}

void RgSimulation::set_fpv_input(double move_right, double move_up, double move_forward, double yaw, double pitch) {
    if (!session_) return;
    rg::FpvDroneInput in;
    in.move_right = move_right;
    in.move_up = move_up;
    in.move_forward = move_forward;
    in.yaw = yaw;
    in.pitch = pitch;
    session_->set_fpv_input(in);
}

godot::Dictionary RgSimulation::get_fpv_state() const {
    godot::Dictionary d;
    if (!session_) return d;
    const rg::FpvDroneState& f = frame_snapshot().fpv;
    if (!f.active) return d;
    const ps::Vec3 origin = origin_rebase_ ? origin_rebase_->origin() : ps::Vec3{};
    d["active"] = true;
    d["position"] = iso_to_godot(f.position, origin);
    d["velocity"] = godot::Vector3(static_cast<float>(-f.velocity.y), static_cast<float>(f.velocity.z),
                                   static_cast<float>(-f.velocity.x));
    const double cy = std::cos(f.yaw_rad), sy = std::sin(f.yaw_rad);
    d["facing"] = godot::Vector3(static_cast<float>(-sy), 0.0f, static_cast<float>(-cy));
    d["yaw_rad"] = f.yaw_rad;
    d["pitch_rad"] = f.pitch_rad;
    d["speed"] = f.speed_mps;
    d["accel"] = f.accel_mps2;
    d["activity"] = f.activity;
    d["on_ground"] = f.on_ground;
    d["hold"] = f.hold;
    d["height_agl_m"] = f.height_agl_m;
    return d;
}

godot::Variant RgSimulation::get_drone_target_transform() const {
    if (!session_) return godot::Variant();
    const ps::Vec3 origin = origin_rebase_ ? origin_rebase_->origin() : ps::Vec3{};
    const rg::FrameSnapshot& frame = frame_snapshot();
    const std::optional<std::uint64_t> target = modes_.drone_target();
    if (!target) return iso_to_godot_transform(frame.chassis_pose, origin);
    if (*target == rg::Session::kNpcTruckVehicleId) {
        if (!frame.truck.active) return godot::Variant();
        return iso_to_godot_transform(frame.truck.pose, origin);
    }
    for (const auto& actor : frame.traffic.actors) {
        if (actor.id == *target) return iso_to_godot_transform(actor.pose, origin);
    }
    return godot::Variant();
}

float RgSimulation::get_wheel_omega(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].telemetry.omega);
}

float RgSimulation::get_wheel_fx(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].telemetry.fx);
}

float RgSimulation::get_wheel_fy(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto& wheels = frame_snapshot().wheels;
    if (wheel_index < 0 || static_cast<std::size_t>(wheel_index) >= wheels.size()) return 0.0f;
    return static_cast<float>(wheels[static_cast<std::size_t>(wheel_index)].telemetry.fy);
}

float RgSimulation::get_wheel_radius(const String& vehicle_name, std::int64_t wheel_index) const {
    if (!has_vehicle(vehicle_name)) return 0.0f;
    const auto* w = wheel_desc(*session_, wheel_index);
    return w ? static_cast<float>(w->wheel_radius) : 0.0f;
}

void RgSimulation::configure_traffic(double density,double radius,double minimum,double grip,int maximum) {
 if(session_)session_->configure_traffic({density,radius,minimum,grip,maximum});
}
void RgSimulation::set_visible_traffic(const godot::Array& ids) {
 if(!session_)return;std::vector<std::uint64_t> visible;for(std::int64_t i=0;i<ids.size();++i)visible.push_back(static_cast<std::int64_t>(ids[i]));session_->set_visible_traffic(std::move(visible));
}
// Keep population-sized work native; upload each mesh part in a single call.
godot::Dictionary RgSimulation::update_traffic_render(const godot::Array& cars, const godot::Array& trucks, const godot::Array& planes, bool report_visibility) {
 const auto begin=std::chrono::steady_clock::now();
 struct Instance { godot::Transform3D pose; godot::Color color; };
 std::vector<Instance> groups[2]; std::vector<std::uint64_t> visible;
 std::vector<godot::Plane> frustum;
 for(std::int64_t i=0;i<planes.size();++i)frustum.push_back(planes[i]);
 const rg::FrameSnapshot empty;
 const auto& traffic=session_?frame_snapshot().traffic:empty.traffic;
 const auto origin=origin_rebase_?origin_rebase_->origin():ps::Vec3{};
 for(const auto& actor:traffic.actors){
  auto pose=iso_to_godot_transform(actor.pose,origin);
  // Sphere encloses the complete authored body, cabin, wheels and lamps.
  const double radius=actor.truck?7.5:3.5; bool in_view=true;
  for(const auto& plane:frustum)if(plane.distance_to(pose.origin)>radius){in_view=false;break;}
  if(!in_view)continue;
  auto color=actor.truck?godot::Color(1,1,1):godot::Color::from_hsv(std::fmod(static_cast<double>(actor.id)*.173,1.),.55,.75);
  groups[actor.truck?1:0].push_back({pose,color});
  if(report_visibility)visible.push_back(actor.id);
 }
 for(int kind=0;kind<2;++kind){
  const auto& instances=groups[kind];const auto& parts=kind?trucks:cars;
  for(std::int64_t part_index=0;part_index<parts.size();++part_index){
   godot::Dictionary part=parts[part_index];godot::Ref<godot::MultiMesh> multi=part["multi"];
   if(multi.is_null())continue;
   if(static_cast<int>(instances.size())>multi->get_instance_count()){
    int capacity=1;while(capacity<static_cast<int>(instances.size()))capacity*=2;
    multi->set_instance_count(capacity);
   }
   multi->set_visible_instance_count(static_cast<int>(instances.size()));
   if(instances.empty())continue;
   godot::Transform3D local=part["local"];
   godot::PackedFloat32Array buffer=part["buffer"];
   buffer.resize(multi->get_instance_count()*16);auto* out=buffer.ptrw();
   for(std::size_t i=0;i<instances.size();++i){
    const auto pose=instances[i].pose*local;const auto& c=instances[i].color;auto* b=out+i*16;
    for(int row=0;row<3;++row){for(int col=0;col<3;++col)b[row*4+col]=static_cast<float>(pose.basis.get_column(col)[row]);b[row*4+3]=static_cast<float>(pose.origin[row]);}
    b[12]=c.r;b[13]=c.g;b[14]=c.b;b[15]=c.a;
   }
   multi->set_buffer(buffer);part["buffer"]=buffer;
  }
 }
 if(report_visibility&&session_)session_->set_visible_traffic(std::move(visible));
 godot::Dictionary result;result["active"]=static_cast<int>(traffic.actors.size());result["rendered"]=static_cast<int>(groups[0].size()+groups[1].size());
 result["target"]=traffic.target;result["maximum"]=traffic.config.max_vehicles;result["queued"]=traffic.queued;
 result["render_ms"]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();return result;
}
godot::Dictionary RgSimulation::get_traffic_state() const {
 godot::Dictionary d;if(!session_)return d;const auto& traffic=frame_snapshot().traffic;godot::Array actors;
 for(const auto& a:traffic.actors){godot::Dictionary item;item["id"]=static_cast<std::int64_t>(a.id);item["truck"]=a.truck;item["speed_kph"]=a.speed_m_s*3.6;
 item["transform"]=iso_to_godot_transform(a.pose,origin_rebase_?origin_rebase_->origin():ps::Vec3{});
 item["destination_id"]=a.destination.id;item["parking"]=a.destination.parking;actors.push_back(item);}
 d["actors"]=actors;d["target"]=traffic.target;d["queued"]=traffic.queued;d["maximum"]=traffic.config.max_vehicles;d["loading"]=traffic.loading;d["message"]=String(traffic.message.c_str());return d;
}
void RgSimulation::request_npc_truck(bool enabled,double speed_kph) { if(session_)session_->request_npc_truck(enabled,speed_kph); }
godot::Dictionary RgSimulation::get_npc_truck_state() const {
 godot::Dictionary d;if(!session_)return d;const auto& t=frame_snapshot().truck;
 d["active"]=t.active;d["loading"]=t.loading;d["speed_kph"]=t.speed_m_s*3.6;d["message"]=godot::String(t.message.c_str());return d;
}
void RgSimulation::_bind_methods() {
    godot::ClassDB::bind_method(D_METHOD("get_wheel_radius", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_radius);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_fy", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_fy);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_fx", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_fx);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_omega", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_omega);
    godot::ClassDB::bind_method(D_METHOD("start_engine_audio"), &RgSimulation::start_engine_audio);
    godot::ClassDB::bind_method(D_METHOD("stop_engine_audio"), &RgSimulation::stop_engine_audio);
    godot::ClassDB::bind_method(D_METHOD("connect_engine_audio_spatial", "spatial", "latency_ms"), &RgSimulation::connect_engine_audio_spatial);
    godot::ClassDB::bind_method(D_METHOD("update_engine_audio"), &RgSimulation::update_engine_audio);
    godot::ClassDB::bind_method(D_METHOD("read_engine_audio", "frames"), &RgSimulation::read_engine_audio);
    godot::ClassDB::bind_method(D_METHOD("get_engine_audio_positions"), &RgSimulation::get_engine_audio_positions);
    godot::ClassDB::bind_method(D_METHOD("initialize", "vehicle_json_absolute_path", "surface_table_absolute_path"), &RgSimulation::initialize);
    godot::ClassDB::bind_method(D_METHOD("initialize_terrain", "world_config_absolute_path", "vehicle_json_absolute_path", "surface_table_absolute_path"), &RgSimulation::initialize_terrain);
    godot::ClassDB::bind_method(D_METHOD("get_init_status"), &RgSimulation::get_init_status);
    godot::ClassDB::bind_method(D_METHOD("set_fetch_delay_ms", "ms"), &RgSimulation::set_fetch_delay_ms);
    godot::ClassDB::bind_method(D_METHOD("set_player_mode", "mode_name"), &RgSimulation::set_player_mode);
    godot::ClassDB::bind_method(D_METHOD("cycle_player_mode"), &RgSimulation::cycle_player_mode);
    godot::ClassDB::bind_method(D_METHOD("get_player_mode"), &RgSimulation::get_player_mode);
    godot::ClassDB::bind_method(D_METHOD("get_mode_state"), &RgSimulation::get_mode_state);
    godot::ClassDB::bind_method(D_METHOD("set_drone_target", "id"), &RgSimulation::set_drone_target);
    godot::ClassDB::bind_method(D_METHOD("cycle_drone_target"), &RgSimulation::cycle_drone_target);
    godot::ClassDB::bind_method(D_METHOD("get_drone_target_transform"), &RgSimulation::get_drone_target_transform);
    godot::ClassDB::bind_method(D_METHOD("set_walker_input", "move_right", "move_forward", "look_forward", "run"),
                                &RgSimulation::set_walker_input);
    godot::ClassDB::bind_method(D_METHOD("request_walker_jump"), &RgSimulation::request_walker_jump);
    godot::ClassDB::bind_method(D_METHOD("request_walker_enter"), &RgSimulation::request_walker_enter);
    godot::ClassDB::bind_method(D_METHOD("get_walker_state"), &RgSimulation::get_walker_state);
    godot::ClassDB::bind_method(D_METHOD("set_fpv_drone_config", "path"), &RgSimulation::set_fpv_drone_config);
    godot::ClassDB::bind_method(D_METHOD("set_walker_config", "path"), &RgSimulation::set_walker_config);
    godot::ClassDB::bind_method(D_METHOD("set_fpv_input", "move_right", "move_up", "move_forward", "yaw", "pitch"),
                                &RgSimulation::set_fpv_input);
    godot::ClassDB::bind_method(D_METHOD("get_fpv_state"), &RgSimulation::get_fpv_state);
    godot::ClassDB::bind_method(D_METHOD("unload"), &RgSimulation::unload);
    godot::ClassDB::bind_method(D_METHOD("set_paused", "paused"), &RgSimulation::set_paused);
    godot::ClassDB::bind_method(D_METHOD("is_paused"), &RgSimulation::is_paused);
    godot::ClassDB::bind_method(D_METHOD("set_spawn_override", "session_x", "session_y", "yaw_deg"), &RgSimulation::set_spawn_override);
    godot::ClassDB::bind_method(D_METHOD("clear_spawn_override"), &RgSimulation::clear_spawn_override);
    godot::ClassDB::bind_method(D_METHOD("set_store_dir_override", "dir"), &RgSimulation::set_store_dir_override);
    godot::ClassDB::bind_method(D_METHOD("set_vehicle_overrides", "overrides"), &RgSimulation::set_vehicle_overrides);
    godot::ClassDB::bind_method(D_METHOD("set_road_ahead_wanted", "wanted"), &RgSimulation::set_road_ahead_wanted);
    godot::ClassDB::bind_method(D_METHOD("get_chassis_session_pose"), &RgSimulation::get_chassis_session_pose);
    godot::ClassDB::bind_method(D_METHOD("session_to_godot", "session_position"), &RgSimulation::session_to_godot);
    godot::ClassDB::bind_method(D_METHOD("get_bumper_camera", "rig_json_path", "model_offset"),
                                &RgSimulation::get_bumper_camera, DEFVAL(String()), DEFVAL(godot::Vector3()));
    godot::ClassDB::bind_method(D_METHOD("get_camera_motion_sample"), &RgSimulation::get_camera_motion_sample);
    godot::ClassDB::bind_method(D_METHOD("update_cinematic", "delta"), &RgSimulation::update_cinematic);
    godot::ClassDB::bind_method(D_METHOD("reset_cinematic"), &RgSimulation::reset_cinematic);
    godot::ClassDB::bind_method(D_METHOD("start"), &RgSimulation::start);
    godot::ClassDB::bind_method(D_METHOD("stop"), &RgSimulation::stop);
    godot::ClassDB::bind_method(D_METHOD("is_running"), &RgSimulation::is_running);
    godot::ClassDB::bind_method(D_METHOD("is_terrain_mode"), &RgSimulation::is_terrain_mode);
    godot::ClassDB::bind_method(D_METHOD("get_streaming_status"), &RgSimulation::get_streaming_status);
    godot::ClassDB::bind_method(D_METHOD("drain_tick_spikes"), &RgSimulation::drain_tick_spikes);
    godot::ClassDB::bind_method(D_METHOD("get_loop_stats"), &RgSimulation::get_loop_stats);
    godot::ClassDB::bind_method(D_METHOD("get_terrain_surface_name"), &RgSimulation::get_terrain_surface_name);
    godot::ClassDB::bind_method(D_METHOD("get_render_origin_session"), &RgSimulation::get_render_origin_session);
    godot::ClassDB::bind_method(D_METHOD("retry_failed_tiles"), &RgSimulation::retry_failed_tiles);
    godot::ClassDB::bind_method(D_METHOD("relocate_vehicle", "session_x", "session_y", "yaw_deg", "speed_mps"),
                                &RgSimulation::relocate_vehicle, DEFVAL(0.0));
    godot::ClassDB::bind_method(D_METHOD("reset_vehicle_to_spawn"), &RgSimulation::reset_vehicle_to_spawn);
    godot::ClassDB::bind_method(D_METHOD("flip_vehicle_upright"), &RgSimulation::flip_vehicle_upright);
    godot::ClassDB::bind_method(D_METHOD("get_step_count"), &RgSimulation::get_step_count);
    godot::ClassDB::bind_method(D_METHOD("get_sim_time"), &RgSimulation::get_sim_time);
    godot::ClassDB::bind_method(D_METHOD("get_tick_rate_hz"), &RgSimulation::get_tick_rate_hz);
    godot::ClassDB::bind_method(D_METHOD("get_body_count"), &RgSimulation::get_body_count);
    godot::ClassDB::bind_method(D_METHOD("get_last_error"), &RgSimulation::get_last_error);
    godot::ClassDB::bind_method(D_METHOD("get_build_info"), &RgSimulation::get_build_info);

    godot::ClassDB::bind_method(D_METHOD("get_world_origin_godot_position"), &RgSimulation::get_world_origin_godot_position);
    godot::ClassDB::bind_method(D_METHOD("rebase_focus", "focus_godot_position"), &RgSimulation::rebase_focus);
    godot::ClassDB::bind_method(D_METHOD("add_adapter_time_us", "us"), &RgSimulation::add_adapter_time_us);
    godot::ClassDB::bind_method(D_METHOD("consume_adapter_frame_time_us"), &RgSimulation::consume_adapter_frame_time_us);

    godot::ClassDB::bind_method(D_METHOD("get_body_transform", "body_name"), &RgSimulation::get_body_transform);
    godot::ClassDB::bind_method(D_METHOD("set_render_delay_ticks", "ticks"), &RgSimulation::set_render_delay_ticks);
    godot::ClassDB::bind_method(D_METHOD("set_render_interpolation", "enabled"), &RgSimulation::set_render_interpolation);
    godot::ClassDB::bind_method(D_METHOD("get_render_diagnostics"), &RgSimulation::get_render_diagnostics);
    godot::ClassDB::bind_method(D_METHOD("get_camera_ground_height", "position"), &RgSimulation::get_camera_ground_height);
    godot::ClassDB::bind_method(D_METHOD("set_rolling_resistance_model", "model"), &RgSimulation::set_rolling_resistance_model);
    godot::ClassDB::bind_method(D_METHOD("set_aero_map_selection_path", "path"), &RgSimulation::set_aero_map_selection_path);
    godot::ClassDB::bind_method(D_METHOD("get_aero_state"), &RgSimulation::get_aero_state);
    godot::ClassDB::bind_method(D_METHOD("set_weather_source", "sky"), &RgSimulation::set_weather_source);
    godot::ClassDB::bind_method(D_METHOD("sync_weather"), &RgSimulation::sync_weather);
    godot::ClassDB::bind_method(D_METHOD("get_weather_state"), &RgSimulation::get_weather_state);
    godot::ClassDB::bind_method(D_METHOD("apply_weather_cheat", "values"), &RgSimulation::apply_weather_cheat);
    godot::ClassDB::bind_method(D_METHOD("set_snow_depth_cm", "depth_cm"), &RgSimulation::set_snow_depth_cm);
    godot::ClassDB::bind_method(D_METHOD("normal_weather"), &RgSimulation::normal_weather);
    godot::ClassDB::bind_method(D_METHOD("load_wet_look", "path"), &RgSimulation::load_wet_look);
    godot::ClassDB::bind_method(D_METHOD("load_snow_look", "path"), &RgSimulation::load_snow_look);
    godot::ClassDB::bind_method(D_METHOD("get_snow_look_static"), &RgSimulation::get_snow_look_static);
    godot::ClassDB::bind_method(D_METHOD("get_snow_look_at", "snow_mm", "water_mm", "air_temp_c"), &RgSimulation::get_snow_look_at);
    godot::ClassDB::bind_method(D_METHOD("get_wet_look", "dt_s"), &RgSimulation::get_wet_look);
    godot::ClassDB::bind_method(D_METHOD("get_wind_godot"), &RgSimulation::get_wind_godot);
    godot::ClassDB::bind_method(D_METHOD("load_tyre_smoke", "path"), &RgSimulation::load_tyre_smoke);
    godot::ClassDB::bind_method(D_METHOD("get_tyre_smoke_config"), &RgSimulation::get_tyre_smoke_config);
    godot::ClassDB::bind_method(D_METHOD("load_tyre_spray", "path"), &RgSimulation::load_tyre_spray);
    godot::ClassDB::bind_method(D_METHOD("get_tyre_spray_config"), &RgSimulation::get_tyre_spray_config);
    godot::ClassDB::bind_method(D_METHOD("update_tyre_spray", "dt_s"), &RgSimulation::update_tyre_spray);
    godot::ClassDB::bind_method(D_METHOD("set_tyre_spray_override", "water_film_mm", "snow_depth_mm"), &RgSimulation::set_tyre_spray_override);
    godot::ClassDB::bind_method(D_METHOD("update_tyre_smoke", "vehicle_name", "wetness", "dt_s", "ratio_cap", "size_boost"), &RgSimulation::update_tyre_smoke);
    godot::ClassDB::bind_method(D_METHOD("allocate_tyre_smoke_budget", "cars"), &RgSimulation::allocate_tyre_smoke_budget);
    godot::ClassDB::bind_method(D_METHOD("get_tyre_smoke_cabin", "model_id", "aabb_min", "aabb_max"), &RgSimulation::get_tyre_smoke_cabin);
    godot::ClassDB::bind_method(D_METHOD("get_tyre_smoke_grids"), &RgSimulation::get_tyre_smoke_grids);
    godot::ClassDB::bind_method(D_METHOD("get_tyre_smoke_cost"), &RgSimulation::get_tyre_smoke_cost);
    godot::ClassDB::bind_method(D_METHOD("set_tyre_smoke_wetness", "wetness"), &RgSimulation::set_tyre_smoke_wetness);
    godot::ClassDB::bind_method(D_METHOD("set_tyre_smoke_camera_distance", "distance_m"), &RgSimulation::set_tyre_smoke_camera_distance);
    godot::ClassDB::bind_method(D_METHOD("set_tyre_smoke_player_cabin", "centre", "half"), &RgSimulation::set_tyre_smoke_player_cabin);
    godot::ClassDB::bind_method(D_METHOD("clear_tyre_smoke"), &RgSimulation::clear_tyre_smoke);
    godot::ClassDB::bind_method(D_METHOD("sync_tyre_smoke_world"), &RgSimulation::sync_tyre_smoke_world);
    godot::ClassDB::bind_method(D_METHOD("add_tyre_smoke_test_building", "ahead_m", "half_width_m", "half_length_m", "height_m"), &RgSimulation::add_tyre_smoke_test_building);
    godot::ClassDB::bind_method(D_METHOD("clear_tyre_smoke_test_building"), &RgSimulation::clear_tyre_smoke_test_building);
    godot::ClassDB::bind_method(D_METHOD("configure_traffic","density","radius","minimum","grip","maximum"), &RgSimulation::configure_traffic);
    godot::ClassDB::bind_method(D_METHOD("set_visible_traffic","ids"), &RgSimulation::set_visible_traffic);
    godot::ClassDB::bind_method(D_METHOD("update_traffic_render", "cars", "trucks", "planes", "report_visibility"), &RgSimulation::update_traffic_render);
    godot::ClassDB::bind_method(D_METHOD("get_traffic_state"), &RgSimulation::get_traffic_state);
    godot::ClassDB::bind_method(D_METHOD("request_npc_truck","enabled","speed_kph"), &RgSimulation::request_npc_truck);
    godot::ClassDB::bind_method(D_METHOD("get_npc_truck_state"), &RgSimulation::get_npc_truck_state);
    godot::ClassDB::bind_method(D_METHOD("set_trailer_config", "config_path", "state_path"), &RgSimulation::set_trailer_config);
    godot::ClassDB::bind_method(D_METHOD("has_trailer_config"), &RgSimulation::has_trailer_config);
    godot::ClassDB::bind_method(D_METHOD("request_trailer_spawn", "kind", "load", "coupled"), &RgSimulation::request_trailer_spawn);
    godot::ClassDB::bind_method(D_METHOD("request_trailer_attach"), &RgSimulation::request_trailer_attach);
    godot::ClassDB::bind_method(D_METHOD("request_trailer_detach"), &RgSimulation::request_trailer_detach);
    godot::ClassDB::bind_method(D_METHOD("request_trailer_remove"), &RgSimulation::request_trailer_remove);
    godot::ClassDB::bind_method(D_METHOD("request_trailer_recover"), &RgSimulation::request_trailer_recover);
    godot::ClassDB::bind_method(D_METHOD("get_trailer_state"), &RgSimulation::get_trailer_state);
    godot::ClassDB::bind_method(D_METHOD("get_trailer_transform"), &RgSimulation::get_trailer_transform);
    godot::ClassDB::bind_method(D_METHOD("get_steering_kinematics"), &RgSimulation::get_steering_kinematics);
    godot::ClassDB::bind_method(D_METHOD("get_body_speed_mps", "body_name"), &RgSimulation::get_body_speed_mps);
    godot::ClassDB::bind_method(D_METHOD("get_airspeed_mps"), &RgSimulation::get_airspeed_mps);

    godot::ClassDB::bind_method(D_METHOD("set_control", "channel", "value"), &RgSimulation::set_control);
    godot::ClassDB::bind_method(D_METHOD("get_control", "channel"), &RgSimulation::get_control);

    godot::ClassDB::bind_method(D_METHOD("get_vehicle_names"), &RgSimulation::get_vehicle_names);
    godot::ClassDB::bind_method(D_METHOD("get_vehicle_wheel_count", "vehicle_name"), &RgSimulation::get_vehicle_wheel_count);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_name", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_name);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_load_n", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_load_n);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_slip_ratio", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_slip_ratio);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_slip_angle", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_slip_angle);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_surface_name", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_surface_name);

    godot::ClassDB::bind_method(D_METHOD("get_wheel_width", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_width);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_attachment_local", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_attachment_local);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_steered", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_steered);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_is_front", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_is_front);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_compression", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_compression);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_spin_angle", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_spin_angle);
    godot::ClassDB::bind_method(D_METHOD("get_wheel_steer_angle", "vehicle_name", "wheel_index"), &RgSimulation::get_wheel_steer_angle);

    godot::ClassDB::bind_method(D_METHOD("get_vehicle_gauge_info", "vehicle_name"), &RgSimulation::get_vehicle_gauge_info);
    godot::ClassDB::bind_method(D_METHOD("configure_dashboard", "config"), &RgSimulation::configure_dashboard);
    godot::ClassDB::bind_method(D_METHOD("get_vehicle_speed_limit", "vehicle_name"), &RgSimulation::get_vehicle_speed_limit);
    godot::ClassDB::bind_method(D_METHOD("get_vehicle_powertrain", "vehicle_name"), &RgSimulation::get_vehicle_powertrain);
    godot::ClassDB::bind_method(D_METHOD("get_vehicle_nitrous", "vehicle_name"), &RgSimulation::get_vehicle_nitrous);
    godot::ClassDB::bind_method(D_METHOD("get_damage_state"), &RgSimulation::get_damage_state);
    godot::ClassDB::bind_method(D_METHOD("repair_damage", "state_path"), &RgSimulation::repair_damage);
    godot::ClassDB::bind_method(D_METHOD("set_damage_enabled", "enabled"), &RgSimulation::set_damage_enabled);
    godot::ClassDB::bind_method(D_METHOD("is_damage_enabled"), &RgSimulation::is_damage_enabled);
    godot::ClassDB::bind_method(D_METHOD("set_tyre_wear", "enabled", "multiplier", "visual_scale", "zones"), &RgSimulation::set_tyre_wear);
    godot::ClassDB::bind_method(D_METHOD("get_vehicle_thermal", "vehicle_name"), &RgSimulation::get_vehicle_thermal);
    godot::ClassDB::bind_method(D_METHOD("get_telemetry", "vehicle_name"), &RgSimulation::get_telemetry);
    godot::ClassDB::bind_method(D_METHOD("format_number", "value", "decimals", "plus"), &RgSimulation::format_number);
    godot::ClassDB::bind_method(D_METHOD("get_telemetry_tab_names"), &RgSimulation::get_telemetry_tab_names);
    godot::ClassDB::bind_method(D_METHOD("step_telemetry_tab", "tab", "delta"), &RgSimulation::step_telemetry_tab);
    godot::ClassDB::bind_method(D_METHOD("get_vehicle_ground_speed_mps", "vehicle_name"), &RgSimulation::get_vehicle_ground_speed_mps);
}

} // namespace rg_godot
