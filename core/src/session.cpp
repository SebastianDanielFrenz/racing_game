#include "rg/session.h"
#include "rg/floor_catch.h"
#include "rg/startup_watch.h"
#include "rg/aero_map_selection.h"
#include "rg/engine_thermal_info.h"
#include "rg/flat_ground.h"
#include "rg/surface_kinds.h"
#include "rg/vehicle_load.h"
#include "stream_trace_gate.h"

#include "g2m/phys/height_tile_loader.h"
#include "g2m/phys/physics_grid.h"
#include "g2m/phys/physics_streamer.h"
#include "g2m/phys/resident_heights.h"
#include "g2m/layer/osm_roads.h"
#include "g2m/ps_bridge/g2m_terrain_source.h"
#include "rg/road_tiers.h"
#include "g2m/world/surface_id_table.h"
#include "g2m/world/height_sampler.h"

#include "ps/backend/shape_desc.h"
#include "ps/io/chassis_hull_io.h"
#include "ps/io/vehicle_io.h"
#include "ps/math/transcendental.h"
#include "ps/vehicle/vehicle_reset.h"
#include "ps/vehicle/tyre_model.h"

#include "rg/smoke_collision.h"
#include "rg/smoke_runtime.h"
#include "rg/telemetry_model.h"
#include "rg/tyre_smoke.h"

// ps_godot::FallDetector, reused BY PATH from physics_sim's adapter (see
// session.h's top comment) - Godot-free.
#include "fall_detector.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace rg {

// Tyre smoke S2 state (session.h forward declares this): everything that needs rg/smoke_runtime.h, kept out of the public
// header so the engine-neutral Session API does not drag the smoke types into every consumer.
struct SmokeHost {
    std::mutex pending_mutex;
    std::unique_ptr<TyreSmokeConfig> pending_cfg; // load_tyre_smoke() stores, the stepping thread applies
    std::unique_ptr<SmokeRuntime> runtime;
    std::unique_ptr<TyreSmokeConfig> cfg;
    std::unique_ptr<TelemetryStatic> telemetry;
    std::unique_ptr<PhysicsStaticSource> physics;
    std::unique_ptr<CompositeStaticSource> composite;
    ISmokeStaticSource* composite_external = nullptr;
    SmokeGround ground{};
    std::unique_ptr<SmokeHull> hull;
    SmokeCarCollider player;
    std::vector<SmokeWheelInput> wheels;
    std::vector<SmokeGridRequest> grids;
    std::vector<SmokeCarCollider> cars;
    std::vector<TyreSmokeInput> law_inputs;
    std::mutex cabin_mutex;
    bool has_custom_cabin = false;
    double cabin_centre[3] = {0, 0, 0};
    double cabin_half[3] = {0, 0, 0};
    mutable std::mutex stats_mutex;
    SmokeRuntimeStats stats;
};

// Mirrors external/physics_sim/adapters/godot/demo/scripts/main.gd's own
// control-channel set (see that file for the assist.* semantics) so a
// GDScript input_map.gd ported from main.gd's pattern needs no channel-name
// changes. set_control on any name not in this list is a documented no-op
// (see session.h's doc comment) rather than growing control_channels_ from
// a possibly-concurrent caller.
const char* const kControlChannelNames[] = {
    "steer",
    "throttle",
    "brake",
    "handbrake",
    "clutch",
    "shift_up_count",
    "shift_down_count",
    "ignition",
    "starter",
    "electric.ready", // electric propulsion enable, independent of combustion ignition
    "assist.auto_shift",
    "assist.auto_clutch",
    "assist.auto_blip",
    "assist.traction_control",
    "assist.aero_control", // physics_sim assist unit (assists I5): rear-wing automation; only a car whose unit carries aero_control registers it in the World
    "assist.drive_mode", // physics_sim assists I7: 0 eco, 1 normal, 2 sport; only a car with a drive_modes part registers it in the World
    "assist.launch_control", // physics_sim assists I4: launch control on/off (1/0); only a car with the part registers it; a drive-mode change writes it (I7c)
    "cabin.blink_lit",
    "cabin.hazard",
    "cabin.indicator",
    "cabin.indicator_left",
    "cabin.indicator_right",
    "cabin.brake_lamp",
    "cabin.horn",
    "park_lock",
    "gear_request", // -100 means no absolute request; zero is neutral
    "transmission.selector", // reserved (the automatic's selector rides on gear_request + park_lock)
    "transmission.mode", // physics automatic_tcu: >= 0.5 = sport shift schedule; only automatic/dual-clutch cars register it
    "epb", // physics owns edge detection and the parking latch
    "assist.abs", // physics_sim assists I5 part 2: ABS on/off (>= 0.5); only a car whose assist unit has the abs block registers it
    "assist.esc", // physics_sim assists I6: ESC mode 0 off, 1 on, 2 sport; only a car whose unit has the esc block registers it
    "nitrous_arm", // N2O arm switch, a plain 0/1 level (owner 2026-10-05; only cars with a nitrous kit declare it)
    "cabin.lights", // 0 off, 1 dipped, 2 main beam (DriverActions "lights"); visual only
    "cabin.light_mode", // headlamp switch 0 auto, 1 on, 2 off (DriverActions "lights"); visual only
};
const std::size_t kControlChannelCount = sizeof(kControlChannelNames) / sizeof(kControlChannelNames[0]);

// Terrain mode's streaming stack (R2.2 R4). Declaration order is the
// destruction contract: the streamer holds references to the resident set
// and the loader, so it goes first; the loader's destructor joins its
// workers (waiting out a fetch in flight). The World keeps its own
// shared_ptr to `source` (and through it to `resident`), so both outlive
// this struct when ~Session destroys terrain_ before world_.
struct Session::Terrain {
    Terrain(const TerrainModeConfig& cfg, ps::SurfaceId surface)
        : config(cfg),
          grid(cfg.frame),
          resident(std::make_shared<g2m::phys::ResidentHeightSet>()),
          loader(cfg.fetch, loader_config(cfg, /*require_roads=*/false)),
          streamer(grid, *resident, loader, streamer_config(cfg)),
          source(std::make_shared<g2m::ps_bridge::G2mTerrainSource>(grid, resident, surface)) {
        interest_points.reserve(4);
        floor_catch = FloorCatch(cfg.physics.floor_catch);
    }

    // Road mode (G2.5a-grip R-c): grip comes from per-cell OSM road classes
    // (g2m::ps_bridge::G2mTerrainSource's own road-mode constructor) instead
    // of one uniform SurfaceId - see Session::setup_terrain for how `road`
    // is built from physics.road_surfaces via this Session's SurfaceTable.
    // require_roads=true on the loader (roads ride on the SAME residency
    // entry as heights): an Ok height fetch whose L2 tile's roads come back
    // null is retried/failed exactly like a height-side 500.
    Terrain(const TerrainModeConfig& cfg, g2m::ps_bridge::RoadSurfaceConfig road)
        : config(cfg),
          grid(cfg.frame),
          resident(std::make_shared<g2m::phys::ResidentHeightSet>()),
          loader(cfg.fetch, loader_config(cfg, /*require_roads=*/true)),
          streamer(grid, *resident, loader, streamer_config(cfg)),
          source(std::make_shared<g2m::ps_bridge::G2mTerrainSource>(grid, resident, std::move(road))) {
        interest_points.reserve(4);
        floor_catch = FloorCatch(cfg.physics.floor_catch);
    }

    // Served class mode: road grip and render colour resolve the same terrain.class cell, which is built from the
    // completed roads.geom cross-section/carve footprint. Road metadata remains resident for speed limits and
    // navigation; class tiles are required alongside it so a missing material map cannot quietly become grass.
    Terrain(const TerrainModeConfig& cfg, g2m::ps_bridge::ClassSurfaceConfig classes)
        : config(cfg),
          grid(cfg.frame),
          resident(std::make_shared<g2m::phys::ResidentHeightSet>()),
          loader(cfg.fetch, loader_config(cfg, /*require_roads=*/true, /*require_classes=*/true)),
          streamer(grid, *resident, loader, streamer_config(cfg)),
          source(std::make_shared<g2m::ps_bridge::G2mTerrainSource>(grid, resident, std::move(classes))) {
        interest_points.reserve(4);
        floor_catch = FloorCatch(cfg.physics.floor_catch);
    }

    // physics.lookahead_s / lookahead_cap_m; env RG_STREAM_LOOKAHEAD_S / RG_STREAM_LOOKAHEAD_CAP_M override them
    // (experiments only).
    static g2m::phys::StreamerConfig streamer_config(const TerrainModeConfig& cfg) {
        g2m::phys::StreamerConfig sc;
        sc.lookahead_s = stream_trace::env_double("RG_STREAM_LOOKAHEAD_S", cfg.physics.lookahead_s);
        sc.lookahead_cap_m = stream_trace::env_double("RG_STREAM_LOOKAHEAD_CAP_M", cfg.physics.lookahead_cap_m);
        sc.gate_ahead_cap_m = sc.lookahead_cap_m; // the swept relocation gate reaches as far as the look-ahead
        sc.rank_by_time_to_reach = cfg.physics.rank_by_time_to_reach;
        return sc;
    }

    static g2m::phys::LoaderConfig loader_config(const TerrainModeConfig& cfg, bool require_roads,
                                                 bool require_classes = false) {
        g2m::phys::LoaderConfig lc;
        // env RG_STREAM_LOADER_WORKERS overrides physics.loader_workers (experiments only).
        lc.workers = static_cast<int>(stream_trace::env_double("RG_STREAM_LOADER_WORKERS", cfg.physics.loader_workers));
        lc.require_roads = require_roads;
        lc.require_classes = require_classes;
        return lc;
    }

    TerrainModeConfig config;
    g2m::phys::PhysicsTileGrid grid;
    std::shared_ptr<g2m::phys::ResidentHeightSet> resident;
    g2m::phys::HeightTileLoader loader;
    g2m::phys::PhysicsTerrainStreamer streamer;
    std::shared_ptr<g2m::ps_bridge::G2mTerrainSource> source;
    std::unique_ptr<GateTrace> trace; // RG_STREAM_TRACE only
    ps_godot::FallDetector fall_detector;
    FloorCatch floor_catch;
    std::vector<g2m::phys::InterestPoint> interest_points; // Session::physics_interest_points' buffer
};

namespace {

using Clock = std::chrono::steady_clock;

// std::getenv is deprecated under the Windows UCRT (a /WX error), same as
// world_config.cpp's safe_getenv; empty when unset.
std::string env_or_empty(const char* name) {
#ifdef _WIN32
    char* buf = nullptr;
    std::size_t len = 0;
    if (_dupenv_s(&buf, &len, name) != 0 || buf == nullptr) return std::string();
    std::string value(buf);
    std::free(buf);
    return value;
#else
    const char* value = std::getenv(name);
    return value != nullptr ? std::string(value) : std::string();
#endif
}

// RG_LOG_CHEAT_SOAK=1: one stderr line per weather-cheat / engine-soak event (owner tries 8-13: a respawn under a cheat soaked
// at the natural air). Cheap when off (one cached flag).
bool cheat_soak_log_on() {
    static const bool on = !env_or_empty("RG_LOG_CHEAT_SOAK").empty();
    return on;
}
void cheat_soak_log(const char* fmt, ...) {
    if (!cheat_soak_log_on()) return;
    char buf[400];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    std::fprintf(stderr, "RG_CHEAT_SOAK %s\n", buf);
}

double ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// A FallDetector height sample that touches a hole (NoData or Absent: the
// source writes ps::kHeightfieldNoCollision = FLT_MAX there) is not a ground
// height - a "fall" measured against it is the detector's artefact, not a
// fall through the ground.
constexpr double kHoleHeightThreshold = 1.0e6;

// physics.road_surfaces.{field} -> a SurfaceId valid as a road-mode grip
// value: present in the SurfaceTable AND < 255 (the Jolt heightfield
// material index is 8 bits, slot 255 reserved for kInvalidSurfaceId -
// physics_sim/core/src/backend/jolt/jolt_backend.cpp's
// shared_surface_material_list()). The pre-existing uniform
// physics.terrain_surface path has no such check and must keep none, so
// this helper is used only for the three road_surfaces names.
ps::SurfaceId resolve_grip_surface(const ps::io::SurfaceTable& table, const char* field, const std::string& name) {
    const ps::SurfaceId id = table.id_for(name);
    if (id == ps::kInvalidSurfaceId) {
        throw std::invalid_argument(std::string("Session: physics.road_surfaces.") + field + " '" + name +
                                    "' is not in the surface table");
    }
    if (id >= 255) {
        throw std::invalid_argument(std::string("Session: physics.road_surfaces.") + field + " '" + name +
                                    "' has surface id " + std::to_string(id) + " (must be < 255)");
    }
    return id;
}

constexpr double kPi = 3.14159265358979323846;

// The heading Session::request_flip_upright relocates to: the chassis local
// +X (forward) axis rotated to world and projected onto the horizontal
// plane, or - when the car is standing on its nose or tail and that
// projection is too short (< 0.2) to trust - the local +Y (left) axis
// projected instead, offset by -pi/2 so it reads as the same heading a level
// car with that left axis would have (see request_flip_upright's doc
// comment). Both degenerate cannot happen for a unit rotation; falls back to
// yaw 0 defensively.
double flip_upright_yaw(const ps::Quat& orientation) {
    const ps::Vec3 fwd = orientation.rotate(ps::Vec3::unit_x());
    const double fwd_h = std::sqrt(fwd.x * fwd.x + fwd.y * fwd.y);
    if (fwd_h >= 0.2) return ps::math::atan2(fwd.y, fwd.x);
    const ps::Vec3 left = orientation.rotate(ps::Vec3::unit_y());
    const double left_h = std::sqrt(left.x * left.x + left.y * left.y);
    if (left_h >= 0.2) return ps::math::atan2(left.y, left.x) - kPi * 0.5;
    return 0.0;
}

} // namespace

std::unique_ptr<ps::World> Session::make_world(const SessionConfig& config) {
    ps::WorldConfig world_config;
    world_config.tick_rate_hz = config.tick_rate_hz;
    world_config.substep_rate_hz = config.substep_rate_hz;
    world_config.gravity = config.gravity;
    world_config.air_density = sample_environment(config.environment,config.chassis_z_m,0).air_density;
    world_config.job_workers = static_cast<int>(config.job_workers);
    world_config.tyre_wear.enabled = config.tyre_wear;
    world_config.tyre_wear.wear_rate_scale = config.tyre_wear_multiplier;
    world_config.tyre_wear.visual_scale = config.tyre_wear_visual_scale;
    world_config.tyre_wear.zones = config.tyre_wear && config.tyre_wear_zones;
    return std::make_unique<ps::World>(world_config);
}

Session::Session(const SessionConfig& config)
    : config_(config), world_(make_world(config)), loop_(config.tick_rate_hz) {
    smoke_host_ = std::make_unique<SmokeHost>();
    build_world_contents(config);

    control_channels_.reserve(kControlChannelCount);
    for (std::size_t i = 0; i < kControlChannelCount; ++i) {
        control_channels_[kControlChannelNames[i]].store(0.0, std::memory_order_relaxed);
    }
    control_channels_["gear_request"].store(-100.0, std::memory_order_relaxed);
    // The assist channels start at the car's own defaults (physics_sim: the assist unit's default TC mode, else the
    // traction_control block's `enabled`; aero automation: the unit's default_enabled). The game sets no default of its own.
    if(have_vehicle_) {
        // A drive_modes part writes the mode's TC / LC defaults into the channels itself on a mode change (assists I7c);
        // adopt_physics_channel_writes mirrors that back into this store after every step.
        for(const char* name:{"electric.ready","assist.traction_control","assist.aero_control","assist.drive_mode","assist.launch_control","assist.abs","assist.esc"})
            control_channels_[name].store(world_->get_control(name),std::memory_order_relaxed);
    }
    install_weather();
}

Session::~Session() { stop(); if (trailer_rig_ && world_) trailer_rig_->remove(*world_); truck_cancel_.store(true); traffic_cancel_.store(true); if(truck_worker_.joinable())truck_worker_.join(); if(traffic_worker_.joinable())traffic_worker_.join(); }

void Session::build_world_contents(const SessionConfig& config) {
    traffic_stuck_.clear();traffic_stuck_summary_time_=0;
    surface_table_ = std::make_shared<ps::io::SurfaceTable>(config.surface_table_path);
    world_->set_surface_table(surface_table_);

    ps::Pose chassis_pose;
    chassis_pose.position = ps::Vec3{0.0, 0.0, config.chassis_z_m};

    if (config.terrain) {
        chassis_pose = setup_terrain(*config.terrain);
        spawn_x_ = config.terrain->spawn_x;
        spawn_y_ = config.terrain->spawn_y;
        spawn_yaw_rad_ = config.terrain->spawn_yaw_rad;
    } else {
        // Ground: one large flat static box, top face at world z=0 - mirrors
        // external/physics_sim/data/scenarios/vehicle_step_steer.json's own
        // "ground" body exactly (see session.h's SessionConfig comment).
        ps::BodyDesc desc;
        // V8: wet grip needs a surface id on the ground; only a mesh carries one, so weather turns the box into one.
        const bool tag_ground = config.weather && !config.weather->ground_surface.empty();
        if (config.ground_tessellated || tag_ground) {
            // PHYS-047: a huge ground must be a mesh with small triangles, not one big box.
            const double half_y = config.ground_half_extent_y_m > 0.0 ? config.ground_half_extent_y_m : config.ground_half_extent_m;
            ps::MeshShape mesh = flat_ground_mesh(config.ground_half_extent_m, half_y);
            if (tag_ground) {
                const ps::SurfaceId id = surface_table_->id_for(config.weather->ground_surface);
                if (id == ps::kInvalidSurfaceId)
                    throw std::invalid_argument("Session: weather ground_surface '" + config.weather->ground_surface + "' is not in the surface table");
                mesh.triangle_surface_ids.assign(mesh.indices.size() / 3, id);
            }
            desc.shape = std::move(mesh);
            desc.pose.position = ps::Vec3{0.0, 0.0, 0.0};
        } else {
            if (config.ground_half_extent_m > kMaxFlatGroundBoxHalfExtentM) {
                throw std::invalid_argument("Session: a flat ground box above 1000 m half-extent gives phantom wheel-cast hits (PHYS-047); set ground_tessellated");
            }
            desc.shape = ps::BoxShape{ps::Vec3{config.ground_half_extent_m, config.ground_half_extent_m, 0.5}};
            desc.pose.position = ps::Vec3{0.0, 0.0, -0.5};
        }
        desc.motion = ps::BodyMotionType::Static;
        desc.friction = config.ground_friction;
        ground_body_ = world_->create_body(desc);
    }

    // Chassis: mirrors the same scenario's "chassis" body exactly (mass,
    // half_extents, z, friction, allow_sleep=false, gravity_enabled=true -
    // every field SessionConfig does not override is BodyDesc's own
    // default, same as the scenario JSON leaving it unspecified).
    {
        ps::BodyDesc desc;
        desc.shape = ps::BoxShape{config.chassis_half_extents};
        if (!config.chassis_collision_path.empty()) {
            // The hull carries the contacts (roof, nose, flanks, underbody); the box keeps the authored mass properties.
            // The vehicle's wheel casts exclude their own chassis, so the hull reaching into the arches is harmless.
            desc.mass_shape = desc.shape;
            desc.shape = ps::io::load_chassis_hull_json(config.chassis_collision_path);
        }
        desc.motion = ps::BodyMotionType::Dynamic;
        desc.mass = config.chassis_mass_kg;
        desc.pose = chassis_pose;
        desc.velocity.linear = config.chassis_initial_velocity;
        desc.friction = config.chassis_friction;
        desc.allow_sleep = false;
        chassis_body_ = world_->create_body(desc);
    }

    throw_if_cancelled();
    if(config.startup) config.startup->stage.store(StartupProgress::EngineMaps,std::memory_order_relaxed);
    if (config.vehicle_definition) {
        vehicle_desc_ = *config.vehicle_definition;
    } else {
        ps::io::EngineMapOptions options;
        options.pool=&world_->job_system();
        if(config.startup) {
            options.cancel=&config.startup->cancel;
            options.on_progress=[progress=config.startup](std::size_t done,std::size_t total) {
                progress->engine_maps_total.store(static_cast<std::uint32_t>(total),std::memory_order_relaxed);
                progress->engine_maps_done.store(static_cast<std::uint32_t>(done),std::memory_order_relaxed);
            };
        }
        std::size_t generated = 0;
        options.generation_count_out = &generated;
        if (config.engine_map_cache_enabled) {
            // Vehicle files live in <physics_sim>/data/vehicles; use the
            // same persistent cache location as physics_sim's Godot demo.
            if (!config.engine_map_cache_dir.empty()) {
                options.cache_dir = config.engine_map_cache_dir;
            } else {
                const auto vehicle_path = std::filesystem::absolute(config.vehicle_json_path);
                const auto library_root = vehicle_path.parent_path().parent_path().parent_path();
                options.cache_dir = (library_root / "out" / "godot_engine_cache").string();
            }
        }
        vehicle_desc_ = rg::load_vehicle(config.vehicle_json_path, options);
        if (config.turbo_map_extension) {
            // Start-up runs on a worker, never the main thread. An extended map is cached next to the engine maps.
            if(config.startup) config.startup->stage.store(StartupProgress::EngineMaps,std::memory_order_relaxed);
            const rg::TurboExtensionResult ext = rg::extend_turbo_maps(vehicle_desc_, config.vehicle_json_path, options.cache_dir,
                                                                       *config.turbo_map_extension, &world_->job_system(),
                                                                       config.startup ? &config.startup->cancel : nullptr);
            throw_if_cancelled();
            if (ext.status != rg::TurboExtensionResult::Status::NotApplicable)
                std::fprintf(stderr, "RG_TURBO_MAP status=%s uncovered=%d->%d chokes=%d choke_kg_s=%.4f demand_kg_s=%.4f key=%016llx seconds=%.2f %s\n",
                             rg::to_string(ext.status), ext.uncovered_steps_before, ext.uncovered_steps_after, ext.choke.chokes ? 1 : 0,
                             ext.choke.choke_flow_kg_s, ext.choke.demand_flow_kg_s, static_cast<unsigned long long>(ext.cache_key),
                             ext.seconds, ext.message.c_str());
        }
        std::fprintf(stderr, "RG_ENGINE_MAP_CACHE enabled=%s generated=%zu dir=%s\n",
                     config.engine_map_cache_enabled ? "yes" : "no", generated, options.cache_dir.c_str());
    }
    if (config.rolling_resistance_model != "quadratic" && config.rolling_resistance_model != "fourth_power")
        throw std::invalid_argument("Session: rolling_resistance_model must be quadratic or fourth_power");
    const auto rolling_law = config.rolling_resistance_model == "quadratic"
        ? ps::vehicle::RollingResistanceSpeedLaw::Quadratic
        : ps::vehicle::RollingResistanceSpeedLaw::FourthPower;
    for (auto& wheel : vehicle_desc_.wheels)
        ps::vehicle::select_rolling_resistance_speed_law(wheel.tyre, rolling_law);
    std::fprintf(stderr, "RG_ROLLING_RESISTANCE model=%s wheels=%zu\n",
                 config.rolling_resistance_model.c_str(), vehicle_desc_.wheels.size());
    std::printf("RG_ASSISTS unit=%s tc_fitted=%s tc_default_code=%d aero_control=%s\n",
                vehicle_desc_.assist_unit?ps::vehicle::kAssistGrades[static_cast<int>(vehicle_desc_.assist_unit->grade)].id.data():"none",
                vehicle_desc_.traction_control.fitted?"yes":"no",
                static_cast<int>(ps::vehicle::traction_default_channel_value(vehicle_desc_.traction_control,vehicle_desc_.assist_unit)),
                ps::vehicle::find_aero_control_surface(vehicle_desc_.aero,vehicle_desc_.assist_unit)?"fitted":"no");
    apply_aero_map_selection(config.aero_map_selection_path,vehicle_desc_);
    // Spawn: cold soak at the air temperature of the first tick (physics_sim EngineThermal::begin_tick consumes it).
    if (!config.engine_soak_path.empty()) {
        std::string soak_error;
        if (!load_engine_soak_settings(config.engine_soak_path, soak_settings_, &soak_error)) throw std::invalid_argument("Session: " + soak_error);
    }
    if (!config.drive_power_path.empty()) {
        std::string dp_error;
        if (!load_drive_power_settings(config.drive_power_path, drive_power_settings_, &dp_error)) throw std::invalid_argument("Session: " + dp_error);
    }
    drive_power_filter_ = DrivePowerFilter(drive_power_settings_.filter_tau_s);
    if (config.engine_cold_start && vehicle_desc_.powertrain.thermal)
        vehicle_desc_.powertrain.thermal->start = ps::drivetrain::ThermalStartKind::Ambient;
    vehicle_id_ = world_->create_vehicle(vehicle_desc_, chassis_body_);
    have_vehicle_ = true;
    if (!config.soil_bearing_path.empty()) {
        SoilBearingConfig soil;
        std::string soil_error;
        if (!load_soil_bearing_config(config.soil_bearing_path, soil, &soil_error)) throw std::invalid_argument("Session: " + soil_error);
        std::vector<SoilSurfaceClass> by_surface(surface_table_->size());
        soil_soft_ids_.clear();
        for (const auto& [name, cls] : soil.surfaces) {
            const ps::SurfaceId id = surface_table_->id_for(name);
            if (id == ps::kInvalidSurfaceId) throw std::invalid_argument("Session: soil bearing surface '" + name + "' is not in the surface table");
            by_surface[id] = cls;
            soil_soft_ids_.push_back(id);
        }
        std::sort(soil_soft_ids_.begin(), soil_soft_ids_.end());
        soil_source_ = std::make_shared<RoadSoilSource>(world_->backend(), soil.table, std::move(by_surface), std::vector<ps::BodyId>{chassis_body_});
        world_->set_soil_source(soil_source_);
    }
    walker_wheels_.clear();
    for (const auto& wheel : vehicle_desc_.wheels) {
        walker_wheels_.push_back(WheelFootprint{wheel.attachment_local.x, wheel.attachment_local.y, wheel.wheel_radius,
                                                0.5 * wheel.wheel_width});
    }
    if(!vehicle_desc_.aero.fans.empty()&&config_.environment.fan_battery_energy_j>0)
        world_->credit_aero_fan_energy(vehicle_id_,config_.environment.fan_battery_energy_j);
    setup_damage();
    if (config.trailer) {
        trailer_rig_ = std::make_unique<TrailerRig>(config.trailer);
        trailer_rig_->set_rolling_resistance_law(rolling_law);
        // Pose history: [0] the chassis, [1] the trailer.
        pose_history_scratch_.assign(2, ps::Pose{});
        pose_history_teleport_.assign(2, 0);
        if (config.trailer_restore.present) {
            TrailerCommand c;
            c.kind = TrailerCommand::Kind::Spawn;
            c.trailer_kind = config.trailer_restore.kind;
            c.load = config.trailer_restore.load;
            c.coupled = config.trailer_restore.coupled;
            trailer_commands_.push_back(std::move(c));
            trailer_pending_.store(true, std::memory_order_release);
        }
    }
    spawn_tick_ = world_->tick();
    throw_if_cancelled();
    if(config.startup) config.startup->stage.store(StartupProgress::Done,std::memory_order_relaxed);
}

ps::Pose Session::setup_terrain(const TerrainModeConfig& tm_in) {
    // RG_STREAM_TRACE: time every physics tile fetch (stream_trace_gate.h); otherwise tm_in is used as is.
    TerrainModeConfig tm_traced = tm_in;
    std::shared_ptr<TracingFetch> trace_fetch;
    if (stream_trace::enabled() && tm_in.fetch != nullptr) {
        trace_fetch = std::make_shared<TracingFetch>(tm_in.fetch);
        tm_traced.fetch = trace_fetch;
    }
    const TerrainModeConfig& tm = tm_traced;
    const WorldConfig::PhysicsTerrainConfig& phys = tm.physics;
    if (tm.fetch == nullptr) throw std::invalid_argument("Session: terrain mode needs a height-tile fetch");
    if (!(phys.radius_m > 0.0)) throw std::invalid_argument("Session: physics.radius_m must be > 0");
    if (phys.max_tile_fills_per_tick < 1) {
        throw std::invalid_argument("Session: physics.max_tile_fills_per_tick must be >= 1");
    }
    if (!(phys.startup_timeout_s > 0.0)) throw std::invalid_argument("Session: physics.startup_timeout_s must be > 0");

    // R9: the cancel flag is also checked around the (in a debug build
    // slow, uncancellable) TileManager pool construction, not only in the
    // gate and priming loops below.
    throw_if_cancelled();
    // The loaders start inside Terrain's constructor: until the start-up gate has opened every tile they
    // ask the terrain service for is a gate tile (Priority::Gate), afterwards the ring and its prefetch
    // (Priority::Physics). The fetch interface carries no per-tile hint, so ring and prefetch share one
    // priority.
    if (tm.world_terrain) tm.world_terrain->set_physics_priority(g2m::world::Priority::Gate);
    if (phys.road_surfaces.enabled) {
        // Both hard errors below fail fast rather than silently falling back to "everything off-road".
        if (!tm.road_layer_available) {
            throw std::invalid_argument(
                "Session: physics.road_surfaces.enabled but this release has no g2m.src.osm road layer");
        }
        if (tm.world_terrain != nullptr && tm.world_terrain->served_terrain_class()) {
            if (!tm.fetch->provides_classes()) {
                throw std::invalid_argument(
                    "Session: class-based road physics is enabled but the terrain fetch does not provide g2m.terrain.class");
            }
            const ps::SurfaceId paved = resolve_grip_surface(*surface_table_, "paved", phys.road_surfaces.paved);
            const ps::SurfaceId unpaved = resolve_grip_surface(*surface_table_, "unpaved", phys.road_surfaces.unpaved);
            const ps::SurfaceId off_road = resolve_grip_surface(*surface_table_, "off_road", phys.road_surfaces.off_road);
            auto classes = g2m::classes::SurfaceIdTable::build(
                [this, paved](g2m::SurfaceKind kind) -> std::uint16_t {
                    if (kind == g2m::SurfaceKind::Unknown) return static_cast<std::uint16_t>(paved);
                    const std::string name(rg::surface_name_for_kind(kind));
                    const ps::SurfaceId id = surface_table_->id_for(name);
                    if (id == ps::kInvalidSurfaceId) {
                        throw std::invalid_argument("Session: terrain.class surface kind '" + name +
                                                    "' is not in the surface table");
                    }
                    return static_cast<std::uint16_t>(id);
                },
                [paved, unpaved, off_road](g2m::LandClass land) -> std::uint16_t {
                    if (land == g2m::LandClass::PavedRoad) return static_cast<std::uint16_t>(paved);
                    if (land == g2m::LandClass::UnpavedRoad) return static_cast<std::uint16_t>(unpaved);
                    return static_cast<std::uint16_t>(off_road);
                });
            // Road clearing tiers in class mode (render_classes "none": the route-stamped physics class tiles carry the
            // ribbon's tier in TerrainClassTile::road_tier): a paved node with a tier resolves to its tier class
            // (road_t1 .. road_t6), a missing class throws; without tiers the table is as before.
            if (const std::shared_ptr<const RoadTiersConfig> tiers = tm.world_terrain ? tm.world_terrain->road_tiers() : nullptr) {
                road_tier_ids_ = resolve_road_tier_surfaces(*surface_table_, *tiers);
                apply_road_tiers_to_class_table(classes, *road_tier_ids_);
            }
            terrain_ = std::make_unique<Terrain>(
                tm, g2m::ps_bridge::ClassSurfaceConfig{classes, static_cast<ps::SurfaceId>(off_road)});
        } else {
            if (!tm.fetch->provides_roads()) {
                throw std::invalid_argument(
                    "Session: physics.road_surfaces.enabled but the terrain fetch does not provide roads");
            }
            const ps::SurfaceId paved = resolve_grip_surface(*surface_table_, "paved", phys.road_surfaces.paved);
            const ps::SurfaceId unpaved = resolve_grip_surface(*surface_table_, "unpaved", phys.road_surfaces.unpaved);
            const ps::SurfaceId off_road = resolve_grip_surface(*surface_table_, "off_road", phys.road_surfaces.off_road);
            // Road clearing tiers (rg/road_tiers.h, WorldTerrain::road_tiers): a paved road resolves to the physics
            // surface class of its tier (road_t1 .. road_t6, the segments carry RoadSegment::tier), a missing class
            // throws. Without tiers the single paved id as before. Class mode (above) takes the tier from the class tile.
            g2m::RoadValueLut lut;
            const std::shared_ptr<const RoadTiersConfig> tiers = tm.world_terrain ? tm.world_terrain->road_tiers() : nullptr;
            if (tiers) {
                road_tier_ids_ = resolve_road_tier_surfaces(*surface_table_, *tiers);
                lut = make_road_tier_lut(*road_tier_ids_, off_road, unpaved);
            } else {
                lut = g2m::RoadValueLut::by_land_class(
                    off_road, {{g2m::LandClass::PavedRoad, paved}, {g2m::LandClass::UnpavedRoad, unpaved}});
            }
            terrain_ = std::make_unique<Terrain>(tm, g2m::ps_bridge::RoadSurfaceConfig{lut, off_road});
        }
    } else {
        const ps::SurfaceId surface = surface_table_->id_for(phys.terrain_surface);
        if (surface == ps::kInvalidSurfaceId) {
            throw std::invalid_argument("Session: physics.terrain_surface '" + phys.terrain_surface +
                                        "' is not in the surface table");
        }
        terrain_ = std::make_unique<Terrain>(tm, surface);
    }
    // The loader gate must cover every footprint a background shape may read.
    if (phys.prefetch_margin_tiles > static_cast<std::uint32_t>(g2m::phys::StreamerConfig{}.gate_margin_tiles) ||
        phys.prefetch_max_tiles > 1024 ||
        ((phys.prefetch_margin_tiles == 0) != (phys.prefetch_max_tiles == 0))) {
        throw std::invalid_argument("Session: invalid terrain prefetch margin/cap (margin exceeds streamer gate)");
    }
    // The TileManager pool is sized for TWO interest points (R9b: the player's
    // car plus a followed NPC/truck, physics_interest_points): twice the
    // single-square pool make_terrain_config computes. The priming check below
    // still compares against ONE square - priming runs with one point.
    ps::terrain::TerrainConfig terrain_config = g2m::ps_bridge::make_terrain_config(
        phys.radius_m, phys.max_tile_fills_per_tick, phys.prefetch_margin_tiles, phys.prefetch_max_tiles);
    terrain_config.max_resident_tiles *= 2;
    world_->set_terrain_source(terrain_->source, terrain_config);
    if (trace_fetch) terrain_->trace = std::make_unique<GateTrace>(trace_fetch);

    throw_if_cancelled();
    StartupProgress* progress = config_.startup.get();
    if (progress) progress->stage.store(StartupProgress::WaitingForGate, std::memory_order_relaxed);

    // 1. Start-up: block until the gate around the spawn point is ready.
    // Failed keys are retried here (a transient 5xx at start-up must not be
    // fatal); the timeout is the one hard error (a cancellation, R9, throws
    // SessionCancelled instead).
    const Clock::time_point t0 = Clock::now();
    StartupWatch watch(StartupWatchConfig{phys.startup_timeout_s, phys.startup_max_s});
    while (!gate_check()) {
        throw_if_cancelled();
        if (status_.failed.load(std::memory_order_relaxed) > 0) terrain_->streamer.retry_failed();
        const StartupVerdict verdict = watch.observe(
            ms_since(t0) / 1000.0,
            StartupSignature{status_.missing_required.load(), status_.inflight.load(), status_.resident_l0.load(),
                             status_.failed.load()});
        if (verdict != StartupVerdict::Waiting) {
            throw std::runtime_error(
                std::string("Session: terrain start-up ") +
                (verdict == StartupVerdict::NoProgress
                     ? "made no progress for " + std::to_string(phys.startup_timeout_s)
                     : "exceeded the absolute cap of " + std::to_string(phys.startup_max_s)) +
                " s (gate missing " + std::to_string(status_.missing_required.load()) + ", inflight " +
                std::to_string(status_.inflight.load()) + ", failed " + std::to_string(status_.failed.load()) + ")");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    status_.startup_ms.store(ms_since(t0), std::memory_order_relaxed);
    if (tm.world_terrain) tm.world_terrain->set_physics_priority(g2m::world::Priority::Physics);

    sync_road_decks();

    // 2. Prime: step K ticks with no vehicle so TileManager fills its whole
    // square (at most max_tile_fills_per_tick per tick) before anything can
    // touch the ground.
    const int r_tm = static_cast<int>(std::ceil(phys.radius_m / terrain_->grid.tile_size_m()));
    const std::size_t side = static_cast<std::size_t>(2 * r_tm + 1);
    const std::size_t square = side * side;
    const int prime_ticks = tm.prime_ticks > 0
                                ? tm.prime_ticks
                                : static_cast<int>((square + phys.max_tile_fills_per_tick - 1) /
                                                   phys.max_tile_fills_per_tick) +
                                      1;
    if (progress) {
        progress->prime_total.store(static_cast<std::uint32_t>(prime_ticks), std::memory_order_relaxed);
        progress->stage.store(StartupProgress::Priming, std::memory_order_relaxed);
    }
    for (int k = 0; k < prime_ticks; ++k) {
        throw_if_cancelled();
        step_blocking("terrain priming");
        if (progress) progress->prime_done.store(static_cast<std::uint32_t>(k + 1), std::memory_order_relaxed);
    }
    status_.prime_ticks.store(static_cast<std::uint32_t>(prime_ticks), std::memory_order_relaxed);

    const std::size_t resident = world_->terrain_resident_tile_count();
    const std::size_t starved = world_->terrain_starved_tile_count();
    const std::uint64_t misses = terrain_->source->fill_miss_count();
    if (resident < square || starved != 0 || misses != 0) {
        throw std::runtime_error("Session: terrain priming failed after " + std::to_string(prime_ticks) +
                                 " ticks (resident tiles " + std::to_string(resident) + " of " +
                                 std::to_string(square) + ", starved " + std::to_string(starved) +
                                 ", fill misses " + std::to_string(misses) + ")");
    }

    throw_if_cancelled();
    if (progress) progress->stage.store(StartupProgress::Spawning, std::memory_order_relaxed);

    // 3. Spawn: five rays straight down (ray_spawn_pose).
    ps::Pose pose;
    double miss_x = 0.0, miss_y = 0.0;
    if (!ray_spawn_pose(tm.spawn_x, tm.spawn_y, tm.spawn_yaw_rad, phys.spawn_clearance_m, pose, miss_x, miss_y)) {
        char msg[160];
        std::snprintf(msg, sizeof msg, "Session: spawn over NoData (no ground under (%.2f, %.2f))", miss_x, miss_y);
        throw std::runtime_error(msg);
    }
    return pose;
}

bool Session::ray_spawn_pose(double x, double y, double yaw_rad, double clearance_m, ps::Pose& out, double& miss_x,
                             double& miss_y) const {
    // Five rays straight down (centre + the four yaw-rotated chassis-
    // footprint corners), from z = +3000 over 6000 m; the chassis centre
    // goes chassis_z_m + clearance_m above the highest hit.
    double s_yaw = 0.0, c_yaw = 1.0;
    ps::math::sincos(yaw_rad, s_yaw, c_yaw);
    const double hx = config_.chassis_half_extents.x;
    const double hy = config_.chassis_half_extents.y;
    const double corners[5][2] = {{0.0, 0.0}, {hx, hy}, {hx, -hy}, {-hx, hy}, {-hx, -hy}};
    double z_max = -1.0e300;
    for (const auto& lc : corners) {
        const double wx = x + c_yaw * lc[0] - s_yaw * lc[1];
        const double wy = y + s_yaw * lc[0] + c_yaw * lc[1];
        const ps::RayCastHit hit =
            world_->backend().ray_cast(ps::Vec3{wx, wy, 3000.0}, ps::Vec3{0.0, 0.0, -1.0}, 6000.0);
        if (!hit.hit) {
            miss_x = wx;
            miss_y = wy;
            return false;
        }
        z_max = std::max(z_max, static_cast<double>(hit.point.z));
    }

    double s_half = 0.0, c_half = 1.0;
    ps::math::sincos(0.5 * yaw_rad, s_half, c_half);
    out.position = ps::Vec3{x, y, z_max + config_.chassis_z_m + clearance_m};
    out.orientation = ps::Quat{0.0, 0.0, s_half, c_half};
    return true;
}

void Session::request_relocate(double x, double y, double yaw_rad, double speed_mps) {
    {
        std::lock_guard<std::mutex> lock(relocate_mutex_);
        relocate_request_ = RelocateTarget{x, y, yaw_rad};
        relocate_request_.speed_mps = speed_mps > 0.0 && std::isfinite(speed_mps) ? speed_mps : 0.0;
    }
    relocate_pending_.store(true, std::memory_order_release);
}

void Session::request_reset_to_spawn() { request_relocate(spawn_x_, spawn_y_, spawn_yaw_rad_); }

void Session::request_flip_upright() { flip_upright_pending_.store(true, std::memory_order_release); }

void Session::take_relocate_request() {
    if (!have_vehicle_) return;
    if (relocate_pending_.load(std::memory_order_acquire)) {
        std::lock_guard<std::mutex> lock(relocate_mutex_);
        relocate_pending_.store(false, std::memory_order_relaxed);
        relocation_ = relocate_request_; // a newer request replaces one still waiting for its gate
        // An explicit relocate already lands upright (ray_spawn_pose's
        // pure-yaw orientation) - drop a same-tick flip request rather than
        // carry it into a later tick against a pose the relocate has already
        // moved past (request_flip_upright's doc comment).
        flip_upright_pending_.store(false, std::memory_order_relaxed);
        return;
    }
    if (flip_upright_pending_.exchange(false, std::memory_order_acq_rel)) {
        const ps::Pose pose = world_->get_pose(chassis_body_);
        relocation_ = RelocateTarget{pose.position.x, pose.position.y, flip_upright_yaw(pose.orientation),false};
    }
}

void Session::finish_relocation() {
    // Priming advances World without traffic controllers: freeze actor motion so
    // preserved NPC route stations and poses remain in agreement after F.
    for(const auto& actor:traffic_actors_)world_->backend().set_motion(actor.body,ps::Motion{});
    if(truck_state_.active)world_->backend().set_motion(truck_body_,ps::Motion{});
    const RelocateTarget target = *relocation_;
    relocation_.reset();
    // A relocation's priming ticks step the World (terrain mode) before the normal tick path reaches apply_weather_requests:
    // a weather cheat queued by a Change car / garage respawn must be in force first, or the new engine soaks at the natural
    // air during those ticks (owner try 12: respawn at -30 C came up at 4 C).
    apply_weather_requests();
    if (cheat_soak_log_on() && have_vehicle_) {
        double coolant = -999.0;
        try { coolant = world_->engine_thermal_state(vehicle_id_).coolant_c; } catch (...) {}
        cheat_soak_log("relocation start tick=%llu coolant=%.1f cheat_active=%d terrain=%d", static_cast<unsigned long long>(world_->tick()), coolant, cheat_active_.load() ? 1 : 0, terrain_ ? 1 : 0);
    }
    // The speed hint steers the streaming after the gate (physics_interest_points) until the player is that fast.
    hint_until_s_ = -1.0;
    if (target.speed_mps > 0.0 && terrain_) {
        double s = 0.0, c = 1.0;
        ps::math::sincos(target.yaw_rad, s, c);
        hint_vx_ = target.speed_mps * c;
        hint_vy_ = target.speed_mps * s;
        hint_until_s_ = world_->sim_time() + terrain_->config.physics.relocation_hint_hold_s;
    }

    // A coupled trailer is let go first (the physics refuses a teleport of a coupled vehicle) and parked beside the car
    // through the priming ticks; it is hooked on again behind the car once the car stands on the ground.
    if (trailer_rig_) trailer_rig_->begin_relocation(*world_, trailer_car());

    // Park the chassis far above the target (above the spawn rays' start, so
    // they never hit it), at rest.
    ps::Pose park;
    park.position = ps::Vec3{target.x, target.y, kRelocateParkZ};
    const ps::Motion still{};
    const auto park_chassis = [&] {
        world_->backend().set_pose(chassis_body_, park);
        world_->backend().set_motion(chassis_body_, still);
        if (trailer_rig_) trailer_rig_->park(*world_, park);
    };
    park_chassis();

    double clearance = 0.0;
    if (terrain_) {
        // The gate around the target is ready; TileManager's interest point
        // is already there (gate_check). Step its priming ticks with the
        // chassis held parked so the pool fills the target's square before
        // anything touches the ground - the start-up priming, repeated.
        const WorldConfig::PhysicsTerrainConfig& phys = terrain_->config.physics;
        clearance = phys.spawn_clearance_m;
        const int r_tm = static_cast<int>(std::ceil(phys.radius_m / terrain_->grid.tile_size_m()));
        const std::size_t side = static_cast<std::size_t>(2 * r_tm + 1);
        const int ticks = terrain_->config.prime_ticks > 0
                              ? terrain_->config.prime_ticks
                              : static_cast<int>((side * side + phys.max_tile_fills_per_tick - 1) /
                                                 phys.max_tile_fills_per_tick) +
                                    1;
        for (int k = 0; k < ticks; ++k) {
            world_->step();
            park_chassis();
        }
    }

    ps::Pose pose;
    double miss_x = 0.0, miss_y = 0.0;
    if (!ray_spawn_pose(target.x, target.y, target.yaw_rad, clearance, pose, miss_x, miss_y)) {
        // Not over ground: leave the car where it was asked to go, parked,
        // and say so - the caller picked a target outside the data.
        status_.relocate_failures.fetch_add(1, std::memory_order_relaxed);
        std::fprintf(stderr, "rg::Session: relocation to (%.1f, %.1f) failed: no ground under (%.2f, %.2f)\n",
                     target.x, target.y, miss_x, miss_y);
        if (trailer_rig_) trailer_rig_->abort_relocation(*world_);
        return;
    }
    world_->backend().set_pose(chassis_body_, pose);
    world_->backend().set_motion(chassis_body_, still);

    // Drivetrain at rest: neutral, hubs stopped, slip relaxation cleared; an
    // engine that was not off is left running (a stalled one restarts).
    ps::vehicle::VehicleResetOptions opts;
    opts.gear = 0;
    opts.hubs_roll_with_chassis = false;
    opts.clutch_locked = false;
    opts.engine_state = world_->powertrain_state(vehicle_id_).engine_state == ps::drivetrain::EngineState::Off
                            ? ps::drivetrain::EngineState::Off
                            : ps::drivetrain::EngineState::Running;
    world_->reset_vehicle(vehicle_id_, opts);
    if (trailer_rig_) trailer_rig_->finish_relocation(*world_, trailer_car());
    if (walker_ && walker_->active()) walker_->halt(); // the priming ticks above stepped the World
    if (fpv_.active()) fpv_.halt();
    status_.relocations.fetch_add(1, std::memory_order_relaxed);
}

std::span<const g2m::phys::InterestPoint> Session::physics_interest_points() {
    // Every physics actor that needs resident terrain gets one entry: the
    // chassis (or, before the vehicle exists, the spawn point or a relocation
    // target) as entry 0, and the followed vehicle (R9b) as entry 1 while one
    // is followed. Later actors (a walker, a parked car) are appended here; the
    // TileManager pool (setup_terrain: twice make_terrain_config's 49 tiles at
    // r = 400 m) is sized for TWO points and must be re-sized for more.
    Terrain& t = *terrain_;
    std::vector<g2m::phys::InterestPoint>& out = t.interest_points;
    out.clear(); // capacity reserved in Terrain's constructor: no allocation per tick
    // The player's point. After a relocation with a speed hint, the hint velocity stands in for a slower actual one
    // (the look-ahead and request order lead along the heading) until the player is that fast or the hold lapses.
    const bool hint_on = hint_until_s_ >= 0.0 && !relocation_ && world_->sim_time() <= hint_until_s_;
    if (!hint_on) hint_until_s_ = -1.0;
    const auto player_point = [&](double px, double py, double pvx, double pvy, double ahead_s) {
        if (hint_until_s_ >= 0.0) {
            const double hint2 = hint_vx_ * hint_vx_ + hint_vy_ * hint_vy_;
            if (pvx * pvx + pvy * pvy >= hint2) {
                hint_until_s_ = -1.0; // the player is at speed: the hint is done
            } else {
                pvx = hint_vx_;
                pvy = hint_vy_;
            }
        }
        g2m::phys::InterestPoint ip{kPlayerInterestId, px, py, pvx, pvy, t.config.physics.radius_m};
        ip.gate_ahead_s = ahead_s;
        return ip;
    };
    double x = t.config.spawn_x, y = t.config.spawn_y, vx = 0.0, vy = 0.0;
    double gate_ahead_s = 0.0;
    if (relocation_) {
        // A relocation in progress: the terrain must come to the target
        // before the car can (R2.2 R9, request_relocate). With a speed hint the
        // gate also covers relocation_gate_s of travel along the heading (RACE-3).
        x = relocation_->x;
        y = relocation_->y;
        if (relocation_->speed_mps > 0.0) {
            double s = 0.0, c = 1.0;
            ps::math::sincos(relocation_->yaw_rad, s, c);
            vx = relocation_->speed_mps * c;
            vy = relocation_->speed_mps * s;
            gate_ahead_s = t.config.physics.relocation_gate_s;
        }
    } else if (have_vehicle_) {
        const ps::Vec3 p = world_->get_pose(chassis_body_).position;
        const ps::Vec3 v = world_->get_motion(chassis_body_).linear;
        x = p.x;
        y = p.y;
        vx = v.x;
        vy = v.y;
    }
    if (walker_ && walker_->active()) {
        // On foot (R9c): the walker is point 0 and the parked car (or the relocation
        // target it is being moved to) keeps its terrain resident as the second
        // point. A followed vehicle cannot coexist with a walker (the mode machine
        // resets the drone target on entering OnFoot); it is ignored meanwhile.
        const ps::Vec3 feet = walker_->state().feet;
        const ps::Vec3 wv = walker_->state().velocity;
        out.push_back(player_point(feet.x, feet.y, wv.x, wv.y, 0.0));
        out.push_back(g2m::phys::InterestPoint{kParkedCarInterestId, x, y, vx, vy, t.config.physics.radius_m});
        return out;
    }
    if (fpv_.active()) {
        // FPV drone: like the walker, the flyer is point 0 and the parked car point 1.
        const ps::Vec3 fp = fpv_.state().position;
        const ps::Vec3 fv = fpv_.state().velocity;
        out.push_back(player_point(fp.x, fp.y, fv.x, fv.y, 0.0));
        out.push_back(g2m::phys::InterestPoint{kParkedCarInterestId, x, y, vx, vy, t.config.physics.radius_m});
        return out;
    }
    out.push_back(player_point(x, y, vx, vy, gate_ahead_s));
    if (const std::uint64_t followed = followed_id_.load(std::memory_order_relaxed); followed != 0) {
        ps::Vec3 p, v;
        if (locate_followed(followed, p, v)) {
            out.push_back(g2m::phys::InterestPoint{kFollowedInterestId, p.x, p.y, v.x, v.y, t.config.physics.radius_m});
        }
    }
    return out;
}

bool Session::locate_followed(std::uint64_t id, ps::Vec3& position, ps::Vec3& velocity) const {
    if (id == 0) return false;
    if (id == kNpcTruckVehicleId) {
        if (!truck_state_.active) return false;
        position = world_->get_pose(truck_body_).position;
        velocity = world_->get_motion(truck_body_).linear;
        return true;
    }
    for (const TrafficActor& actor : traffic_actors_) {
        if (actor.id != id) continue;
        position = world_->get_pose(actor.body).position;
        velocity = world_->get_motion(actor.body).linear;
        return true;
    }
    return false;
}

void Session::check_followed_alive() {
    std::uint64_t id = followed_id_.load(std::memory_order_relaxed);
    if (id == 0) return;
    ps::Vec3 p, v;
    if (locate_followed(id, p, v)) return;
    // Lost: clear it (unless another thread already replaced it) and make it observable.
    if (followed_id_.compare_exchange_strong(id, 0, std::memory_order_relaxed)) {
        status_.followed_lost_id.store(id, std::memory_order_relaxed);
        status_.followed_lost.fetch_add(1, std::memory_order_release);
    }
}

void Session::set_followed_vehicle(std::optional<std::uint64_t> id) {
    followed_id_.store(id.value_or(0), std::memory_order_relaxed);
}

Session::FollowLoss Session::followed_loss() const {
    FollowLoss loss;
    loss.count = status_.followed_lost.load(std::memory_order_acquire);
    loss.id = status_.followed_lost_id.load(std::memory_order_relaxed);
    return loss;
}

std::optional<std::uint64_t> Session::followed_vehicle() const {
    const std::uint64_t id = followed_id_.load(std::memory_order_relaxed);
    if (id == 0) return std::nullopt;
    return id;
}

std::span<const g2m::phys::InterestPoint> Session::last_interest_points() const {
    if (!terrain_) return {};
    return terrain_->interest_points;
}

bool Session::gate_check() {
    Terrain& t = *terrain_;
    if (retry_failed_requested_.exchange(false, std::memory_order_relaxed)) t.streamer.retry_failed();

    const std::span<const g2m::phys::InterestPoint> points = physics_interest_points();
    const Clock::time_point t_update = Clock::now();
    const g2m::phys::GateStatus gs = t.streamer.update(points);
    // Gate tiles ask at Gate, the rest of the ring at Physics (rg/gate_priority.h): they no longer queue behind it.
    if (t.config.world_terrain) t.config.world_terrain->publish_gate_keys(t.streamer.gate_keys());
    last_gate_update_ms_ = ms_since(t_update);
    if (t.trace) t.trace->on_update(t.streamer, *t.resident, t.grid, points, gs);
    const Clock::time_point t_interest = Clock::now();
    // TileManager keeps one interest point per id; the ids are the streamer's
    // own (removing a point that disappears from the list is not needed while
    // the list is fixed at the chassis).
    for (const g2m::phys::InterestPoint& ip : points) {
        world_->set_terrain_interest_point(ip.id, ps::Vec3{ip.x, ip.y, 0.0}, ip.radius_m);
    }
    // The followed point comes and goes (set_followed_vehicle, a lost actor):
    // release its TileManager point when it is no longer in the list.
    const bool has_follow_point = points.size() > 1;
    if (follow_point_active_ && !has_follow_point) world_->remove_terrain_interest_point(kFollowedInterestId);
    follow_point_active_ = has_follow_point;
    status_.interest_points.store(static_cast<std::uint32_t>(points.size()), std::memory_order_relaxed);
    last_gate_interest_ms_ = ms_since(t_interest);

    status_.ready.store(gs.ready, std::memory_order_relaxed);
    status_.missing_required.store(gs.missing_required, std::memory_order_relaxed);
    status_.inflight.store(gs.inflight, std::memory_order_relaxed);
    status_.resident_l0.store(gs.resident, std::memory_order_relaxed);
    status_.failed.store(gs.failed, std::memory_order_relaxed);
    if (StartupProgress* progress = config_.startup.get(); progress != nullptr && !have_vehicle_) {
        progress->missing_required.store(gs.missing_required, std::memory_order_relaxed);
        if (gs.missing_required > progress->gate_total.load(std::memory_order_relaxed)) {
            progress->gate_total.store(gs.missing_required, std::memory_order_relaxed);
        }
        progress->inflight.store(gs.inflight, std::memory_order_relaxed);
        progress->resident_l0.store(gs.resident, std::memory_order_relaxed);
        progress->failed.store(gs.failed, std::memory_order_relaxed);
    }
    return gs.ready;
}

bool Session::step_once(bool from_loop) {
    // Per-phase timing for the tick-spike queue (session.h); only real-time
    // loop attempts are judged - step()'s synchronous retries have no cadence.
    const Clock::time_point t_start = Clock::now();
    TickSpike spike;
    Clock::time_point t_phase = t_start;
    const auto lap = [&t_phase]() {
        const Clock::time_point now = Clock::now();
        const double ms = std::chrono::duration<double, std::milli>(now - t_phase).count();
        t_phase = now;
        return ms;
    };
    const auto finish = [&](TickSpikeKind kind, bool result) {
        if (!from_loop) return result;
        spike.kind = kind;
        spike.total_ms = ms_since(t_start);
        spike.gap_ms = have_last_attempt_
                           ? std::chrono::duration<double, std::milli>(t_start - last_attempt_start_).count()
                           : 0.0;
        spike.prev_total_ms = last_attempt_total_ms_;
        const bool is_spike = spike.total_ms > kTickSpikeAttemptMs || spike.gap_ms > kTickSpikeGapMs;
        have_last_attempt_ = true;
        last_attempt_start_ = t_start;
        last_attempt_total_ms_ = spike.total_ms;
        if (is_spike) {
            spike.tick = world_->tick();
            spike.wall_s = std::chrono::duration<double>(t_start - loop_started_).count();
            if (have_vehicle_) {
                const ps::Vec3 p = world_->get_pose(chassis_body_).position;
                spike.x = p.x;
                spike.y = p.y;
                spike.speed_mps = world_->get_motion(chassis_body_).linear.length();
            }
            if (terrain_) {
                spike.resident_tiles = world_->terrain_resident_tile_count();
                spike.prefetch = world_->terrain_prefetch_stats();
            }
            std::lock_guard<std::mutex> lock(spike_mutex_);
            if (spikes_.size() < kTickSpikeCapacity) {
                spikes_.push_back(spike);
            } else {
                ++spike_overflow_;
            }
        }
        return result;
    };

    take_relocate_request();
    if(relocation_&&relocation_->clear_traffic)update_traffic(true);
    if(relocation_&&relocation_->clear_traffic&&(truck_state_.active||truck_state_.loading)){truck_request_.store(-1);update_npc_truck();}
    check_followed_alive(); // a relocation just cleared the traffic and the truck
    spike.take_relocate_ms = lap();
    if (terrain_) {
        const bool tiles_ok = gate_check();
        const bool decks_ok = tiles_ok ? sync_road_decks(1) : true;
        const bool ready = tiles_ok && decks_ok;
        if (terrain_->trace) {
            terrain_->trace->on_attempt(tiles_ok, decks_ok, have_vehicle_, have_vehicle_ ? world_->get_motion(chassis_body_).linear.length() : 0.0);
        }
        spike.gate_update_ms = last_gate_update_ms_;
        spike.gate_interest_ms = last_gate_interest_ms_;
        lap();
        if (!ready) {
            status_.frozen.store(true, std::memory_order_relaxed);
            if (have_vehicle_) {
                status_.frozen_attempts.fetch_add(1, std::memory_order_relaxed);
                if (!in_freeze_) {
                    in_freeze_ = true;
                    status_.freeze_count.fetch_add(1, std::memory_order_relaxed);
                }
            }
            return finish(TickSpikeKind::Frozen, false); // frozen: vehicle states and simulation time do not advance
        }
        status_.frozen.store(false, std::memory_order_relaxed);
        in_freeze_ = false;
    }

    if (relocation_) {
        // This attempt moves the car instead of driving it (its priming
        // ticks step the World); the next attempt drives again.
        finish_relocation();
        spike.step_ms = lap();
        post_step(from_loop);
        spike.post_ms = lap();
        return finish(TickSpikeKind::Relocation, true);
    }

    // On foot (R9c): a pending get-out/get-in is handled here, past the gate and
    // any relocation, so a spawn only ever happens with the car's terrain resident.
    process_walker_request();
    process_fpv_request();
    process_trailer_requests();
    apply_weather_requests();

    if (have_vehicle_ && drive_script_) {
        drive_script_->apply(DriveTickContext{drive_tick(), chassis_body_, vehicle_id_}, *world_);
    } else if (from_loop) {
        apply_live_controls();
    }
    spike.controls_ms = lap();

    // Everything below reads the chassis (or actors placed around it). Terrain
    // start-up primes the TileManager with World ticks BEFORE the chassis
    // exists (setup_terrain -> step_blocking): chassis_body_ is still the
    // default BodyId{} there, which in a release build silently resolved to
    // backend slot 0 (the first heightfield pool body) and planned the first
    // traffic scan around that body's position. Priming ticks only step.
    if (have_vehicle_) {
        update_npc_truck();
        update_traffic();
        check_followed_alive(); // despawned at its route end / truck removed this tick
        update_walker();
        update_fpv();
        if(weather_installed_) {
            // V8: the environment provides the air (World refuses set_ambient/set_aero_environment); report what it computed last tick.
            const ps::environment::VehicleAir air=world_->vehicle_air(vehicle_id_);
            if(air.valid)environment_sample_={air.pressure_pa,air.temperature_k,air.density_kg_m3,air.wind_world};
        } else {
            environment_sample_=sample_environment(config_.environment,world_->get_pose(chassis_body_).position.z,world_->sim_time());
            if(config_.environment.enabled)world_->set_ambient({environment_sample_.pressure_pa,environment_sample_.temperature_k});
            world_->set_aero_environment({environment_sample_.air_density,environment_sample_.wind_world_m_s});
        }
        // The rear wing is physics_sim's: the assist unit's aero_control (channel assist.aero_control) owns the surface.
        for(std::size_t i=0;i<vehicle_desc_.aero.fans.size();++i)
            world_->set_aero_fan_command(vehicle_id_,i,config_.environment.fan_command);
    }
    if (have_vehicle_) apply_damage_controls();
    update_soil_source();
    if (trailer_rig_ && have_vehicle_) trailer_rig_->before_step(*world_, trailer_car());
    world_->step();
    if (cheat_soak_log_on() && have_vehicle_ && drive_tick() < 3) {
        const ps::environment::VehicleAir air = world_->vehicle_air(vehicle_id_);
        double coolant = -999.0, oil = -999.0;
        try {
            const ps::drivetrain::EngineThermalState st = world_->engine_thermal_state(vehicle_id_);
            coolant = st.coolant_c;
            oil = st.oil_c;
        } catch (...) {}
        cheat_soak_log("tick %llu (drive tick %llu) air_valid=%d air=%.1f C coolant=%.1f oil=%.1f cheat_active=%d weather=%d",
                       static_cast<unsigned long long>(world_->tick()), static_cast<unsigned long long>(drive_tick()),
                       air.valid ? 1 : 0, air.temperature_k - 273.15, coolant, oil, cheat_active_.load() ? 1 : 0, weather_installed_ ? 1 : 0);
    }
    follow_cheat_air_change();
    if (trailer_rig_ && have_vehicle_) trailer_rig_->after_step(*world_, trailer_car(), 1.0 / config_.tick_rate_hz);
    adopt_physics_channel_writes();
    if (have_vehicle_) update_damage();
    spike.step_ms = lap();
    post_step(from_loop);
    spike.post_ms = lap();
    return finish(TickSpikeKind::Stepped, true);
}

// ---- damage model (rg/damage.h) -------------------------------------------------------------------------------------

void Session::setup_damage() {
    if (!config_.damage) return;
    const EngineThermalInfo info = engine_thermal_info(vehicle_desc_);
    damage_.emplace(config_.damage->config, config_.damage->state, info.overheat_c);
    damage_enabled_.store(config_.damage->enabled, std::memory_order_relaxed);
    damage_enabled_applied_ = config_.damage->enabled;
    damage_seized_ = info.present && damage_enabled_applied_ && damage_->seized() != nullptr;
    {
        std::lock_guard<std::mutex> lock(damage_mutex_);
        damage_report_.present = true;
        damage_report_.thermal = info.present;
        publish_damage_locked();
    }
    // A car brought in damaged drives damaged from its first tick (the queued factors apply at the first tick boundary).
    if (info.present && damage_enabled_applied_) apply_damage_scales(damage_->scales());
}

void Session::publish_damage_locked() {
    damage_report_.enabled = damage_enabled_applied_;
    damage_report_.state = damage_->state();
    const DamagePartConfig* seized = damage_->seized();
    damage_report_.seized = damage_seized_;
    damage_report_.seized_part = damage_seized_ && seized != nullptr ? seized->id : std::string();
    damage_report_.check_engine = damage_enabled_applied_ && check_engine_lit(config_.damage->config.check_engine, damage_applied_, damage_seized_);
}

void Session::apply_damage_scales(const DamageScales& scales) {
    if (scales == damage_applied_) return; // healthy and never damaged: the physics is never called
    // Each seam is called only when its own factors changed, so a cooling-only damage never touches the friction.
    if (scales.radiator_ua != damage_applied_.radiator_ua || scales.fan_flow != damage_applied_.fan_flow)
        world_->set_engine_cooling_capacity(vehicle_id_, ps::drivetrain::CoolingCapacity{scales.radiator_ua, scales.fan_flow});
    if (scales.friction != damage_applied_.friction)
        world_->set_engine_wear(vehicle_id_, ps::drivetrain::EngineWear{scales.friction});
    damage_applied_ = scales;
    std::lock_guard<std::mutex> lock(damage_mutex_);
    damage_report_.applied = scales;
    damage_report_.check_engine = damage_enabled_applied_ && check_engine_lit(config_.damage->config.check_engine, damage_applied_, damage_seized_);
}

void Session::apply_damage_controls() {
    if (!damage_seized_) return;
    // A seized engine: no ignition, no cranking, whatever the player or the drive script asks for. Not a physics write
    // (the mirror is told, like the unattended override), so the player's own ignition setting survives the repair.
    const auto hold = [this](const char* name) {
        world_->set_control(name, 0.0);
        if (channels_pushed_) note_world_override(control_channels_, channel_mirror_, name, 0.0);
    };
    hold("ignition");
    hold("starter");
}

void Session::update_damage() {
    if (!damage_) return;
    const bool thermal = vehicle_desc_.powertrain.thermal.has_value();
    bool publish = false;
    const bool enabled = damage_enabled_.load(std::memory_order_relaxed);
    if (enabled != damage_enabled_applied_) {
        damage_enabled_applied_ = enabled;
        publish = true;
    }
    if (damage_repair_pending_.exchange(false, std::memory_order_acq_rel)) {
        damage_->repair();
        publish = true;
    }
    if (thermal && enabled) {
        const ps::drivetrain::PowertrainSnapshot& pt = world_->powertrain_state(vehicle_id_);
        const ps::drivetrain::EngineThermalSnapshot& t = pt.thermal;
        DamageInputs in;
        in.engine_running = pt.engine_state == ps::drivetrain::EngineState::Running;
        in.has_thermal = t.has_thermal;
        in.coolant_c = t.coolant_c;
        in.oil_c = t.oil_c;
        in.fan_on = t.fan_on;
        if (damage_->step(world_->dt(), in)) publish = true;
    }
    if (!publish) return;
    if (thermal) apply_damage_scales(enabled ? damage_->scales() : DamageScales{});
    damage_seized_ = thermal && enabled && damage_->seized() != nullptr;
    std::lock_guard<std::mutex> lock(damage_mutex_);
    publish_damage_locked();
    ++damage_report_.revision;
}

DamageReport Session::damage_report() const {
    std::lock_guard<std::mutex> lock(damage_mutex_);
    return damage_report_;
}

void Session::request_damage_repair() {
    if (!config_.damage) return;
    {
        std::lock_guard<std::mutex> lock(damage_mutex_);
        damage_report_.state = DamageState{};
        damage_report_.seized = false;
        damage_report_.seized_part.clear();
        ++damage_report_.revision;
    }
    damage_repair_pending_.store(true, std::memory_order_release);
}

void Session::set_damage_enabled(bool enabled) {
    if (!config_.damage) return;
    damage_enabled_.store(enabled, std::memory_order_relaxed);
}

bool Session::sync_road_decks(int budget) {
    if(!config_.terrain||!config_.terrain->world_terrain) return true;
    auto& terrain=*config_.terrain->world_terrain;
    const auto focus=relocation_?ps::Vec3{relocation_->x,relocation_->y,0}:have_vehicle_?world_->get_pose(chassis_body_).position:ps::Vec3{config_.terrain->spawn_x,config_.terrain->spawn_y,0};
    const double e=focus.x+terrain.frame().e0_m(),n=focus.y+terrain.frame().n0_m();
    const double radius=config_.terrain->physics.radius_m+255;
    const double prefetch_radius=radius+kDeckPrefetchMarginM;
    if(!deck_installer_) {
        DeckInstaller::Options options;
        options.workers=kDeckBuildWorkers;
        deck_installer_=std::make_unique<DeckInstaller>(*world_,std::move(options));
    }
    // Decks in range are REQUIRED (installed in (way, start, end) order before the clock runs); decks a margin
    // further out are only built, so their shape is ready by the time the car gets there (S1, design 5.2 option B).
    std::vector<DeckCandidate> required,prefetch;
    auto all_decks=terrain.road_decks();
    // Rail bridges (RACE-028): their decks only where they clear the ground below, so none ever blocks a road.
    for(auto& rail_deck:terrain.rail_decks_near(e,n,prefetch_radius+255)) all_decks.push_back(std::move(rail_deck));
    for(const auto& deck:all_decks) {
        const DeckKey key=deck_key(*deck);
        if(deck_installer_->installed(key)) continue;
        const double dx=std::max({deck->min_easting-e,e-deck->max_easting,0.0});
        const double dy=std::max({deck->min_northing-n,n-deck->max_northing,0.0});
        const double d2=dx*dx+dy*dy;
        if(d2>(config_.legacy_deck_install?radius:prefetch_radius)*(config_.legacy_deck_install?radius:prefetch_radius)) continue;
        DeckCandidate c;
        c.key=key;c.deck=deck;
        c.surface=surface_table_->id_for(deck->land_class==g2m::LandClass::PavedRoad?config_.terrain->physics.road_surfaces.paved:config_.terrain->physics.road_surfaces.unpaved);
        c.x=deck->mesh.origin[0]-terrain.frame().e0_m();
        c.y=deck->mesh.origin[1]-terrain.frame().n0_m();
        (d2<=radius*radius?required:prefetch).push_back(std::move(c));
    }
    const auto by_key=[](const DeckCandidate& a,const DeckCandidate& b){return a.key<b.key;};
    std::stable_sort(required.begin(),required.end(),by_key);
    std::stable_sort(prefetch.begin(),prefetch.end(),by_key);
    if(config_.legacy_deck_install) // reference path: the old pacing was one deck per attempt, built on this thread
        return deck_installer_->update_legacy(*world_,required,budget>0?1:0);
    if(budget<=0) { // start-up / relocation: block until every deck in range is installed
        (void)deck_installer_->update(*world_,{},prefetch,0);
        deck_installer_->wait_until_installed(*world_,required);
        return true;
    }
    return deck_installer_->update(*world_,required,prefetch,kDeckInstallBudget);
}

std::vector<Session::TickSpike> Session::drain_tick_spikes(std::uint64_t* overflow) {
    std::vector<TickSpike> out;
    std::lock_guard<std::mutex> lock(spike_mutex_);
    out.swap(spikes_);
    spikes_.reserve(kTickSpikeCapacity);
    if (overflow != nullptr) *overflow = spike_overflow_;
    spike_overflow_ = 0;
    return out;
}

std::string Session::format_tick_spike(const TickSpike& s) {
    const char* kind = s.kind == TickSpikeKind::Frozen ? "frozen" : s.kind == TickSpikeKind::Relocation ? "relocation"
                                                                                                         : "stepped";
    char buf[1024];
    std::snprintf(buf, sizeof(buf),
                  "tick=%llu wall_s=%.3f kind=%s gap_ms=%.2f prev_total_ms=%.2f total_ms=%.2f take_ms=%.2f "
                  "gate_update_ms=%.2f gate_interest_ms=%.2f controls_ms=%.2f step_ms=%.2f post_ms=%.2f "
                  "pos=(%.1f,%.1f) speed_kmh=%.1f resident_tiles=%llu "
                  "prefetch_enqueued=%llu prefetch_installed=%llu prefetch_late_sync=%llu prefetch_late_wait=%llu prefetch_late_wait_ns_total=%llu prefetch_late_wait_ns_max=%llu prefetch_stale_inputs=%llu prefetch_cancelled=%llu prefetch_skipped_suppression=%llu",
                  static_cast<unsigned long long>(s.tick), s.wall_s, kind, s.gap_ms, s.prev_total_ms, s.total_ms,
                  s.take_relocate_ms, s.gate_update_ms, s.gate_interest_ms, s.controls_ms, s.step_ms, s.post_ms, s.x,
                  s.y, s.speed_mps * 3.6, static_cast<unsigned long long>(s.resident_tiles),
                  static_cast<unsigned long long>(s.prefetch.enqueued),
                  static_cast<unsigned long long>(s.prefetch.installed),
                  static_cast<unsigned long long>(s.prefetch.late_sync),
                  static_cast<unsigned long long>(s.prefetch.late_wait),
                  static_cast<unsigned long long>(s.prefetch.late_wait_ns_total),
                  static_cast<unsigned long long>(s.prefetch.late_wait_ns_max),
                  static_cast<unsigned long long>(s.prefetch.stale_inputs),
                  static_cast<unsigned long long>(s.prefetch.cancelled),
                  static_cast<unsigned long long>(s.prefetch.skipped_suppression));
    return std::string(buf);
}

void Session::apply_live_controls() {
    // Copies this session's own control_channels_ into ps::World right
    // before the tick (session.h's set_control doc comment explains why this
    // hand-off has to happen on the stepping thread).
    // push_channels also records what it pushed, so adopt_physics_channel_writes can tell a channel the PHYSICS wrote
    // during the step (a drive-mode change writes the mode's TC / LC defaults) from one it was given.
    push_channels(control_channels_, channel_mirror_, [this](const std::string& name, double v) { world_->set_control(name, v); });
    channels_pushed_ = true;
    if (vehicle_control_.load(std::memory_order_relaxed) != VehicleControl::Unattended || !have_vehicle_) return;
    // Unattended (R2.2 R9): the driving channels come from the policy, not
    // from the player's input (rg/player_mode.h's unattended_controls).
    const ps::Vec3 v = world_->get_motion(chassis_body_).linear;
    const UnattendedControls u = unattended_controls(v.length());
    // The policy's values are not physics writes: tell the mirror what the World holds going into the step.
    const auto override_channel = [this](const char* name, double value) {
        world_->set_control(name, value);
        note_world_override(control_channels_, channel_mirror_, name, value);
    };
    override_channel("steer", u.steer);
    override_channel("throttle", u.throttle);
    override_channel("brake", u.brake);
    override_channel("handbrake", u.handbrake);
    override_channel("clutch", u.clutch);
    override_channel("starter", u.starter);
    // A hybrid ignores `ignition`; its combustion engine only stops when the car is not "ready" (rg/player_mode.h).
    if (world_->powertrain_state(vehicle_id_).hybrid_fitted) override_channel("electric.ready", u.electric_ready);
}

void Session::adopt_physics_channel_writes() {
    if (!channels_pushed_) return; // the drive script / relocation path pushes nothing
    channels_pushed_ = false;
    adopt_world_channel_writes(control_channels_, channel_mirror_, [this](const std::string& name) { return world_->get_control(name); });
}

void Session::throw_if_cancelled() const {
    if (have_vehicle_) return; // cancellation is a start-up seam only
    if (config_.startup && config_.startup->cancel.load(std::memory_order_relaxed)) throw SessionCancelled();
}

void Session::set_engine_audio_publisher(EngineAudioPublisher publisher) {
    std::lock_guard<std::mutex> lock(engine_audio_mutex_);
    engine_audio_publisher_ = std::move(publisher);
}
void Session::update_soil_source() {
    if (!soil_source_ || !have_vehicle_) return;
    soil_source_->set_reference_z(world_->get_pose(chassis_body_).position.z);
    // The water of each soft class from the environment's surface condition (no weather: the source keeps field capacity, wetness 1).
    const ps::environment::EnvironmentSnapshot* e = weather_installed_ ? world_->environment_snapshot() : nullptr;
    if (e == nullptr || !e->has_surfaces) return;
    for (const ps::SurfaceId id : soil_soft_ids_)
        if (static_cast<std::int32_t>(id) < e->surface_count && e->surfaces[id].has_state) soil_source_->set_moisture(id, e->surfaces[id].soil_moisture);
}

void Session::post_step(bool from_loop) {
    if (from_loop) {
        auto& frame = snapshot_buffer_.write_slot();
        frame = capture_frame_snapshot();
        {
            std::lock_guard<std::mutex> lock(engine_audio_mutex_);
            if(engine_audio_publisher_ && !frame.powertrain.engines.empty())
                engine_audio_publisher_(frame.powertrain.engines.front(), frame.sim_time);
        }
        pose_history_scratch_[0] = frame.chassis_pose; // before publish(): the slot belongs to readers afterwards
        if (trailer_rig_ && pose_history_scratch_.size() > 1) {
            pose_history_scratch_[1] = frame.trailer.present ? frame.trailer.pose : frame.chassis_pose;
            const std::uint64_t teleports = trailer_rig_->teleports();
            pose_history_teleport_[1] = teleports != trailer_teleports_seen_ ? 1 : 0;
            trailer_teleports_seen_ = teleports;
        }
        const std::uint64_t published_tick = frame.tick;
        snapshot_buffer_.publish();
        // Tyre smoke S2: one tick on this (sim) thread, reading the just-published frame. The renderer only uploads the
        // finished grids (tyre_smoke_grid_view), so a smoke tick can never delay or tear a physics snapshot.
        if (have_vehicle_) update_tyre_smoke(frame);
        // Nominal-clock pose history (session.h sample_render_poses). Only on the
        // real-time loop thread: tick_nominal_time() is meaningless for a plain
        // try_step() call from a test.
        if (loop_.running()) {
            const std::uint64_t relocations = status_.relocations.load(std::memory_order_relaxed);
            pose_history_teleport_[0] = relocations != pose_history_relocations_ ? 1 : 0;
            if (pose_history_teleport_.size() > 1 && relocations != pose_history_relocations_) pose_history_teleport_[1] = 1;
            pose_history_relocations_ = relocations;
            pose_history_.push(loop_.tick_nominal_time(), published_tick, loop_.tick_clock_break(), pose_history_scratch_, pose_history_teleport_);
        }
    }
    if (!terrain_) return;

    Terrain& t = *terrain_;
    if (have_vehicle_) {
        const ps::Vec3 p = world_->get_pose(chassis_body_).position;
        if (t.fall_detector.update(t.source.get(), p) &&
            t.fall_detector.last_terrain_height() < kHoleHeightThreshold) {
            status_.falls.fetch_add(1, std::memory_order_relaxed);
            const std::string report = t.fall_detector.format_report(vehicle_desc_.name, *world_, vehicle_id_,
                                                                     chassis_body_, t.source.get(), surface_table_.get());
            std::fprintf(stderr, "%s\n", report.c_str());
        }
    }
    if (have_vehicle_) {
        // Floor catch (RACE-18): the FallDetector above cannot judge a drop over a NoData hole (its terrain height is
        // FLT_MAX there, filtered by kHoleHeightThreshold), so a car that left the data fell for ever. This guard
        // needs no terrain height: no wheel contact for a while and far below the last grounded z -> relocate to
        // the pose it had a moment before it last touched ground (the recovery path: zero velocity, upright).
        const ps::Pose cp = world_->get_pose(chassis_body_);
        bool contact = false;
        const std::size_t wheels = world_->vehicle_wheel_count(vehicle_id_);
        for (std::size_t w = 0; w < wheels && !contact; ++w) contact = world_->wheel_state(vehicle_id_, w).load > 0.0;
        if (!relocation_ && !relocate_pending_.load(std::memory_order_acquire)) {
            const auto pick = t.floor_catch.update(world_->sim_time(), cp.position.x, cp.position.y, cp.position.z,
                                                   flip_upright_yaw(cp.orientation), contact,
                                                   world_->get_motion(chassis_body_).linear.length());
            if (pick) {
                status_.floor_catches.fetch_add(1, std::memory_order_relaxed);
                std::fprintf(stderr,
                             "RG_FLOOR_CATCH reason=%s tick=%llu sim_time=%.2f chassis=(%.1f, %.1f, %.1f) last_grounded_z=%.1f -> relocate to (%.1f, %.1f) yaw=%.1f deg\n",
                             floor_catch_reason_name(pick->reason), static_cast<unsigned long long>(world_->tick()),
                             world_->sim_time(), cp.position.x, cp.position.y,
                             cp.position.z, t.floor_catch.last_grounded_z(), pick->x, pick->y, pick->yaw_rad * 57.29577951308232);
                request_relocate(pick->x, pick->y, pick->yaw_rad);
            }
        }
    }
    status_.fill_misses.store(t.source->fill_miss_count(), std::memory_order_relaxed);
    status_.nodata_fills.store(t.source->nodata_fill_count(), std::memory_order_relaxed);
    status_.resident_tiles.store(world_->terrain_resident_tile_count(), std::memory_order_relaxed);
    status_.starved_tiles.store(world_->terrain_starved_tile_count(), std::memory_order_relaxed);
    status_.relief_overflow.store(world_->terrain_relief_overflow_count(), std::memory_order_relaxed);
    const auto prefetch = world_->terrain_prefetch_stats();
    status_.prefetch_enqueued.store(prefetch.enqueued, std::memory_order_relaxed);
    status_.prefetch_installed.store(prefetch.installed, std::memory_order_relaxed);
    status_.prefetch_late_sync.store(prefetch.late_sync, std::memory_order_relaxed);
    status_.prefetch_late_wait.store(prefetch.late_wait, std::memory_order_relaxed);
    status_.prefetch_late_wait_ns_total.store(prefetch.late_wait_ns_total, std::memory_order_relaxed);
    status_.prefetch_late_wait_ns_max.store(prefetch.late_wait_ns_max, std::memory_order_relaxed);
    status_.prefetch_stale_inputs.store(prefetch.stale_inputs, std::memory_order_relaxed);
    status_.prefetch_cancelled.store(prefetch.cancelled, std::memory_order_relaxed);
    status_.prefetch_skipped_suppression.store(prefetch.skipped_suppression, std::memory_order_relaxed);
}

void Session::step_blocking(const char* what) {
    const Clock::time_point t0 = Clock::now();
    const double timeout_ms = terrain_ ? terrain_->config.physics.startup_timeout_s * 1000.0 : 0.0;
    while (!step_once(false)) {
        throw_if_cancelled();
        if (ms_since(t0) > timeout_ms) {
            throw std::runtime_error(std::string("Session: ") + what + ": terrain gate stayed frozen for " +
                                     std::to_string(timeout_ms / 1000.0) + " s (missing " +
                                     std::to_string(status_.missing_required.load()) + ", failed " +
                                     std::to_string(status_.failed.load()) + ")");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void Session::step() {
    if (terrain_) {
        step_blocking("step");
    } else {
        step_once(false);
    }
}

bool Session::try_step() { return step_once(true); }

void Session::start() {
    loop_started_ = Clock::now();
    pose_history_.reset(pose_history_scratch_.size()); // [0] the chassis, [1] the trailer when a rig exists; before the loop thread exists
    pose_history_relocations_ = status_.relocations.load(std::memory_order_relaxed);
    have_last_attempt_ = false;
    spikes_.reserve(kTickSpikeCapacity);
    // Diagnostics: RG_WORLD_CSV=<path> records ps::World's per-tick telemetry
    // (incl. every pipeline stage's stage.<name>.ms) for the whole session.
    if (const std::string csv = env_or_empty("RG_WORLD_CSV"); !csv.empty()) {
        world_->telemetry().start_csv(csv);
        // stdout, not stderr: tools/smoke_test.ps1 redirects a headless
        // Godot run's stderr with a plain `2>`, and Windows PowerShell 5.1
        // wraps every line a native process writes to stderr in a
        // NativeCommandError record when captured that way - this line
        // would otherwise show up as a spurious "Godot printed error
        // line(s)" smoke failure whenever RG_WORLD_CSV is set.
        std::printf("rg::Session: RG_WORLD_CSV -> %s\n", csv.c_str());
        std::fflush(stdout);
    }
    loop_.start([this] {
        // Paused: report "held back" - the loop resyncs its deadline, so
        // resuming never bursts (set_paused()).
        if (paused_.load(std::memory_order_relaxed)) return false;
        return step_once(true);
    });
}

void Session::stop() { loop_.stop(); }

void Session::set_drive_script(DriveScript script) {
    if (running()) throw std::logic_error("Session::set_drive_script while running");
    script.rewind();
    drive_script_ = std::move(script);
}

void Session::clear_drive_script() {
    if (running()) throw std::logic_error("Session::clear_drive_script while running");
    drive_script_.reset();
}

StreamingStatus Session::streaming_status() const {
    StreamingStatus s;
    s.terrain_mode = terrain_ != nullptr;
    s.ready = status_.ready.load(std::memory_order_relaxed);
    s.frozen = status_.frozen.load(std::memory_order_relaxed);
    s.missing_required = status_.missing_required.load(std::memory_order_relaxed);
    s.inflight = status_.inflight.load(std::memory_order_relaxed);
    s.resident_l0 = status_.resident_l0.load(std::memory_order_relaxed);
    s.failed = status_.failed.load(std::memory_order_relaxed);
    s.frozen_attempts = status_.frozen_attempts.load(std::memory_order_relaxed);
    s.freeze_count = status_.freeze_count.load(std::memory_order_relaxed);
    s.fill_misses = status_.fill_misses.load(std::memory_order_relaxed);
    s.nodata_fills = status_.nodata_fills.load(std::memory_order_relaxed);
    s.falls = status_.falls.load(std::memory_order_relaxed);
    s.floor_catches = status_.floor_catches.load(std::memory_order_relaxed);
    s.resident_tiles = status_.resident_tiles.load(std::memory_order_relaxed);
    s.starved_tiles = status_.starved_tiles.load(std::memory_order_relaxed);
    s.relief_overflow = status_.relief_overflow.load(std::memory_order_relaxed);
    s.prefetch.enqueued = status_.prefetch_enqueued.load(std::memory_order_relaxed);
    s.prefetch.installed = status_.prefetch_installed.load(std::memory_order_relaxed);
    s.prefetch.late_sync = status_.prefetch_late_sync.load(std::memory_order_relaxed);
    s.prefetch.late_wait = status_.prefetch_late_wait.load(std::memory_order_relaxed);
    s.prefetch.late_wait_ns_total = status_.prefetch_late_wait_ns_total.load(std::memory_order_relaxed);
    s.prefetch.late_wait_ns_max = status_.prefetch_late_wait_ns_max.load(std::memory_order_relaxed);
    s.prefetch.stale_inputs = status_.prefetch_stale_inputs.load(std::memory_order_relaxed);
    s.prefetch.cancelled = status_.prefetch_cancelled.load(std::memory_order_relaxed);
    s.prefetch.skipped_suppression = status_.prefetch_skipped_suppression.load(std::memory_order_relaxed);
    s.startup_ms = status_.startup_ms.load(std::memory_order_relaxed);
    s.prime_ticks = status_.prime_ticks.load(std::memory_order_relaxed);
    s.relocations = status_.relocations.load(std::memory_order_relaxed);
    s.relocate_failures = status_.relocate_failures.load(std::memory_order_relaxed);
    // Lost count first (acquire), then its id: a reader that sees a count has the id that goes with it.
    s.followed_lost = status_.followed_lost.load(std::memory_order_acquire);
    s.followed_lost_id = status_.followed_lost_id.load(std::memory_order_relaxed);
    s.followed_id = followed_id_.load(std::memory_order_relaxed);
    s.interest_points = status_.interest_points.load(std::memory_order_relaxed);
    if (terrain_) {
        s.road_surfaces = terrain_->config.physics.road_surfaces.enabled;
        if (terrain_->config.world_terrain) {
            const WorldTerrain::OsmFetchStats stats = terrain_->config.world_terrain->osm_fetch_stats();
            s.osm_ok = stats.ok;
            s.osm_fail = stats.fail;
        }
    }
    return s;
}

const g2m::ps_bridge::G2mTerrainSource* Session::terrain_source() const {
    return terrain_ ? terrain_->source.get() : nullptr;
}

std::shared_ptr<WorldTerrain> Session::world_terrain() const {
    return terrain_ ? terrain_->config.world_terrain : nullptr;
}

std::string Session::terrain_surface_name() const {
    return terrain_ ? terrain_->config.physics.terrain_surface : std::string();
}

void Session::set_control(const std::string& channel, double value) {
    const auto it = control_channels_.find(channel);
    if (it == control_channels_.end()) return; // unknown channel - see doc comment
    it->second.store(value, std::memory_order_relaxed);
}

double Session::get_control(const std::string& channel) const {
    const auto it = control_channels_.find(channel);
    return it == control_channels_.end() ? 0.0 : it->second.load(std::memory_order_relaxed);
}

FrameSnapshot Session::capture_frame_snapshot() const {
    FrameSnapshot snap;
    snap.tick = world_->tick();
    snap.sim_time = world_->sim_time();
    snap.chassis_pose = world_->get_pose(chassis_body_);
    snap.chassis_motion = world_->get_motion(chassis_body_);
    snap.powertrain = world_->powertrain_state(vehicle_id_);
    snap.energy = world_->powertrain_energy(vehicle_id_);
    {   // HUD drive power: the tick mean of the ledger, low-passed; the physics value (last substep clutch power) stays as "instant".
        snap.drive_power_instant_w = snap.powertrain.drive_power_w;
        if (drive_power_tick_ != snap.tick) {
            drive_power_tick_ = snap.tick;
            drive_power_filter_.update(snap.energy.engine_out, snap.energy.electric_out, snap.sim_time);
        }
        if (snap.powertrain.electric_fitted || !snap.powertrain.engines.empty()) snap.powertrain.drive_power_w = drive_power_filter_.filtered_w();
    }
    {   // The chassis g comes from the tick the world just published (the stepping thread is the snapshot buffer's only reader).
        const ps::WorldSnapshot& published = world_->snapshots().read();
        if (static_cast<std::size_t>(vehicle_id_.index) < published.vehicles.size())
            snap.chassis = published.vehicles[static_cast<std::size_t>(vehicle_id_.index)].chassis;
        if (static_cast<std::size_t>(vehicle_id_.index) < published.vehicles.size()) {
            const ps::VehicleSnapshot& v = published.vehicles[static_cast<std::size_t>(vehicle_id_.index)];
            snap.tyres = v.tyres;
            snap.tyre_wear_scale = v.tyre_wear_scale;
            snap.tyre_aging_scale = v.tyre_aging_scale;
            snap.tyre_visual_scale = v.tyre_visual_scale;
        }
    }
    snap.traffic.config=traffic_config_;snap.traffic.target=traffic_population_target_;snap.traffic.queued=static_cast<int>(traffic_ready_.trips.size());snap.traffic.loading=traffic_loading_;snap.traffic.message=traffic_message_;
    for(const auto& actor:traffic_actors_)snap.traffic.actors.push_back({actor.id,actor.trip.truck,world_->get_pose(actor.body),actor.speed,actor.trip.destination});
    snap.truck=truck_state_;
    // The wake sources of this tick for the tyre smoke (rg/wake_trail.h): the player's car, then the truck and the traffic sources
    // the world was given. Copied, so the render thread never reads sim state.
    snap.wakes.clear();
    {
        const auto pose=world_->get_pose(chassis_body_);
        snap.wakes.push_back(ps::aero::WakeSource{chassis_body_,pose.position,world_->get_motion(chassis_body_).linear,vehicle_desc_.aero.wake});
        snap.wakes.insert(snap.wakes.end(),published_wakes_.begin(),published_wakes_.end());
    }
    if(truck_state_.active)snap.truck.pose=world_->get_pose(truck_body_);
    if(trailer_rig_)snap.trailer=trailer_rig_->snapshot(*world_,trailer_car());
    if(walker_&&walker_->active()) {
        const WalkerState& w=walker_->state();
        WalkerSnapshot& out=snap.walker;
        out.active=true;out.feet=w.feet;out.velocity=w.velocity;out.yaw_rad=w.yaw_rad;out.grounded=w.grounded;out.blocked=w.blocked;out.hold=w.hold;
        out.can_enter=walker_can_enter_;out.enter_distance_m=walker_enter_distance_m_;
        out.car_x=walker_footprint_.cx;out.car_y=walker_footprint_.cy;out.car_half_x=walker_footprint_.half_x;out.car_half_y=walker_footprint_.half_y;
        out.car_yaw_rad=ps::math::atan2(walker_footprint_.sin_yaw,walker_footprint_.cos_yaw);
    }
    if(fpv_.active())snap.fpv=fpv_.state();
    snap.aero.environment = environment_sample_;
    snap.weather = capture_weather();
    const auto& aero=world_->vehicle_aero_telemetry(vehicle_id_);
    snap.aero.enabled=!vehicle_desc_.aero.surfaces.empty()||!vehicle_desc_.aero.fans.empty()||vehicle_desc_.aero.body.reference_area_m2>0;
    snap.aero.airspeed_m_s=aero.body_airspeed_m_s;
    snap.aero.coefficient_map_active=aero.coefficient_map_active;
    snap.aero.coefficient_map_ground_missing=aero.coefficient_map_ground_missing;
    snap.aero.coefficient_map_clamped_axes=aero.coefficient_map_clamped_axes;
    static_assert(std::tuple_size_v<decltype(snap.aero.coefficient_map_inputs)> == std::tuple_size_v<decltype(aero.coefficient_map_inputs)>,
                  "the snapshot copy of the aero map inputs must match the physics telemetry array (a 6-into-5 std::copy asserted in debug)");
    static_assert(std::tuple_size_v<decltype(snap.aero.coefficient_map_coefficients)> == std::tuple_size_v<decltype(aero.coefficient_map_coefficients)>);
    std::copy(aero.coefficient_map_inputs.begin(),aero.coefficient_map_inputs.end(),snap.aero.coefficient_map_inputs.begin());
    std::copy(aero.coefficient_map_coefficients.begin(),aero.coefficient_map_coefficients.end(),snap.aero.coefficient_map_coefficients.begin());
    snap.aero.downforce_n=aero.downforce_n;snap.aero.front_balance=aero.front_balance;
    snap.aero.fan_power_w=aero.fan_power_w;
    snap.aero.fan_energy_remaining_j=aero.fan_energy_remaining_j;
    snap.aero.force_world=aero.wrench_world.force;snap.aero.moment_world=aero.wrench_world.torque;
    const auto force_local=snap.chassis_pose.orientation.inverse().rotate(aero.wrench_world.force);
    snap.aero.side_force_n=force_local.y;
    if(vehicle_desc_.wheels.size()>1&&std::abs(aero.downforce_n)>1e-6) {
        double front=-1e30,rear=1e30;
        for(const auto& wheel:vehicle_desc_.wheels){front=std::max(front,static_cast<double>(wheel.attachment_local.x));rear=std::min(rear,static_cast<double>(wheel.attachment_local.x));}
        const double pitch=snap.chassis_pose.orientation.inverse().rotate(aero.wrench_world.torque).y;
        if(front-rear>1e-6)snap.aero.front_balance=(pitch-rear*aero.downforce_n)/((front-rear)*aero.downforce_n);
    }
    if(aero.body_airspeed_m_s>1e-9)snap.aero.drag_n=-ps::dot(force_local,aero.body_relative_airflow_local/aero.body_airspeed_m_s);
    const auto arm=snap.chassis_pose.orientation.rotate(vehicle_desc_.aero.body.position_local);
    const double undisturbed=(snap.chassis_motion.velocity_at(arm)-environment_sample_.wind_world_m_s).length_squared();
    snap.aero.wake_factor=undisturbed>1e-9?aero.body_airspeed_m_s*aero.body_airspeed_m_s/undisturbed:1;
    for(std::size_t i=0;i<vehicle_desc_.aero.surfaces.size();++i) {
        const auto& st=aero.surfaces[i];
        snap.aero.surfaces.push_back({vehicle_desc_.aero.surfaces[i].name,st.alpha_rad,st.beta_rad,st.cl,st.cd,st.clearance_m,st.ground_multiplier,st.dynamic_pressure_pa,st.wrench_world.force});
        if(vehicle_desc_.aero.surfaces[i].name=="rear_wing") { snap.aero.wing_pitch_offset_deg=st.offset_rad*180/3.141592653589793; snap.aero.wing_lift_m=st.lift_m; }
    }
    if (terrain_) {
        const auto& frame = terrain_->config.frame;
        const auto& position = snap.chassis_pose.position;
        const auto key = frame.tile_at({position.x, position.y}, 0);
        const auto forward = snap.chassis_pose.orientation.rotate(ps::Vec3::unit_x());
        const g2m::geom::PointMm point{std::llround(frame.grid_easting(position.x) * 1000.0),
                                      std::llround(frame.grid_northing(position.y) * 1000.0)};
        const bool want_road_ahead = road_ahead_wanted_.load(std::memory_order_relaxed);
        std::shared_ptr<const std::vector<g2m::RoadSegment>> best_roads;
        std::vector<std::shared_ptr<const std::vector<g2m::RoadSegment>>> road_tiles; // kept alive for the trace
        if (key) {
            if (want_road_ahead) road_tiles.reserve(9);
            // Read already-resident metadata only; no fetches or terrain locks.
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                auto neighbor = *key;
                neighbor.x += x;
                neighbor.y += y;
                const g2m::HeightTile* height = nullptr;
                std::shared_ptr<const std::vector<g2m::RoadSegment>> roads;
                terrain_->resident->find(neighbor, &height, &roads);
                if (!roads) continue;
                if (want_road_ahead) road_tiles.push_back(roads);
                const auto candidate = g2m::match_road_speed_limit(*roads, point, forward.x, forward.y);
                if (candidate.distance_mm < snap.road_speed_limit.distance_mm ||
                    (candidate.distance_mm == snap.road_speed_limit.distance_mm && candidate.way_id < snap.road_speed_limit.way_id)) {
                    snap.road_speed_limit = candidate;
                    best_roads = roads;
                }
            }
            // The matched way's highway tier (looked up once per way, not per tick).
            if (snap.road_speed_limit.way_id != 0 && best_roads) {
                if (snap.road_speed_limit.way_id != road_rank_way_) {
                    road_rank_way_ = snap.road_speed_limit.way_id;
                    road_rank_value_ = -1;
                    for (const auto& seg : *best_roads) if (seg.way_id == road_rank_way_) { road_rank_value_ = seg.rank; break; }
                }
                snap.road_highway_rank = road_rank_value_;
            }
        }
        // Road ahead for the cinematic camera: re-traced every 12th tick
        // (~20 Hz), the cached polyline copied into the ticks in between.
        if (!want_road_ahead) {
            road_ahead_cache_valid_ = false;
            road_ahead_cache_.clear();
        } else {
            if (!road_ahead_cache_valid_ || snap.tick >= road_ahead_tick_ + 12 || snap.tick < road_ahead_tick_) {
                std::vector<std::span<const g2m::RoadSegment>> spans;
                spans.reserve(road_tiles.size());
                for (const auto& t : road_tiles) spans.emplace_back(t->data(), t->size());
                RoadAheadParams params;
                if (!trace_road_ahead(spans, frame.grid_easting(position.x), frame.grid_northing(position.y), forward.x,
                                      forward.y, position.x, position.y, params, road_ahead_cache_)) {
                    road_ahead_cache_.clear();
                }
                road_ahead_tick_ = snap.tick;
                road_ahead_cache_valid_ = true;
            }
            snap.road_ahead = road_ahead_cache_;
        }
    } else {
        road_ahead_cache_valid_ = false;
    }

    const std::size_t wheel_count = world_->vehicle_wheel_count(vehicle_id_);
    snap.wheels.reserve(wheel_count);
    for (std::size_t i = 0; i < wheel_count; ++i) {
        WheelSnapshot ws;
        ws.name = world_->wheel_name(vehicle_id_, i);
        ws.state = world_->wheel_state(vehicle_id_, i);
        ws.telemetry = world_->wheel_telemetry(vehicle_id_, i);
        snap.wheels.push_back(std::move(ws));
    }
    return snap;
}

std::unique_ptr<Session> make_session(const SessionConfig& config, std::string* error, SessionFailure* failure) {
    SessionFailure why = SessionFailure::Error;
    std::string text;
    try {
        auto session = std::make_unique<Session>(config);
        if (failure != nullptr) *failure = SessionFailure::None;
        if (error != nullptr) error->clear();
        return session;
    } catch (const SessionCancelled& e) {
        why = SessionFailure::Cancelled;
        text = e.what();
    } catch (const std::exception& e) {
        text = e.what();
    } catch (...) {
        text = "Session: constructor threw a non-std exception";
    }
    if (failure != nullptr) *failure = why;
    if (error != nullptr) *error = std::move(text);
    return nullptr;
}

} // namespace rg

namespace rg {
void Session::request_npc_truck(bool enabled,double speed_kph) {
 if(std::isfinite(speed_kph))truck_target_.store(std::clamp(speed_kph,10.,90.)/3.6);
 truck_request_.store(enabled?1:-1);
}
void Session::update_npc_truck() {
 const int request=truck_request_.exchange(0);
 if(request) {
  if(truck_state_.active){world_->destroy_body(truck_body_);truck_state_.active=false;}
  world_->set_aero_wakes({});published_wakes_.clear();truck_cancel_.store(true);truck_state_.message="Truck removed";
  if(request>0) {
   if(truck_worker_.joinable()&&!truck_done_.load()){truck_request_.store(request);return;}
   if(truck_worker_.joinable())truck_worker_.join();
   truck_cancel_.store(false);truck_done_.store(false);truck_state_.loading=true;truck_state_.message="Truck: preparing lane route";
   const auto car=world_->get_pose(chassis_body_);auto terrain=config_.terrain?config_.terrain->world_terrain:nullptr;const double speed=truck_target_.load();
   truck_worker_=std::thread([this,terrain,car,speed]{
    TruckRoute route;
    try{route=build_truck_route(terrain,car,speed,truck_cancel_);}catch(const std::exception& e){route.message=std::string("Truck route error: ")+e.what();}
    {std::lock_guard<std::mutex> lock(truck_mutex_);truck_pending_=std::move(route);}truck_done_.store(true);
   });
  } else truck_state_.loading=false;
 }
 if(truck_state_.loading&&truck_done_.load()) {
  if(truck_worker_.joinable())truck_worker_.join();
  {std::lock_guard<std::mutex> lock(truck_mutex_);truck_route_=std::move(truck_pending_);}
  truck_state_.loading=false;truck_state_.message=truck_route_.message;
  if(!truck_route_.points.empty()&&!truck_cancel_.load()) {
   const auto car=world_->get_pose(chassis_body_);const auto heading=car.orientation.rotate(ps::Vec3::unit_x());
   auto closest=truck_route_.points.begin();double distance=1e30;
   for(auto it=truck_route_.points.begin();it!=truck_route_.points.end();++it) {
    if(std::cos(it->yaw)*heading.x+std::sin(it->yaw)*heading.y<.5)continue;
    const auto delta=it->ground-car.position;const double score=delta.x*delta.x+delta.y*delta.y;
    if(score<distance){distance=score;closest=it;}
   }
   auto first=std::lower_bound(closest,truck_route_.points.end(),closest->station+45,[](const auto& p,double s){return p.station<s;});
   if(distance>900||first==truck_route_.points.end()||truck_route_.points.back().station-first->station<20) {
    truck_state_.message="Truck: route no longer ahead; press T again";return;
   }
   truck_route_.points.erase(truck_route_.points.begin(),first);
   const double start=truck_route_.points.front().station;for(auto& point:truck_route_.points)point.station-=start;
   const auto& p=truck_route_.points.front();ps::BodyDesc body;body.motion=ps::BodyMotionType::Kinematic;body.shape=ps::BoxShape{{6.5,1.25,1.8}};
   body.gravity_enabled=false;body.pose.position=p.ground+ps::Vec3{0,0,2.2};body.pose.orientation=ps::Quat::from_axis_angle(ps::Vec3::unit_z(),p.yaw)*ps::Quat::from_axis_angle(ps::Vec3::unit_y(),-std::atan(p.grade));
   truck_body_=world_->create_body(body);truck_state_.active=true;truck_station_=0;truck_speed_=std::min(truck_target_.load(),p.speed_m_s);
  }
 }
 if(!truck_state_.active)return;
 const auto car=world_->get_pose(chassis_body_);auto pose=world_->get_pose(truck_body_);
 const auto forward=pose.orientation.rotate(ps::Vec3::unit_x());const auto relative=car.position-pose.position;
 const double dt=1/config_.tick_rate_hz,end=truck_route_.points.back().station;
 auto upper=std::upper_bound(truck_route_.points.begin(),truck_route_.points.end(),truck_station_,[](double s,const auto& p){return s<p.station;});
 const auto& current=*(upper==truck_route_.points.end()?upper-1:upper);
 double target=std::min(truck_target_.load(),current.speed_m_s);
 target=std::min(target,std::sqrt(std::max(0.,2*2.5*(end-truck_station_-5))));
 // Remain within the player's terrain residency - unless the camera follows the truck (then its own interest point keeps its terrain resident).
 // On foot (R9c) the walker's own terrain counts as the player's residency too.
 const double nearest=walker_&&walker_->active()?std::min(relative.length(),(walker_->state().feet-pose.position).length()):relative.length();
 if(nearest>200&&followed_id_.load(std::memory_order_relaxed)!=kNpcTruckVehicleId)target=0;
 const double gap=ps::dot(relative,forward),lateral=std::abs(relative.x*forward.y-relative.y*forward.x);
 if(gap>0&&gap<35&&lateral<2.8)target=std::min(target,std::max(0.,(gap-12)*.7));
 truck_speed_+=std::clamp(target-truck_speed_,-4*dt,1.5*dt);
 const double next_station=std::min(end,truck_station_+truck_speed_*dt);
 auto next=std::lower_bound(truck_route_.points.begin(),truck_route_.points.end(),next_station,[](const auto& p,double s){return p.station<s;});
 if(next==truck_route_.points.end())next=truck_route_.points.end()-1;
 auto prev=next==truck_route_.points.begin()?next:next-1;
 const double span=next->station-prev->station,t=span>1e-9?(next_station-prev->station)/span:0;
 const auto ground=prev->ground+(next->ground-prev->ground)*t;
 const double yaw=prev->yaw+std::remainder(next->yaw-prev->yaw,2*3.141592653589793)*t,grade=prev->grade+(next->grade-prev->grade)*t;
 ps::Motion motion;motion.linear=(ground+ps::Vec3{0,0,2.2}-pose.position)/dt;
 const auto target_rotation=ps::Quat::from_axis_angle(ps::Vec3::unit_z(),yaw)*ps::Quat::from_axis_angle(ps::Vec3::unit_y(),-std::atan(grade));
 auto delta_rotation=(target_rotation*pose.orientation.inverse()).normalized();
 ps::Vec3 axis{delta_rotation.x,delta_rotation.y,delta_rotation.z};
 if(delta_rotation.w<0){axis=-axis;delta_rotation.w=-delta_rotation.w;}
 const double sine=axis.length();
 if(sine>1e-12)motion.angular=axis*(2*std::atan2(sine,delta_rotation.w)/(sine*dt));
 world_->backend().set_motion(truck_body_,motion);
 published_wakes_.assign(1,ps::aero::WakeSource{truck_body_,pose.position,motion.linear,{60,2,.15,.45,.2}});
 world_->set_aero_wakes(published_wakes_);
 truck_station_=next_station;truck_state_.speed_m_s=truck_speed_;
}
}

namespace rg {

// ---------------------------------------------------------------------------
// On foot (R9c)
// ---------------------------------------------------------------------------

namespace {
// Chassis-local driver's door position along the car (the spawn spot's x).
constexpr double kDriverDoorX = 0.3;
// Clearance between the car footprint and a spawned walker's capsule.
constexpr double kSpawnClearanceM = 0.25;
// How far above the chassis origin the car's roof is taken to be, and how far
// below its origin the footprint prism starts (the walker is blocked while its
// capsule overlaps the prism vertically).
constexpr double kRoofAboveChassisM = 0.85;
constexpr double kPrismBelowChassisM = 1.0;
constexpr double kFootprintMarginM = 0.05;
} // namespace

OrientedRect Session::own_car_footprint() const {
    const ps::Pose pose = world_->get_pose(chassis_body_);
    const ps::Vec3 forward = pose.orientation.rotate(ps::Vec3::unit_x());
    return vehicle_footprint(pose.position, forward, config_.chassis_half_extents.x, config_.chassis_half_extents.y,
                             walker_wheels_, kFootprintMarginM, pose.position.z - kPrismBelowChassisM,
                             pose.position.z + kRoofAboveChassisM);
}

ps::Vec3 Session::traffic_anchor() const {
    if (walker_ && walker_->active()) return walker_->state().feet;
    if (fpv_.active()) return fpv_.state().position;
    return world_->get_pose(chassis_body_).position;
}

void Session::request_walker_spawn() { walker_request_.store(1, std::memory_order_release); }
void Session::request_walker_enter() { walker_request_.store(2, std::memory_order_release); }
void Session::request_walker_despawn() { walker_request_.store(3, std::memory_order_release); }

void Session::set_walker_input(const WalkerInput& input) {
    std::lock_guard<std::mutex> lock(walker_input_mutex_);
    walker_input_ = input;
    walker_input_.jump = false; // jumps travel through request_walker_jump
}

Session::WalkerCounters Session::walker_counters() const {
    WalkerCounters c;
    c.spawned = walker_spawned_.load(std::memory_order_acquire);
    c.entered = walker_entered_.load(std::memory_order_acquire);
    c.enter_refused = walker_enter_refused_.load(std::memory_order_acquire);
    c.despawned = walker_despawned_.load(std::memory_order_acquire);
    c.spawn_failed = walker_spawn_failed_.load(std::memory_order_acquire);
    return c;
}

void Session::spawn_walker() {
    if (!have_vehicle_) {
        walker_spawn_failed_.fetch_add(1, std::memory_order_release);
        return;
    }
    if (!walker_) walker_ = std::make_unique<WalkerController>(*world_, config_.walker);
    const ps::Pose chassis = world_->get_pose(chassis_body_);
    // A car with a collision hull is a real obstacle the walker can stand on: the queries see it and the footprint
    // prism is not used (it stays the spawn-spot and enter-range outline). A thin-box car is replaced by the prism.
    const bool hull = !config_.chassis_collision_path.empty();
    walker_->set_ignored_bodies(hull ? std::vector<ps::BodyId>{} : std::vector<ps::BodyId>{chassis_body_});
    walker_footprint_ = own_car_footprint();
    walker_->set_obstacles(std::span<const OrientedRect>(&walker_footprint_, hull ? 0 : 1));

    const ps::Vec3 forward = chassis.orientation.rotate(ps::Vec3::unit_x());
    const double yaw = ps::math::atan2(forward.y, forward.x);
    const WalkerController& probe_walker = *walker_;
    const SpawnProbe probe = [&](double x, double y) {
        return probe_walker.probe_standing(x, y, chassis.position.z, 2.0, 4.0);
    };
    const SpawnSpot spot = select_spawn_spot(walker_footprint_, chassis.position, yaw, config_.walker.radius_m,
                                             kDriverDoorX, kSpawnClearanceM, walker_footprint_.z_max + 0.1, probe);
    walker_->spawn(spot.feet, spot.yaw_rad);
    // The walker resolves its contacts with a hull car itself; its kinematic body (infinite mass) must not also shove
    // the parked car through Jolt contacts. World::destroy_body drops the pair when the walker despawns.
    if (hull) world_->set_disabled_collision_pairs({{walker_->body(), chassis_body_}});
    walker_enter_distance_m_ = distance_to_rect(walker_footprint_, spot.feet.x, spot.feet.y);
    walker_can_enter_ = within_enter_range(walker_footprint_, spot.feet, config_.walker.enter_range_m,
                                           config_.walker.enter_max_dz_m);
    walker_active_.store(true, std::memory_order_release);
    walker_spawned_.fetch_add(1, std::memory_order_release);
}

void Session::remove_walker() {
    if (!walker_ || !walker_->active()) return;
    walker_->despawn();
    walker_active_.store(false, std::memory_order_release);
    walker_can_enter_ = false;
}

// ---- towing (rg/trailer.h) -------------------------------------------------------------------------------------------

TrailerRig::Car Session::trailer_car() const { return TrailerRig::Car{vehicle_id_, chassis_body_, &vehicle_desc_}; }

void Session::request_trailer_spawn(const std::string& kind, const std::string& load, bool coupled) {
    if (!config_.trailer) return;
    TrailerCommand c;
    c.kind = TrailerCommand::Kind::Spawn;
    c.trailer_kind = kind;
    c.load = load;
    c.coupled = coupled;
    {
        std::lock_guard<std::mutex> lock(trailer_mutex_);
        trailer_commands_.push_back(std::move(c));
    }
    trailer_pending_.store(true, std::memory_order_release);
}

#define RG_TRAILER_SIMPLE_REQUEST(NAME, KIND)                                \
    void Session::NAME() {                                                   \
        if (!config_.trailer) return;                                        \
        TrailerCommand c;                                                    \
        c.kind = TrailerCommand::Kind::KIND;                                 \
        {                                                                    \
            std::lock_guard<std::mutex> lock(trailer_mutex_);                \
            trailer_commands_.push_back(std::move(c));                       \
        }                                                                    \
        trailer_pending_.store(true, std::memory_order_release);             \
    }
RG_TRAILER_SIMPLE_REQUEST(request_trailer_attach, Attach)
RG_TRAILER_SIMPLE_REQUEST(request_trailer_detach, Detach)
RG_TRAILER_SIMPLE_REQUEST(request_trailer_remove, Remove)
RG_TRAILER_SIMPLE_REQUEST(request_trailer_recover, Recover)
#undef RG_TRAILER_SIMPLE_REQUEST

void Session::process_trailer_requests() {
    if (!trailer_rig_ || !have_vehicle_) return;
    if (!trailer_pending_.exchange(false, std::memory_order_acq_rel)) return;
    std::vector<TrailerCommand> commands;
    {
        std::lock_guard<std::mutex> lock(trailer_mutex_);
        commands.swap(trailer_commands_);
    }
    const TrailerRig::Car car = trailer_car();
    for (const TrailerCommand& c : commands) {
        TrailerResult r;
        switch (c.kind) {
            case TrailerCommand::Kind::Spawn: r = trailer_rig_->spawn(*world_, car, c.trailer_kind, c.load, c.coupled); break;
            case TrailerCommand::Kind::Attach: r = trailer_rig_->attach(*world_, car); break;
            case TrailerCommand::Kind::Detach: r = trailer_rig_->detach(*world_, car); break;
            case TrailerCommand::Kind::Remove: r = trailer_rig_->remove(*world_); break;
            case TrailerCommand::Kind::Recover: r = trailer_rig_->recover(*world_, car); break;
        }
        if (!r.message.empty()) std::fprintf(stderr, "RG_TRAILER %s: %s\n", r.ok ? "ok" : "refused", r.message.c_str());
    }
}

void Session::process_walker_request() {
    const int request = walker_request_.exchange(0, std::memory_order_acq_rel);
    if (request == 0) return;
    const bool active = walker_ && walker_->active();
    switch (request) {
        case 1:
            if (!active) spawn_walker();
            break;
        case 2:
            if (!active) break;
            if (within_enter_range(walker_footprint_, walker_->state().feet, config_.walker.enter_range_m,
                                   config_.walker.enter_max_dz_m)) {
                remove_walker();
                walker_entered_.fetch_add(1, std::memory_order_release);
            } else {
                walker_enter_refused_.fetch_add(1, std::memory_order_release);
            }
            break;
        case 3:
            if (active) {
                remove_walker();
                walker_despawned_.fetch_add(1, std::memory_order_release);
            }
            break;
        default: break;
    }
}

// ---------------------------------------------------------------------------
// FPV drone (rg/fpv_drone.h)
// ---------------------------------------------------------------------------

void Session::set_fpv_input(const FpvDroneInput& input) {
    std::lock_guard<std::mutex> lock(fpv_input_mutex_);
    fpv_input_ = input;
}

Session::FpvCounters Session::fpv_counters() const {
    FpvCounters c;
    c.spawned = fpv_spawned_.load(std::memory_order_acquire);
    c.despawned = fpv_despawned_.load(std::memory_order_acquire);
    c.spawn_failed = fpv_spawn_failed_.load(std::memory_order_acquire);
    return c;
}

void Session::process_fpv_request() {
    const int request = fpv_request_.exchange(0, std::memory_order_acq_rel);
    if (request == 0) return;
    switch (request) {
        case 1: {
            if (fpv_.active()) break;
            if (!have_vehicle_) {
                fpv_spawn_failed_.fetch_add(1, std::memory_order_release);
                break;
            }
            const ps::Pose pose = world_->get_pose(chassis_body_);
            const ps::Vec3 fwd = pose.orientation.rotate(ps::Vec3::unit_x());
            const double yaw = ps::math::atan2(fwd.y, fwd.x);
            fpv_ = FpvDrone(config_.fpv_drone);
            fpv_.spawn(pose.position + ps::Vec3{0.0, 0.0, config_.fpv_drone.spawn_height_above_car_m}, yaw);
            fpv_active_.store(true, std::memory_order_release);
            fpv_spawned_.fetch_add(1, std::memory_order_release);
            break;
        }
        case 3:
            if (fpv_.active()) {
                fpv_.despawn();
                fpv_active_.store(false, std::memory_order_release);
                fpv_despawned_.fetch_add(1, std::memory_order_release);
            }
            break;
        default: break;
    }
}

void Session::update_fpv() {
    if (!fpv_.active()) return;
    FpvDroneInput input;
    {
        std::lock_guard<std::mutex> lock(fpv_input_mutex_);
        input = fpv_input_;
    }
    // The ground below the drone: a ray straight down through the World from z_top (terrain, decks, the cars).
    const FpvGroundProbe probe = [this](double x, double y, double z_top) -> std::optional<double> {
        constexpr double kProbeDistanceM = 6000.0;
        const ps::RayCastHit hit = world_->backend().ray_cast(ps::Vec3{x, y, z_top}, ps::Vec3{0.0, 0.0, -1.0}, kProbeDistanceM);
        if (!hit.hit) return std::nullopt;
        return hit.point.z;
    };
    fpv_.step(input, 1.0 / config_.tick_rate_hz, probe);
}

void Session::update_walker() {
    if (!walker_ || !walker_->active()) return;
    WalkerInput input;
    {
        std::lock_guard<std::mutex> lock(walker_input_mutex_);
        input = walker_input_;
    }
    input.jump = walker_jump_.exchange(0, std::memory_order_relaxed) > 0;
    // The car may still be rolling to a stop (or be relocated): refresh its footprint.
    walker_footprint_ = own_car_footprint();
    walker_->set_obstacles(std::span<const OrientedRect>(&walker_footprint_, config_.chassis_collision_path.empty() ? 1 : 0));
    const WalkerState& st = walker_->step(input, 1.0 / config_.tick_rate_hz);
    walker_enter_distance_m_ = distance_to_rect(walker_footprint_, st.feet.x, st.feet.y);
    walker_can_enter_ = within_enter_range(walker_footprint_, st.feet, config_.walker.enter_range_m,
                                           config_.walker.enter_max_dz_m);
}

}

namespace rg {
std::uint64_t Session::add_test_traffic_actor(const ps::Pose& pose,double speed_mps,double route_length_m,bool stop_at_end,std::vector<TrafficJunction> junctions){
 if(loop_.running())throw std::logic_error("Session::add_test_traffic_actor: not while running");
 const ps::Vec3 forward=pose.orientation.rotate(ps::Vec3::unit_x());
 const double yaw=ps::math::atan2(forward.y,forward.x);
 TrafficTrip trip;trip.junctions=std::move(junctions);
 const auto add_point=[&](double station,double speed){TruckRoutePoint point;point.ground=pose.position+forward*station;point.yaw=yaw;point.speed_m_s=speed;point.station=station;trip.route.points.push_back(point);};
 add_point(0,speed_mps);
 if(stop_at_end){add_point(route_length_m-5.,speed_mps);add_point(route_length_m-.7,1.);add_point(route_length_m,0.);}else add_point(route_length_m,speed_mps);
 ps::BodyDesc body;body.motion=ps::BodyMotionType::Kinematic;body.gravity_enabled=false;body.shape=ps::BoxShape{{2.3,1.,.65}};
 body.pose=pose;
 const auto id=world_->create_body(body);
 traffic_actors_.push_back({traffic_next_id_++,id,std::move(trip),0,speed_mps,0});
 return traffic_actors_.back().id;
}
void Session::configure_traffic(TrafficConfig c){std::lock_guard<std::mutex> lock(traffic_mutex_);traffic_requested_=sanitize_traffic_config(c);traffic_config_changed_=true;}
void Session::set_visible_traffic(std::vector<std::uint64_t> ids){std::sort(ids.begin(),ids.end());std::lock_guard<std::mutex> lock(traffic_mutex_);traffic_visible_=std::move(ids);}
void Session::update_traffic(bool clear){
 if(clear){traffic_cancel_.store(true);for(auto& a:traffic_actors_)world_->destroy_body(a.body);traffic_actors_.clear();traffic_ready_.trips.clear();traffic_neighbor_grid_.clear();traffic_stuck_.set_active(0);traffic_loading_=false;traffic_scan_needed_=true;traffic_scan_time_=world_->sim_time()+2;return;}
 const auto car=world_->get_pose(chassis_body_);const double now=world_->sim_time(),dt=1/config_.tick_rate_hz;
 const ps::Vec3 anchor=traffic_anchor(); // the walker while on foot (R9c), else the car
 std::vector<std::uint64_t> visible;bool changed=false;
 {std::lock_guard<std::mutex> lock(traffic_mutex_);visible=traffic_visible_;changed=traffic_config_changed_;if(changed){traffic_config_=traffic_requested_;traffic_config_changed_=false;}}
 if(changed){
  traffic_cancel_.store(true);traffic_ready_.trips.clear();traffic_loading_=false;traffic_population_target_=std::min(traffic_population_target_,traffic_config_.max_vehicles);traffic_scan_needed_=true;traffic_scan_time_=now;

 }
 if(traffic_worker_.joinable()&&traffic_done_.load()){
  traffic_worker_.join();TrafficPlan plan;{std::lock_guard<std::mutex> lock(traffic_mutex_);plan=std::move(traffic_pending_);}
  traffic_loading_=false;
  if(!traffic_cancel_.load()){
   traffic_message_=plan.message;
   // A busy/unloaded geometry cache is not an instruction to erase the population.
   if(plan.road_length_m>0)traffic_population_target_=std::min(traffic_config_.max_vehicles,static_cast<int>(std::ceil(plan.road_length_m*traffic_config_.density_per_km/1000)));
   if(plan.road_length_m==0)traffic_scan_needed_=true;
   traffic_ready_=std::move(plan);
  }
 }
 for(int attempts=0,born=0;attempts<8&&born<4&&!traffic_ready_.trips.empty()&&static_cast<int>(traffic_actors_.size())<traffic_population_target_;++attempts){
    auto trip=std::move(traffic_ready_.trips.back());traffic_ready_.trips.pop_back();
    auto ground=trip.route.points.front().ground;const double distance=std::hypot(ground.x-anchor.x,ground.y-anchor.y);if(distance<traffic_config_.min_spawn_m||distance>traffic_config_.radius_m)continue;
    const double half=trip.truck?6.5:2.3,height=trip.truck?2.2:.8;const auto yaw=trip.route.points.front().yaw;
    bool free=true; // Native footprint sweeps below use the backend spatial broadphase.
    if(truck_state_.active&&(world_->get_pose(truck_body_).position-ground).length()<half+15)free=false;
    // Several footprint-height sweeps reject current physical obstructions, not just cached routes.
    const ps::Vec3 forward{std::cos(yaw),std::sin(yaw),0},left{-forward.y,forward.x,0};
    for(double lateral:{-1.,0.,1.})for(double z:{.4,1.,trip.truck?3.:1.})if(world_->backend().ray_cast(ground-forward*(half+2)+left*lateral+ps::Vec3{0,0,z},forward,2*half+4).hit)free=false;
    if(!free)continue;
    ps::BodyDesc body;body.motion=ps::BodyMotionType::Kinematic;body.gravity_enabled=false;body.shape=ps::BoxShape{{half,trip.truck?1.25:1.,trip.truck?1.8:.65}};
    body.pose.position=ground+ps::Vec3{0,0,height};body.pose.orientation=ps::Quat::from_axis_angle(ps::Vec3::unit_z(),yaw)*ps::Quat::from_axis_angle(ps::Vec3::unit_y(),-std::atan(trip.route.points.front().grade));
    auto id=world_->create_body(body);const double speed=trip.route.points.front().speed_m_s;
    traffic_actors_.push_back({traffic_next_id_++,id,std::move(trip),0,speed,0});++born;
   }
 if(traffic_config_.density_per_km==0){traffic_population_target_=0;traffic_ready_.trips.clear();}
 if((traffic_scan_needed_||static_cast<int>(traffic_actors_.size())<traffic_population_target_)&&traffic_ready_.trips.empty()&&!traffic_worker_.joinable()&&now>=traffic_scan_time_&&traffic_config_.density_per_km>0){
  traffic_cancel_.store(false);traffic_done_.store(false);traffic_loading_=true;traffic_scan_needed_=false;traffic_scan_time_=now+8;traffic_scan_origin_=anchor;
  auto terrain=config_.terrain?config_.terrain->world_terrain:nullptr;auto config=traffic_config_;config.grip_multiplier=1;const auto seed=traffic_seed_++;
  traffic_worker_=std::thread([this,terrain,player=anchor,config,seed]{
   const auto started=std::chrono::steady_clock::now();
   std::fprintf(stderr,"RG_TRAFFIC_SCAN begin seed=%llu cached_only=yes\n",static_cast<unsigned long long>(seed));
   TrafficPlan plan;try{plan=plan_traffic(terrain,player,config,seed,traffic_cancel_,true);}catch(const std::exception& e){plan.message=e.what();}
   std::fprintf(stderr,"RG_TRAFFIC_SCAN end seed=%llu ms=%.1f trips=%zu destinations=%zu cancelled=%s\n",static_cast<unsigned long long>(seed),std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count(),plan.trips.size(),plan.destinations,traffic_cancel_.load()?"yes":"no");
   {std::lock_guard<std::mutex> lock(traffic_mutex_);traffic_pending_=std::move(plan);}traffic_done_.store(true);
  });
 }
 // Immutable neighbor samples refreshed at 20 Hz; queries never visit the entire population.
 const auto traffic_tick=static_cast<std::uint64_t>(std::llround(now*config_.tick_rate_hz));
 const auto decision_period=std::max<std::uint64_t>(1,static_cast<std::uint64_t>(config_.tick_rate_hz/20));
 if(traffic_tick%decision_period==0||traffic_neighbor_grid_.empty()){
  traffic_neighbor_grid_.clear();traffic_body_keys_.clear();
  for(const auto& actor:traffic_actors_){const auto pose=world_->get_pose(actor.body);const auto p=pose.position;const auto f=pose.orientation.rotate(ps::Vec3::unit_x());
   traffic_body_keys_.insert(body_key(actor.body));
   TrafficNeighbor neighbor{actor.id,p,actor.speed,actor.trip.truck?6.5:2.3,f.x,f.y};
   if(const auto* j=current_junction(actor)){neighbor.junction=*j;neighbor.to_enter=j->enter_station-actor.station;}
   traffic_neighbor_grid_[{static_cast<int>(std::floor(p.x/32)),static_cast<int>(std::floor(p.y/32))}].push_back(neighbor);}
 }
 if(!std::is_sorted(visible.begin(),visible.end()))std::sort(visible.begin(),visible.end());
 std::vector<ps::aero::WakeSource> wakes;
 if(truck_state_.active){auto pose=world_->get_pose(truck_body_);wakes.push_back({truck_body_,pose.position,world_->get_motion(truck_body_).linear,{60,2,.15,.45,.2}});}
 std::vector<std::uint64_t> stuck_declared;std::uint64_t stuck_active=0;
 for(auto it=traffic_actors_.begin();it!=traffic_actors_.end();){
  auto& a=*it;auto pose=world_->get_pose(a.body);a.unseen=std::binary_search(visible.begin(),visible.end(),a.id)?0:a.unseen+dt;
  const double end=a.trip.route.points.back().station;
  const bool surplus=static_cast<int>(traffic_actors_.size())>traffic_population_target_;
  const bool followed=followed_id_.load(std::memory_order_relaxed)==a.id; // R9b: kept alive (and resident) while the drone camera trails it
  // The route's last point has speed 0 and the point before it is up to one spacing earlier: once the actor passes that
  // point the cap is 0, so it stops there. A fixed 0.5 m arrival margin left every actor that stopped 0.5-2 m short of
  // the end (short trips) parked on the road for ever, blocking the lane (measured: the dominant route_cap queue head).
  const auto& route_points=a.trip.route.points;
  const double arrive_margin=std::clamp(route_points.size()>1?end-route_points[route_points.size()-2].station+.1:.5,.5,4.);
  if((a.station>=end-arrive_margin&&a.speed<.5)||(!followed&&(surplus||(pose.position-anchor).length()>traffic_config_.radius_m+50)&&a.unseen>3)){
   world_->destroy_body(a.body);const auto index=static_cast<std::size_t>(it-traffic_actors_.begin());
   if(index+1<traffic_actors_.size())*it=std::move(traffic_actors_.back());
   traffic_actors_.pop_back();it=index<traffic_actors_.size()?traffic_actors_.begin()+index:traffic_actors_.end();continue;
  }
  auto upper=std::upper_bound(a.trip.route.points.begin(),a.trip.route.points.end(),a.station,[](double s,const auto& p){return s<p.station;});
  const auto& current=*(upper==a.trip.route.points.end()?upper-1:upper);
  double target=std::min(current.speed_m_s*std::sqrt(traffic_config_.grip_multiplier),std::sqrt(std::max(0.,5*traffic_config_.grip_multiplier*(end-a.station))));
  const auto forward=pose.orientation.rotate(ps::Vec3::unit_x());
  if((traffic_tick+a.id)%decision_period==0){
  double follow=1e30;
  std::uint64_t follow_id=0;
  // other_cos = cos of the heading difference to the other actor (2 = not an NPC: the player, the truck: always obeyed).
  // Between NPCs: ONCOMING traffic (cos < -0.5) is never followed - it has its own lane half and kinematic bodies do
  // not collide (obeying it made every head-on pair on a narrow road a permanent mutual stop); CROSSING traffic
  // (|cos| <= 0.5) is yielded to only when the other actor has the lower id (a total order, so a pure crossing
  // conflict can never be a mutual yield); same-direction traffic is followed as before.
  const auto avoid=[&](ps::Vec3 other,double speed,double length,std::uint64_t other_id,double other_cos){const auto relative=other-pose.position;const double gap=ps::dot(relative,forward),side=std::abs(relative.x*forward.y-relative.y*forward.x);
   if(other_cos<-0.5)return;
   if(other_cos<=0.5&&other_id>a.id)return;
   if(gap>0&&side<2.7&&std::abs(relative.z)<3){const double clearance=gap-(a.trip.truck?6.5:2.3)-length;
    // Patience: a wait cycle can mix same-lane following with crossing yields (A behind B, B yields to C, C yields to A
    // by id), which no static priority order breaks. After kCrossingPatienceS below the stuck speed the waiter stops
    // yielding to crossing NPCs (counted in the stats; kinematic bodies simply pass).
    if(other_cos<=0.5&&other_cos<2&&a.stuck.below_s>kCrossingPatienceS){if(clearance<6)traffic_stuck_.note_crossing_override();return;}
    // Two NPCs already overlapping longitudinally and offset sideways (merging lanes, a junction mouth) each see the
    // other "ahead" by a few centimetres: a mutual yield that never resolves (measured: the persistent 2-cycles with
    // 100+ queued behind them). Only the higher id yields there.
    if(clearance<=0&&side>1.2&&other_cos<2&&other_id>a.id)return;
    const double cap=std::max(0.,std::min(speed+(clearance-5)*.5,(clearance-3)/1.5));if(cap<follow){follow=cap;follow_id=other_id;}}
  };
  avoid(car.position,world_->get_motion(chassis_body_).linear.length(),2.5,kFollowPlayerId,2.0);
  const int cx=static_cast<int>(std::floor(pose.position.x/32)),cy=static_cast<int>(std::floor(pose.position.y/32));
  for(int y=cy-3;y<=cy+3;++y)for(int x=cx-3;x<=cx+3;++x){auto cell=traffic_neighbor_grid_.find({x,y});if(cell==traffic_neighbor_grid_.end())continue;
   for(const auto& other:cell->second)if(other.id!=a.id)avoid(other.position,other.speed,other.half_length,other.id,other.fx*forward.x+other.fy*forward.y);}

  if(truck_state_.active)avoid(world_->get_pose(truck_body_).position,truck_speed_,6.5,kNpcTruckVehicleId,2.0);
  // Junction right of way (StVO 8, docs/npc_traffic.md "Right of way"): before the turn path of the next junction the
  // actor holds at its stop point (1 m before the turn path, nose included) while the signal of its approach is red,
  // or while a crossing NPC that has the right of way over it is inside the junction or reaches it within 6 s. A red
  // signal too close to stop for (6 m/s^2) is passed. After kCrossingPatienceS standing the yield is dropped
  // (the same deadlock breaker as for crossing traffic: four equal approaches all yield to the right).
  a.at_red=false;
  if(const auto* j=current_junction(a);j&&a.station<j->enter_station&&j->enter_station-a.station<60){
   const double stop_at=j->enter_station-(a.trip.truck?6.5:2.3)-1,before=stop_at-a.station;
   bool hold=false;std::uint64_t holder=0;
   if(j->signal_phase>=0){
    if(!traffic_signal_green(j->node,j->signal_phase,now)&&before>a.speed*a.speed/12-.5)hold=a.at_red=true;
   }else if(a.stuck.below_s<=kCrossingPatienceS&&j->enter_station-a.station<40){
    for(int y=cy-2;y<=cy+2&&!hold;++y)for(int x=cx-2;x<=cx+2&&!hold;++x){auto cell=traffic_neighbor_grid_.find({x,y});if(cell==traffic_neighbor_grid_.end())continue;
     for(const auto& other:cell->second){
      if(other.id==a.id||other.junction.node!=j->node||other.junction.signal_phase>=0)continue;
      const double heading_cos=other.fx*forward.x+other.fy*forward.y;if(heading_cos<-.5||heading_cos>.5)continue;   // crossing traffic only
      const bool inside=other.to_enter<=0;
      if(!inside&&other.to_enter/std::max(other.speed,1.)>6)continue;
      const auto rel=other.position-pose.position;const bool from_right=forward.x*rel.y-forward.y*rel.x<0;
      if(inside||junction_yields(*j,other.junction,from_right)){hold=true;holder=other.id;break;}
     }}
   }
   if(hold){const double cap=std::sqrt(8*std::max(0.,before));if(cap<follow){follow=cap;follow_id=holder;}}
  }
  a.follow_cap=follow;a.follow_id=follow_id;
  // Static obstacle probe excludes the moving NPC's own collider.
  const double nose=a.trip.truck?6.5:2.3,look=std::max(12.,a.speed*a.speed/8+8);
  auto obstruction=world_->backend().ray_cast_excluding(pose.position+forward*(nose+.2),forward,look,a.body);
  // Other NPCs are the follow rule's business (with its heading/priority filter): a probe hit on one would stop an
  // oncoming or lower-priority actor that the follow rule deliberately ignores.
  if(obstruction.hit&&traffic_body_keys_.contains(body_key(obstruction.body)))obstruction=ps::RayCastHit{};
  a.obstacle_cap=obstruction.hit?std::sqrt(std::max(0.,8*(obstruction.fraction*look-3))):1e30;
  a.obstacle_hit=obstruction.hit;a.obstacle_body=obstruction.body;a.obstacle_normal_z=obstruction.normal.z;
  }
  a.route_cap=target;
  target=std::min({target,a.obstacle_cap,a.follow_cap});
  a.speed+=std::clamp(target-a.speed,-4*dt,(a.trip.truck?1.2:2.5)*dt);
  a.station=std::min(end,a.station+a.speed*dt);
  {const auto ev=advance_stuck_track(a.stuck,a.speed,end-a.station<kStuckArrivingM||a.at_red,dt);
   if(ev==StuckTrackEvent::Declared){a.stuck_since=now-kStuckTimeS;stuck_declared.push_back(a.id);}
   else if(ev==StuckTrackEvent::Recovered)traffic_stuck_.note_recovered(now-a.stuck_since);
   if(a.stuck.declared)++stuck_active;}
  auto next=std::lower_bound(a.trip.route.points.begin(),a.trip.route.points.end(),a.station,[](const auto& p,double s){return p.station<s;});if(next==a.trip.route.points.end())--next;
  auto previous=next==a.trip.route.points.begin()?next:next-1;const double span=next->station-previous->station,t=span>1e-9?(a.station-previous->station)/span:0;
  auto ground=previous->ground+(next->ground-previous->ground)*t;const double yaw=previous->yaw+std::remainder(next->yaw-previous->yaw,6.283185307179586)*t;
  const double grade=previous->grade+(next->grade-previous->grade)*t,height=a.trip.truck?2.2:.8;
  ps::Motion motion;motion.linear=(ground+ps::Vec3{0,0,height}-pose.position)/dt;
  auto rotation=ps::Quat::from_axis_angle(ps::Vec3::unit_z(),yaw)*ps::Quat::from_axis_angle(ps::Vec3::unit_y(),-std::atan(grade));
  auto delta=(rotation*pose.orientation.inverse()).normalized();ps::Vec3 axis{delta.x,delta.y,delta.z};if(delta.w<0){axis=-axis;delta.w=-delta.w;}double sine=axis.length();if(sine>1e-12)motion.angular=axis*(2*std::atan2(sine,delta.w)/(sine*dt));
  world_->backend().set_motion(a.body,motion);if((pose.position-anchor).length()<200)wakes.push_back({a.body,pose.position,motion.linear,a.trip.truck?ps::aero::WakeDesc{60,2,.15,.45,.2}:ps::aero::WakeDesc{25,1.2,.12,.3,.12}});
  ++it;
 }
 published_wakes_=wakes;
 world_->set_aero_wakes(std::move(wakes));
 traffic_stuck_.set_active(stuck_active);
 note_stuck_events(stuck_declared,now);
}
const TrafficJunction* Session::current_junction(const TrafficActor& a){
 const auto& js=a.trip.junctions;
 auto it=std::upper_bound(js.begin(),js.end(),a.station,[](double s,const TrafficJunction& j){return s<j.exit_station;});
 return it==js.end()?nullptr:&*it;
}
// Classifies each newly declared stuck actor by what the controller is obeying (traffic_stuck.h) and logs it.
void Session::note_stuck_events(const std::vector<std::uint64_t>& declared,double now){
 if(!declared.empty()){
  std::unordered_map<std::uint64_t,std::size_t> index;index.reserve(traffic_actors_.size());
  for(std::size_t i=0;i<traffic_actors_.size();++i)index.emplace(traffic_actors_[i].id,i);
  const auto cause_of=[&](const TrafficActor& a,std::uint64_t& other){
   other=0;
   if(a.follow_cap<=a.obstacle_cap&&a.follow_cap<a.route_cap){other=a.follow_id;return a.follow_id==kFollowPlayerId?StuckCause::FollowPlayer:a.follow_id==kNpcTruckVehicleId?StuckCause::FollowTruck:StuckCause::FollowNpc;}
   if(a.obstacle_cap<a.route_cap&&a.obstacle_hit){
    if(a.obstacle_body==chassis_body_)return StuckCause::ProbePlayer;
    if(truck_state_.active&&a.obstacle_body==truck_body_)return StuckCause::ProbeTruck;
    for(const auto& o:traffic_actors_)if(o.body==a.obstacle_body){other=o.id;return StuckCause::ProbeNpc;}
    if(deck_installer_)for(const auto& d:deck_installer_->bodies())if(d==a.obstacle_body)return StuckCause::ProbeDeck;
    if(world_->backend().is_static(a.obstacle_body))return config_.terrain?StuckCause::ProbeTerrain:StuckCause::ProbeStatic;
    return StuckCause::ProbeOther;
   }
   if(a.route_cap<kStuckSpeedMps)return StuckCause::RouteCap;
   return StuckCause::Other;
  };
  const StuckLookup lookup=[&](std::uint64_t id)->std::optional<StuckNode>{
   const auto it=index.find(id);if(it==index.end())return std::nullopt;
   const auto& o=traffic_actors_[it->second];StuckNode n;n.speed_mps=o.speed;n.cause=cause_of(o,n.other_id);
   if(stuck_cause_waits_for_npc(n.cause)){
    const auto oi=index.find(n.other_id);
    if(oi!=index.end()){
     const auto fa=world_->get_pose(o.body).orientation.rotate(ps::Vec3::unit_x()),fo=world_->get_pose(traffic_actors_[oi->second].body).orientation.rotate(ps::Vec3::unit_x());
     n.heading_cos=fa.x*fo.x+fa.y*fo.y;n.has_heading=true;
    }
   }
   return n;
  };
  for(const auto id:declared){
   const auto it=index.find(id);if(it==index.end())continue; // despawned within the same tick
   const auto& a=traffic_actors_[it->second];
   StuckEvent e;e.id=id;e.time_s=now;e.cause=cause_of(a,e.other_id);e.chain=walk_stuck_chain(id,lookup);
   const auto p=world_->get_pose(a.body).position;e.x=p.x;e.y=p.y;e.station_m=a.station;e.route_length_m=a.trip.route.points.back().station;
   {auto upper=std::upper_bound(a.trip.route.points.begin(),a.trip.route.points.end(),a.station,[](double s,const auto& q){return s<q.station;});
    e.way_id=(upper==a.trip.route.points.end()?upper-1:upper)->way_id;}
   if(stuck_cause_waits_for_npc(e.cause)){
    const auto oi=index.find(e.other_id);
    if(oi!=index.end()){
     const auto pa=world_->get_pose(a.body),po=world_->get_pose(traffic_actors_[oi->second].body);
     const auto fa=pa.orientation.rotate(ps::Vec3::unit_x()),fo=po.orientation.rotate(ps::Vec3::unit_x());
     const auto rel=po.position-pa.position;
     e.has_other=true;e.other_heading_cos=fa.x*fo.x+fa.y*fo.y;e.other_gap_m=ps::dot(rel,fa);e.other_lateral_m=rel.x*fa.y-rel.y*fa.x;
    }
   }
   e.route_cap=a.route_cap;e.obstacle_cap=a.obstacle_cap;e.follow_cap=a.follow_cap;e.truck=a.trip.truck;
   traffic_stuck_.record(e);
   if(traffic_stuck_.summary().events<=200)std::fprintf(stderr,"%s\n",TrafficStuckStats::format_event(e).c_str());
  }
 }
 if(now>=traffic_stuck_summary_time_+30){
  traffic_stuck_summary_time_=now;
  if(traffic_stuck_.summary().events>0)std::fprintf(stderr,"%s\n",traffic_stuck_.format_summary(now).c_str());
 }
}
}

namespace rg {
// ---- V8 weather -------------------------------------------------------------
void Session::install_weather() {
    if (!config_.weather) return;
    ps::environment::EnvironmentConfig cfg = config_.weather->config;
    cfg.surface_names = surface_table_->names();
    // Session z: flat = height above the station (z 0 = the climate's elevation); terrain = metres above sea level.
    cfg.altitude_offset_m = config_.terrain ? -config_.weather->climate.location.elevation_m : 0.0;
    world_->install_environment(std::make_shared<ps::environment::Environment>(config_.weather->climate, cfg));
    weather_installed_ = true;
    weather_day_ = cfg.fixed_day_of_year;
    cheat_soak_log("install_weather terrain=%d tick=%llu", config_.terrain ? 1 : 0, static_cast<unsigned long long>(world_->tick()));
}

void Session::set_weather(const ps::environment::WeatherPresetDesc& preset, double ramp_s) {
    if (!weather_installed_) return;
    std::lock_guard<std::mutex> lock(weather_mutex_);
    weather_requests_.preset = std::make_pair(preset, std::isfinite(ramp_s) && ramp_s >= 0 ? ramp_s : 0.0);
    weather_pending_.store(true, std::memory_order_release);
}

void Session::set_environment_clock(double env_s, int fixed_day_index, double time_scale) {
    if (!weather_installed_ || !std::isfinite(env_s) || !std::isfinite(time_scale) || time_scale < 0) return;
    std::lock_guard<std::mutex> lock(weather_mutex_);
    weather_requests_.clock = std::make_tuple(env_s, fixed_day_index, time_scale);
    weather_pending_.store(true, std::memory_order_release);
}

void Session::set_custom_weather(const ps::environment::WeatherPresetDesc& preset) {
    if (!weather_installed_) return;
    std::lock_guard<std::mutex> lock(weather_mutex_);
    weather_requests_.cheat = preset;
    held_cheat_.preset = preset;
    cheat_soak_log("cheat queued (air %.1f C) tick=%llu", preset.temp_is_override ? static_cast<double>(preset.temp_override_c) : -999.0, static_cast<unsigned long long>(world_->tick()));
    weather_requests_.normal = false;
    weather_pending_.store(true, std::memory_order_release);
}

void Session::set_snow_depth_m(double depth_m) {
    if (!weather_installed_ || !std::isfinite(depth_m) || depth_m < 0) return;
    std::lock_guard<std::mutex> lock(weather_mutex_);
    weather_requests_.snow_depth_m = depth_m;
    held_cheat_.snow_depth_m = depth_m;
    weather_requests_.normal = false;
    weather_pending_.store(true, std::memory_order_release);
}

void Session::restore_normal_weather() {
    if (!weather_installed_) return;
    std::lock_guard<std::mutex> lock(weather_mutex_);
    weather_requests_.cheat.reset();
    weather_requests_.snow_depth_m.reset();
    held_cheat_ = {};
    cheat_soak_log("normal weather queued tick=%llu", static_cast<unsigned long long>(world_->tick()));
    weather_requests_.normal = true;
    weather_pending_.store(true, std::memory_order_release);
}

Session::WeatherCheatCarry Session::weather_cheat_carry() const {
    std::lock_guard<std::mutex> lock(weather_mutex_);
    return held_cheat_;
}

void Session::restore_weather_cheat(const WeatherCheatCarry& carry) {
    cheat_soak_log("restore_weather_cheat preset=%d snow=%d tick=%llu", carry.preset ? 1 : 0, carry.snow_depth_m ? 1 : 0, static_cast<unsigned long long>(world_->tick()));
    if (carry.preset) set_custom_weather(*carry.preset);
    if (carry.snow_depth_m) set_snow_depth_m(*carry.snow_depth_m);
}

// The air temperature the engine thermal model uses is the vehicle's own air sample (VehicleAir::temperature_k).
void Session::note_air_before_cheat() {
    if (soak_old_air_c_ || !have_vehicle_) return; // a second request before the next step keeps the first "before"
    const ps::environment::VehicleAir air = world_->vehicle_air(vehicle_id_);
    if (air.valid) soak_old_air_c_ = air.temperature_k - 273.15;
}

void Session::follow_cheat_air_change() {
    if (!soak_old_air_c_) return;
    const double old_c = *soak_old_air_c_;
    const bool keep_following = world_->tick() < soak_follow_until_tick_;
    if (!keep_following) soak_old_air_c_.reset();
    if (!have_vehicle_) return;
    const ps::environment::VehicleAir air = world_->vehicle_air(vehicle_id_);
    if (!air.valid) return;
    const double new_c = air.temperature_k - 273.15;
    if (new_c == old_c) return;
    if (keep_following) soak_old_air_c_ = new_c;
    try {
        ps::drivetrain::EngineThermalState st = world_->engine_thermal_state(vehicle_id_);
        const double band = soak_settings_.cheat_follow_band_k;
        const ps::drivetrain::EngineThermalState moved{follow_air_change(st.coolant_c, old_c, new_c, band),
                                                       follow_air_change(st.oil_c, old_c, new_c, band)};
        if (moved.coolant_c != st.coolant_c || moved.oil_c != st.oil_c) {
            cheat_soak_log("shift soaked engine: air %.1f -> %.1f C, coolant %.1f -> %.1f oil %.1f -> %.1f", old_c, new_c, st.coolant_c, moved.coolant_c, st.oil_c, moved.oil_c);
            world_->set_engine_thermal_state(vehicle_id_, moved);
        }
    } catch (const std::exception&) {} // a vehicle without engine thermal: nothing to move
}

void Session::apply_weather_requests() {
    if (!weather_installed_ || !weather_pending_.exchange(false, std::memory_order_acq_rel)) return;
    WeatherRequests req;
    {
        std::lock_guard<std::mutex> lock(weather_mutex_);
        req = std::move(weather_requests_);
        weather_requests_ = {};
    }
    try {
        if (req.clock) {
            const auto [env_s, day, scale] = *req.clock;
            const int days = static_cast<int>(world_->environment()->calendar().days_per_year());
            if (day >= 0 && day < days && day != weather_day_) {
                world_->set_environment_calendar_lock("", day);
                weather_day_ = day;
            }
            world_->set_environment_time(env_s);
            world_->set_environment_time_scale(scale);
        }
        if (req.preset) natural_weather_ = req.preset->first;
        cheat_soak_log("apply requests tick=%llu cheat=%d normal=%d preset=%d snow=%d", static_cast<unsigned long long>(world_->tick()), req.cheat ? 1 : 0, req.normal ? 1 : 0, req.preset ? 1 : 0, req.snow_depth_m ? 1 : 0);
        if (req.normal || req.cheat) note_air_before_cheat();
        if (req.normal) {
            world_->clear_weather_overrides();
            weather_overrides_.clear();
            if (cheat_checkpoint_) {
                try {
                    world_->restore_surface_conditions(*cheat_checkpoint_);
                } catch (const std::exception& e) {   // older than the grid's fast-forward window: the road keeps its state
                    std::fprintf(stderr, "RG_WEATHER road restore skipped: %s\n", e.what());
                }
                cheat_checkpoint_.reset();
            }
            cheat_active_.store(false, std::memory_order_relaxed);
            if (natural_weather_) {
                const int id = world_->add_weather_override_to_season_end(*natural_weather_, 0.0);
                weather_overrides_.emplace_back(id, 0.0);
            }
        } else if (req.cheat || req.snow_depth_m) {
            if (!cheat_checkpoint_) cheat_checkpoint_ = world_->checkpoint_surface_conditions();
            cheat_active_.store(true, std::memory_order_relaxed);
            if (req.cheat) {
                world_->clear_weather_overrides();
                weather_overrides_.clear();
                const int id = world_->add_weather_override_to_season_end(*req.cheat, 0.0);
                weather_overrides_.emplace_back(id, 0.0);
            }
            if (req.snow_depth_m) world_->set_surface_snow_depth(-1, *req.snow_depth_m);
        }
        if (req.preset && !req.normal && !cheat_active_.load(std::memory_order_relaxed)) {
            const double ramp = req.preset->second;
            // The menu's temperature slider (and every other user-driven weather change) arrives here: an engine at ambient
            // follows the air while it ramps, then the follow ends.
            note_air_before_cheat();
            soak_follow_until_tick_ = world_->tick() + static_cast<std::uint64_t>((ramp + 1.5) * config_.tick_rate_hz) + 1;
            cheat_soak_log("preset request: follow air until tick %llu (ramp %.1f s)", static_cast<unsigned long long>(soak_follow_until_tick_), ramp);
            double now = 0;
            if (req.clock) now = std::get<0>(*req.clock);
            else if (const auto* e = world_->environment_snapshot()) now = e->t_env_s;
            // Overrides chain in start order, so a later one fully ramped in hides every earlier one exactly: those
            // are removed. ps::environment holds at most 16; a full chain (never seen in play) falls back to a reset.
            while (weather_overrides_.size() >= 2 && weather_overrides_[1].second <= now) {
                world_->remove_weather_override(weather_overrides_.front().first);
                weather_overrides_.erase(weather_overrides_.begin());
            }
            if (ramp <= 0 || weather_overrides_.size() >= 15) {
                world_->clear_weather_overrides();
                weather_overrides_.clear();
            }
            const int id = world_->add_weather_override_to_season_end(req.preset->first, ramp);
            weather_overrides_.emplace_back(id, now + ramp);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "RG_WEATHER request rejected: %s\n", e.what());
    }
}

WeatherSnapshot Session::capture_weather() const {
    WeatherSnapshot w;
    const ps::environment::EnvironmentSnapshot* e = weather_installed_ ? world_->environment_snapshot() : nullptr;
    if (e == nullptr) return w;
    w.installed = true;
    w.env_time_s = e->t_env_s;
    w.time_scale = e->time_scale;
    w.air_temp_c = e->air_temp_c;
    w.precip_mm_h = e->precip_mm_h;
    w.cloud_cover = e->cloud_cover;
    w.rh = e->rh;
    w.lightning_per_min = e->lightning_per_min;
    w.visibility_m = e->visibility_m;
    // Road clearing tiers: the snow pack of each tier's own physics class (what the road shader shows per ribbon).
    if (road_tier_ids_) {
        w.road_tier_snow_mm = road_tier_snow_mm(e, *road_tier_ids_);
        w.road_tier_water_mm = road_tier_water_mm(e, *road_tier_ids_);
    }
    // The ground's own class (the land off the roads), independent of where the car is.
    if (surface_table_) {
        const ps::SurfaceId ground = surface_table_->id_for(config_.terrain ? config_.terrain->physics.road_surfaces.off_road : std::string("grass"));
        w.ground_snow_mm = surface_snow_mm(e, ground);
        w.ground_water_mm = surface_water_mm(e, ground);
    }
    if (have_vehicle_ && world_->vehicle_wheel_count(vehicle_id_) > 0) {
        const ps::SurfaceId id = world_->wheel_telemetry(vehicle_id_, 0).surface;
        if (id != ps::kInvalidSurfaceId && e->has_surfaces && static_cast<std::int32_t>(id) < e->surface_count) {
            const auto& sc = e->surfaces[id];
            w.wheel_surface = surface_table_->name_for(id);
            w.wheel_water_mm = sc.water_mm;
            w.wheel_snow_mm = sc.snow_mm;
            w.wheel_ice_mm = sc.ice_mm;
            w.wheel_condition_factor = sc.condition_factor;
            w.wheel_condition = sc.condition;
            if (sc.snow_mm > 0 && sc.snow_density_kg_m3 > 0) w.wheel_snow_depth_mm = sc.snow_mm * 1000.0 / sc.snow_density_kg_m3;
        }
    }
    if (have_vehicle_ && e->has_surfaces) {
        const int n = std::min<int>(world_->vehicle_wheel_count(vehicle_id_), kMaxConditionWheels);
        for (int i = 0; i < n; ++i) {
            const ps::SurfaceId id = world_->wheel_telemetry(vehicle_id_, i).surface;
            if (id == ps::kInvalidSurfaceId || static_cast<std::int32_t>(id) >= e->surface_count) continue;
            const auto& sc = e->surfaces[id];
            WheelSurfaceCondition& wc = w.wheel_conditions[static_cast<std::size_t>(i)];
            wc.water_mm = sc.water_mm;
            wc.ice_mm = sc.ice_mm;
            if (sc.snow_mm > 0 && sc.snow_density_kg_m3 > 0) wc.snow_depth_mm = sc.snow_mm * 1000.0 / sc.snow_density_kg_m3;
        }
    }
    return w;
}

// ---- tyre smoke S2 (rg/smoke_runtime.h) -------------------------------------------------------------------------------

std::string Session::load_tyre_smoke(const std::string& path) {
    std::string err;
    auto cfg = load_tyre_smoke_config(path, &err);
    if (!cfg) return err.empty() ? std::string("tyre_smoke: cannot load ") + path : err;
    if (!smoke_host_) smoke_host_ = std::make_unique<SmokeHost>();
    std::lock_guard<std::mutex> lock(smoke_host_->pending_mutex);
    smoke_host_->pending_cfg = std::make_unique<TyreSmokeConfig>(std::move(*cfg));
    return {};
}

void Session::set_tyre_smoke_external_source(ISmokeStaticSource* source) { smoke_external_source_.store(source, std::memory_order_release); }

void Session::set_tyre_smoke_wetness(double wetness) { smoke_wetness_.store(std::clamp(wetness, 0.0, 1.0), std::memory_order_relaxed); }

void Session::set_tyre_smoke_camera_distance(double distance_m) {
    smoke_camera_distance_.store(std::max(distance_m, 0.0), std::memory_order_relaxed);
}

void Session::clear_tyre_smoke() {
    if (smoke_host_ && smoke_host_->runtime) smoke_host_->runtime->clear();
}

void Session::set_tyre_smoke_player_cabin(const double centre[3], const double half[3]) {
    if (!smoke_host_) return;
    std::lock_guard<std::mutex> lock(smoke_host_->cabin_mutex);
    smoke_host_->has_custom_cabin = true;
    for (int i = 0; i < 3; ++i) {
        smoke_host_->cabin_centre[i] = centre[i];
        smoke_host_->cabin_half[i] = half[i];
    }
}

bool Session::tyre_smoke_ready() const { return smoke_host_ && smoke_host_->runtime; }

TyreSmokeCost Session::tyre_smoke_cost() const {
    TyreSmokeCost out;
    if (!smoke_host_) return out;
    std::lock_guard<std::mutex> lock(smoke_host_->stats_mutex);
    const SmokeRuntimeStats& s = smoke_host_->stats;
    out.sim_ms = s.sim_ms;
    out.splat_ms = s.splat_ms;
    out.sdf_ms = s.sdf_ms;
    out.alive = s.alive;
    out.emitted = s.emitted;
    out.sdf_valid = s.sdf_valid;
    out.sdf_building = s.sdf_building;
    return out;
}

int Session::tyre_smoke_grid_count() {
    if (!smoke_host_ || !smoke_host_->runtime) return 0;
    return smoke_host_->runtime->frame().count;
}

void Session::tyre_smoke_grid_view(int index, SmokeGridView& out) {
    out = {};
    if (!smoke_host_ || !smoke_host_->runtime) return;
    const SmokeGridFrame& f = smoke_host_->runtime->frame();
    if (index < 0 || index >= f.count) return;
    const SmokeGridSlot& s = f.grids[static_cast<std::size_t>(index)];
    out.valid = s.valid;
    out.empty = s.empty;
    out.car = s.car;
    out.origin[0] = s.tf.origin.x;
    out.origin[1] = s.tf.origin.y;
    out.origin[2] = s.tf.origin.z;
    out.cos_yaw = s.tf.cos_yaw;
    out.sin_yaw = s.tf.sin_yaw;
    out.cell_m = s.tf.cell_m;
    out.nx = s.tf.nx;
    out.ny = s.tf.ny;
    out.nz = s.tf.nz;
    out.rgba = s.rgba.empty() ? nullptr : s.rgba.data();
    out.bytes = s.rgba.size();
}

double Session::sample_ground_height(double x, double y) const {
    if (!terrain_) return 0.0;
    const std::shared_ptr<WorldTerrain> terrain = world_terrain();
    if (!terrain) return 0.0;
    const auto height = g2m::world::sample_height_bilinear(
        [&terrain](const auto& key) { return terrain->cached_height_tile(key); }, terrain->frame().zone(), terrain->frame().e0_m(),
        terrain->frame().n0_m(), x, y);
    return height.value_or(0.0);
}

double Session::smoke_ground_height_cb(const void* ctx, double x, double y) {
    return static_cast<const Session*>(ctx)->sample_ground_height(x, y);
}

void Session::update_tyre_smoke(const FrameSnapshot& frame) {
    if (!smoke_host_) return;
    SmokeHost& h = *smoke_host_;

    // Apply a config loaded on another thread, on this (stepping) thread only.
    std::unique_ptr<TyreSmokeConfig> pending;
    {
        std::lock_guard<std::mutex> lock(h.pending_mutex);
        pending = std::move(h.pending_cfg);
    }
    if (pending) {
        h.cfg = std::move(pending);
        const TyreSmokeConfig& cfg = *h.cfg;
        if (!h.telemetry) h.telemetry = std::make_unique<TelemetryStatic>(telemetry_static(vehicle_desc_, surface_table_.get()));
        h.ground = SmokeGround{&Session::smoke_ground_height_cb, this};
        h.physics = std::make_unique<PhysicsStaticSource>(world_->backend(), h.ground, cfg.sdf_ground_tolerance_m);
        h.hull.reset();
        if (!config_.chassis_collision_path.empty()) {
            std::string err;
            auto hull = load_smoke_hull_json(config_.chassis_collision_path, static_cast<int>(cfg.hull_directions), &err);
            if (hull) h.hull = std::make_unique<SmokeHull>(std::move(*hull));
        }
        // The player's collider: chassis hull where the car has one, else the authored body box; the cabin (no smoke in a
        // cockpit) from the JSON, mapped from the model axes (x across, y up, z forward) to the body frame (x forward, y left,
        // z up).
        h.player = SmokeCarCollider{};
        ps::Vec3 lo{-config_.chassis_half_extents.x, -config_.chassis_half_extents.y, -config_.chassis_half_extents.z};
        ps::Vec3 hi{config_.chassis_half_extents.x, config_.chassis_half_extents.y, config_.chassis_half_extents.z};
        h.player.body.centre = (lo + hi) * 0.5;
        h.player.body.half = (hi - lo) * 0.5;
        if (h.hull) {
            h.player.hull = h.hull.get();
            if (!h.hull->pieces.empty()) {
                lo = h.hull->pieces.front().lo;
                hi = h.hull->pieces.front().hi;
                for (const auto& piece : h.hull->pieces) {
                    lo = {std::min(lo.x, piece.lo.x), std::min(lo.y, piece.lo.y), std::min(lo.z, piece.lo.z)};
                    hi = {std::max(hi.x, piece.hi.x), std::max(hi.y, piece.hi.y), std::max(hi.z, piece.hi.z)};
                }
            }
        }
        const TyreSmokeCabin cabin = tyre_smoke_cabin(cfg, "");
        const double y0 = lo.y + (hi.y - lo.y) * cabin.x_from, y1 = lo.y + (hi.y - lo.y) * cabin.x_to;
        const double z0 = lo.z + (hi.z - lo.z) * cabin.y_from, z1 = lo.z + (hi.z - lo.z) * cabin.y_to;
        const double x0 = lo.x + (hi.x - lo.x) * cabin.z_from, x1 = lo.x + (hi.x - lo.x) * cabin.z_to;
        h.player.cabin.centre = {(x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5};
        h.player.cabin.half = {(x1 - x0) * 0.5, (y1 - y0) * 0.5, (z1 - z0) * 0.5};
        h.player.has_cabin = true;
        h.player.finalize();
        h.wheels.assign(frame.wheels.size(), SmokeWheelInput{});
        h.law_inputs.assign(frame.wheels.size(), TyreSmokeInput{});
        h.grids.assign(1, SmokeGridRequest{});
        h.cars.assign(1, SmokeCarCollider{});
        h.composite.reset();
        h.composite_external = nullptr;
        h.runtime = std::make_unique<SmokeRuntime>();
        h.runtime->configure(cfg);
        h.runtime->set_static_source(h.physics.get());
    }
    if (!h.runtime || !h.cfg || !have_vehicle_ || frame.wheels.empty()) {
        if (h.runtime) h.runtime->publish_empty(frame.tick);
        return;
    }

    // The static SDF source: physics plus (when the game has loaded them) the building footprints.
    ISmokeStaticSource* external = smoke_external_source_.load(std::memory_order_acquire);
    if (external != h.composite_external) {
        if (external && h.physics) {
            h.composite = std::make_unique<CompositeStaticSource>(*h.physics, *external);
            h.runtime->set_static_source(h.composite.get());
        } else {
            h.composite.reset();
            h.runtime->set_static_source(h.physics.get());
        }
        h.composite_external = external;
    }

    const TyreSmokeConfig& cfg = *h.cfg;
    const double wet = smoke_wetness_.load(std::memory_order_relaxed);
    const ps::Quat& q = frame.chassis_pose.orientation;
    const ps::Vec3 lateral = q.rotate(ps::Vec3::unit_y());
    const ps::Vec3 up = q.rotate(ps::Vec3::unit_z());
    const std::size_t wheel_count = std::min(frame.wheels.size(), vehicle_desc_.wheels.size());
    if (h.wheels.size() < wheel_count) h.wheels.resize(wheel_count);
    if (h.law_inputs.size() < wheel_count) h.law_inputs.resize(wheel_count);
    for (std::size_t i = 0; i < wheel_count; ++i) {
        const ps::vehicle::WheelDesc& wd = vehicle_desc_.wheels[i];
        ps::Vec3 local = wd.attachment_local;
        local.z -= frame.wheels[i].state.suspension_travel;
        const ps::Vec3 centre = frame.chassis_pose.position + q.rotate(local);
        const ps::Vec3 patch{centre.x, centre.y, centre.z - wd.wheel_radius};
        SmokeWheelInput& w = h.wheels[i];
        w.car = 0;
        w.position = patch;
        w.lateral_axis = lateral;
        w.tread_half_width_m = wd.wheel_width * 0.5;
        w.velocity = frame.chassis_motion.linear + cross(frame.chassis_motion.angular, patch - frame.chassis_pose.position);
        w.up = up;
        TyreSmokeInput& law = h.law_inputs[i];
        law = TyreSmokeInput{};
        law.wetness = wet;
        if (i < frame.tyres.size() && frame.tyres[i].valid) {
            const ps::vehicle::TyreSnapshot& ty = frame.tyres[i];
            const WheelSnapshot& ws = frame.wheels[i];
            law.valid = true;
            law.slip_power_w = ty.slip_power_w;
            law.slip_fraction = tyre_smoke_slip_fraction(ws.state.slip_ratio, ws.state.slip_angle);
            law.ground_speed_mps = ws.telemetry.vx_contact;
            law.load_n = ws.state.load;
            law.burst = ty.burst;
            if (ws.state.surface != ps::kInvalidSurfaceId && static_cast<std::size_t>(ws.state.surface) < h.telemetry->surface_names.size())
                law.surface = h.telemetry->surface_names[ws.state.surface];
            law.has_zones = ty.surface_zone_count == 3;
            for (int z = 0; z < 3; ++z) law.zone_c[z] = law.has_zones ? ty.surface_zone_c[z] : ty.surface_c;
        }
        w.law = law;
    }

    // Collision/cabin guard: the player's body. Traffic cars are not wired in yet (they have no tyre telemetry and no
    // generic hull/box source in the session), a documented S2 gap.
    {
        std::lock_guard<std::mutex> lock(h.cabin_mutex);
        if (h.has_custom_cabin) {
            h.player.cabin.centre = {h.cabin_centre[0], h.cabin_centre[1], h.cabin_centre[2]};
            h.player.cabin.half = {h.cabin_half[0], h.cabin_half[1], h.cabin_half[2]};
            h.player.has_cabin = true;
        }
    }
    h.player.pose = frame.chassis_pose;
    h.cars[0] = h.player;

    const ps::Vec3 fwd = q.rotate(ps::Vec3::unit_x());
    h.grids[0].car = 0;
    h.grids[0].yaw_rad = std::atan2(fwd.y, fwd.x);
    h.grids[0].camera_distance_m = smoke_camera_distance_.load(std::memory_order_relaxed);
    h.grids[0].focus = frame.chassis_pose.position;
    h.grids[0].focus_radius_m = 12.0;

    SmokeTickInput in;
    in.tick = frame.tick;
    in.time_s = frame.sim_time;
    in.dt_s = tick_period_s();
    in.wind = environment_sample_.wind_world_m_s;
    in.wakes = std::span<const ps::aero::WakeSource>(frame.wakes);
    in.cars = std::span<const SmokeCarCollider>(h.cars);
    in.ground = h.ground;
    in.wheels = std::span<const SmokeWheelInput>(h.wheels.data(), wheel_count);
    in.grids = std::span<const SmokeGridRequest>(h.grids);
    h.runtime->tick(in);
    {
        std::lock_guard<std::mutex> lock(h.stats_mutex);
        h.stats = h.runtime->stats();
    }
}

} // namespace rg
