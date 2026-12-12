// rg/tyre_spray.h - material kicked up by the tyres: water spray and mist on a wet road, snow on a snowy one, dust on dry
// loose ground. Engine-neutral and presentation only (reads the published snapshot, writes nothing back, so no physics hash
// can move). The Godot side (game/scripts/tyre_spray.gd) only applies the numbers this file produces to GPU particles; an
// Unreal port reuses this file as it is. Every number is in data/world/tyre_spray.json (rg.tyre_spray/1, source-tagged).
//
// THE LAW (per wheel, per material m in {water, mist, snow, dust}, per frame)
//
//   amount_m  = depth_m * speed_m * surface_m * (1 - suppression)          each factor a 0..1 ramp
//   boost     = 1 + slip_rate_gain * ramp(slip_fraction, slip_start, slip_full)      wheelspin / a slide throws more
//   rate_m    = rate_max_m * amount_m * boost * axle_factor        (smoothed: attack / release)
//
//   depth_water = ramp(film_mm, film_start, film_full)      film_mm = water film of the surface class under the tyre
//   depth_snow  = ramp(snow_depth_mm, ...)                  the pack's depth (water equivalent over its density)
//   dust        = dry (film and snow below their starts) x surface_factor("dirt", "gravel", ...)
//   snow suppresses water and mist (slush, no film spray): suppression = ramp(snow_depth_mm, 0, snow_suppress_mm)
//   speed_m = ramp(ground speed, speed_start_m, speed_full_m): nothing below a walking pace, a full rooster tail at motorway speed
//
// Why this shape: a tyre only throws water when the film is thick enough that the tread cannot take it (a damp road throws
// nothing; spray grows with film depth and with speed, roughly with speed squared at the start - the ramps are the
// assumed approximation), mist is the fine fraction that needs more speed and stays up. Snow is thrown as clumps and powder
// that grow with the depth of the pack; a thin dusting does not fly. The rear axle always gets its full factor, the front
// axle a smaller one (front tyres push the material the rear tyres then throw).
//
// Direction (the wheel's own frame: x forward, y left, z up): the tyre throws the material backwards and up. elevation is the
// angle above the horizontal, spread the cone, side the sideways share of the exit speed (-1 right .. +1 left): a sliding
// tyre scrapes material toward the side it slides to (the sign of the slip angle). The exit speed is relative to the car; the
// renderer adds the car's own velocity and lets drag take it down.
#pragma once

#include "rg/session.h"
#include "rg/telemetry_model.h"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rg {

enum class SprayMaterial : int { Water = 0, Mist = 1, Snow = 2, Dust = 3 };
inline constexpr int kSprayMaterialCount = 4;
[[nodiscard]] const char* spray_material_name(SprayMaterial m);

// One material's numbers (data/world/tyre_spray.json "materials.<name>").
struct SprayMaterialConfig {
    double rate_max_per_s = 0;       // particles per second per wheel at amount 1 (before the axle factor and the slip boost)
    double lifetime_s = 0;
    double size_min_m = 0, size_max_m = 0; // particle size at amount 0+ and 1
    double growth = 1;               // size at the end of life over size at birth
    double speed_base_mps = 0;       // exit speed relative to the car: base + speed_ratio * ground speed, capped
    double speed_ratio = 0;
    double speed_max_mps = 0;
    double carry = 0;                // share of the car's own velocity a particle is born with (the rest is left standing in the air)
    double elevation_deg = 0;        // exit angle above the horizontal, backwards
    double elevation_speed_deg = 0;  // added at full speed (a faster wheel throws flatter: negative)
    double spread_deg = 0;
    double side_gain = 0;            // sideways share of the exit speed at full slide
    double gravity_scale = 1;        // 1 = 9.81 m/s^2
    double drag_per_s = 0;           // velocity damping toward the air (the wind)
    double opacity = 1;
    double rate_exponent = 1;        // rate = rate_max x amount^exponent: < 1 gives a faint spray many small particles instead of a few big puffs
    double opacity_low = 1;          // opacity at amount 0+ as a share of `opacity` (rises linearly to 1 at amount 1)
    std::array<double, 3> rgb{1, 1, 1};
    // The ramps of the amount.
    double depth_start = 0, depth_full = 0;    // film mm (water, mist), snow depth mm (snow); unused by dust
    double speed_start_mps = 0, speed_full_mps = 0;
    std::map<std::string, double> surface_factor; // surface name -> 0..1
    double unknown_surface_factor = 0;
};

struct TyreSprayConfig {
    double min_load_n = 0;           // below this the patch is off the ground: nothing
    double slip_start = 0, slip_full = 0;         // combined slip fraction of the boost
    double slip_rate_gain = 0;
    double axle_factor_rear = 1, axle_factor_front = 0;
    double snow_suppress_mm = 0;     // snow depth at which water spray is fully replaced by snow
    double dry_film_mm = 0;          // dust needs a film below this and a snow depth below dry_snow_mm
    double dry_snow_mm = 0;
    double attack_s = 0, release_s = 0;
    double scene_particle_budget = 0; // all spray of the scene, particles alive at once (the player's car first)
    std::array<SprayMaterialConfig, kSprayMaterialCount> materials;
};

// Strict loader (rg.tyre_spray/1): unknown keys, a missing key, a range violation, a ramp with full <= start, or a material
// without a [C]/[D]/[AS] source tag is an error. std::nullopt + *err.
[[nodiscard]] std::optional<TyreSprayConfig> load_tyre_spray_config(const std::string& path, std::string* err);
[[nodiscard]] std::optional<TyreSprayConfig> parse_tyre_spray_config(const std::string& json_text, std::string* err);

// What the law reads for one wheel.
struct TyreSprayInput {
    bool valid = false;               // the wheel exists and touches something
    double ground_speed_mps = 0;      // contact patch speed along the rolling direction (absolute value used)
    double slip_fraction = 0;         // |(kappa, tan alpha)|, tyre_smoke_slip_fraction
    double slip_angle_rad = 0;        // signed: the side the patch slides to (+ = left)
    double load_n = 0;
    double water_film_mm = 0;
    double snow_depth_mm = 0;
    double ice_mm = 0;
    std::string surface;
    bool rear = true;
};

struct SprayChannel {
    double amount = 0;                // 0..1 instantaneous target of the ramps (without the slip boost and axle factor)
    double rate_per_s = 0;            // smoothed
    double ratio = 0;                 // rate_per_s / rate_max: the emitter pool's emitting fraction (0..1+boost)
    double size_m = 0;                // particle size at birth
    double size_end_m = 0;
    double exit_speed_mps = 0;        // relative to the car
    double carry = 0;
    double elevation_deg = 0;
    double spread_deg = 0;
    double side = 0;                  // -1 right .. +1 left: sideways share of the exit speed
    double lifetime_s = 0;
    double opacity = 0;
    double gravity_scale = 1;
    double drag_per_s = 0;
    double rgb[3] = {1, 1, 1};
};

struct TyreSprayOutput {
    std::array<SprayChannel, kSprayMaterialCount> ch;
    [[nodiscard]] double total_rate() const { double s = 0; for (const auto& c : ch) s += c.rate_per_s; return s; }
};

// The FIXED pool of one emitter of one material: ceil(rate_max * boost_max * lifetime), at least 1.
[[nodiscard]] int tyre_spray_pool(const TyreSprayConfig& cfg, SprayMaterial m);

// The instantaneous (unsmoothed) 0..1 amount of one material for one wheel (the law above without boost, axle, filter).
[[nodiscard]] double tyre_spray_amount(const TyreSprayInput& in, const TyreSprayConfig& cfg, SprayMaterial m);
// The full instantaneous output of one wheel (rates unsmoothed) - the pure function the smoother runs on.
[[nodiscard]] TyreSprayOutput tyre_spray_target(const TyreSprayInput& in, const TyreSprayConfig& cfg);

// Per-wheel state: the smoothed rate of each material.
class TyreSprayWheel {
public:
    TyreSprayOutput update(const TyreSprayInput& in, const TyreSprayConfig& cfg, double dt_s);
    void reset();

private:
    std::array<double, kSprayMaterialCount> rate_{};
};

// Which wheels are the rear axle: x (ISO, forward positive) of each wheel attachment, rear = behind the mean of all.
[[nodiscard]] std::vector<bool> tyre_spray_rear_flags(const std::vector<double>& wheel_x);

// The law's inputs of every wheel of the published frame (reads physics values only).
[[nodiscard]] std::vector<TyreSprayInput> tyre_spray_inputs(const FrameSnapshot& snap, const TelemetryStatic& vehicle,
                                                            const std::vector<bool>& rear);

} // namespace rg
