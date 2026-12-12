// rg/tyre_smoke.h - tyre smoke (RACE-17): how much, what colour, and where it must not be. Engine-neutral, presentation
// only: it reads the published physics snapshot and writes nothing back, so no physics hash can move. The Godot side
// (game/scripts/tyre_smoke.gd) is a thin particle adapter; an Unreal port reuses this file as it is.
//
// THE LAW (per wheel, per frame; every number is in data/world/tyre_smoke.json, rg.tyre_smoke/1, each with a source tag)
//
//   slide     = ramp(slip_fraction, slip_fraction_start, slip_fraction_full)   slip_fraction = |(kappa, tan alpha)|
//   sliding   = ramp(slip_power_w, slip_power_start_w, slip_power_full_w) * slide
//   hot_z     = ramp(T_z + flash_c_per_kw * slip_power_kw * slide, tread_start_c, tread_full_c)    z = inner, middle, outer
//   intensity = sliding * mean_z(hot_z) * surface_factor(surface) * (1 - ramp(wetness, wet_start, wet_full)) * in_contact
//   (then smoothed: first-order attack / release)
//
// Why slip power: smoke is pyrolysed rubber oil, boiled off tread that is both HOT and being worn off by SLIDING. The
// wear model's own heat input is the sliding power P_x + P_y of the contact patch (physics_sim TyreSnapshot::slip_power_w,
// the tick mean). It is a real (never game-multiplied) physical quantity: the game's wear multiplier, the applied wear rate
// and the visual wear rate are NOT read anywhere here, so at the game wear multiplier normal driving still does not smoke
// (tyre_smoke_inputs() is the one place telemetry is read; test T3 pins that). A hot tyre that is not sliding does not
// smoke, a sliding tyre that is cold does not smoke (the tread has to reach the temperature at which its oils boil off).
// The tread temperature the physics publishes is a skin average over the patch; the rubber that actually slides is hotter by
// the flash temperature of the contact (proportional to the sliding power flux), which is why a burnout smokes within seconds on
// a cold tyre. flash_c_per_kw is that rise per kW of slip power (an assumed constant), added to each zone's temperature.
// Why the slip fraction as well: slip power alone grows with road speed. At 200 km/h an ABS stop or a fast corner at the
// grip limit dissipates 30-60 kW per tyre at a slip of only 0.1, yet such tyres do not smoke. Each rubber element is in the
// patch for only l / v_roll, and it slides l * s of the patch length on one pass, so the heat one element takes per pass (and
// with it the flash temperature) scales with the slip fraction s, not with the power, which at speed just spreads over the
// much larger tread area rolling through the patch. A burnout, a lock-up or a drift slides most of the patch (s >= 0.3);
// peak grip (ABS, the limit of a corner) slides little (s ~0.1). The bulk tread heat of a long stop is physics_sim's own
// zone temperature and still counts through hot_z.
//
// Amount: rate_per_s = max_rate_per_s * intensity * share, share = this car's part of the ONE scene particle budget
// (allocate_tyre_smoke_budget: near and visible cars most, the player's car always its full pool). Colour: near white-grey, denser and bluish-grey as the tread passes tint_start_c .. tint_full_c
// (the hottest zone). Placement: the lateral centre and spread across the tread follow the zone temperatures (hotter zone
// emits more). Wet roads: smoke is suppressed above a wetness level (no rubber smoke on water; spray is a later item).
// Loose surfaces (grass, dirt, field): factor 0 here; dust / roost is a later item.
//
// The cabin: smoke (and rain, snow) must not show inside the car. cabin_volume() turns the body's bounding box and the
// per-model fractions of the json into one box; the renderer culls particles inside it (and uses it as a collider).
#pragma once

#include "rg/session.h"
#include "rg/telemetry_model.h"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rg {

// The box of the car in which no smoke / rain may be drawn, as fractions of the body's bounding box in the MODEL's frame
// (x = across the car, y = up, z = forward, the glb's own axes). A fraction pair is [from, to] along that axis.
struct TyreSmokeCabin {
    double x_from = 0.04, x_to = 0.96; // across, 0 = one side, 1 = the other
    double y_from = 0.22, y_to = 1.0;  // height: 0 = underside, 1 = roof
    double z_from = 0.06, z_to = 0.94; // length: 0 = rear, 1 = front
};

struct TyreSmokeBox {
    double centre[3] = {0, 0, 0};
    double half[3] = {0, 0, 0};
    [[nodiscard]] bool contains(const double p[3]) const;
};

struct TyreSmokeConfig {
    // ---- onset
    double slip_power_start_w = 0, slip_power_full_w = 0; // sliding ramp (per tyre, tick mean of P_x + P_y)
    double slip_fraction_start = 0, slip_fraction_full = 0; // combined slip |(kappa, tan alpha)| ramp: how much of the patch slides
    double tread_start_c = 0, tread_full_c = 0;           // hot-rubber ramp (per tread zone)
    double flash_c_per_kw = 0;                            // flash temperature rise of the sliding patch per kW of slip power
    double min_load_n = 0;                                // below this the patch is off the ground: no smoke
    double wet_start = 0, wet_full = 0;                   // wetness (0..1) ramp that suppresses the smoke
    double attack_s = 0, release_s = 0;                   // intensity smoothing time constants
    // ---- amount
    double max_rate_per_s = 0;                            // particles per second per wheel at intensity 1
    double lifetime_s = 0;                                // particle lifetime
    double scene_particle_budget = 0;                     // ALL smoke of the scene together, particles alive at once
    double far_ref_distance_m = 0;                        // camera distance at which a car's share weight has halved
    double far_size_boost_max = 0;                        // a thinned (distant) car's puffs grow by up to this factor
    // ---- look
    double opacity_min = 0, opacity_max = 0;             // particle opacity at intensity 0+ and 1
    double size_start_m = 0, size_end_m = 0;             // puff diameter at birth and at the end of its life at intensity 1
    double size_min_scale = 0;                           // size scale at intensity 0+ (1 at intensity 1)
    double tint_start_c = 0, tint_full_c = 0;            // temperature ramp from the base colour to the hot colour
    std::array<double, 3> base_rgb{0, 0, 0}, hot_rgb{0, 0, 0};
    // ---- motion
    double exit_speed_ratio = 0;                          // fraction of the contact patch's ground speed a puff leaves with
    double exit_speed_max_mps = 0;
    double rise_mps2 = 0;                                 // buoyancy of the warm air
    double drag_per_s = 0;                                // velocity damping toward the wind
    // ---- light (the renderer's smoke shader) and particle motion details
    double sigma_per_m = 0;                               // extinction per metre at density 1: light penetration exp(-sigma d)
    double g_forward = 0;                                 // Henyey-Greenstein asymmetry of the scattering
    double light_ambient_min = 0;                         // floor of the ambient light on the smoke (daylight smoke reads near white)
    double light_sun_iso = 0;                             // share of the sun light scattered isotropically (the rest follows the phase function)
    double light_gain = 0;                                // strength of the scattered light
    double soft_m = 0;                                    // fade distance near geometry behind a puff
    double exit_spread_deg = 0;                           // cone of the exit velocity
    double fade_in_s = 0;                                 // a puff's opacity rises over this time
    double collision_bounce = 0, collision_friction = 0;  // against the car's volume
    // ---- burst
    double burst_particles = 0, burst_size_m = 0, burst_opacity = 0;
    // ---- puff simulation, wake trail, collision, density grid (rg/smoke_sim.h, wake_trail.h, smoke_collision.h, smoke_grid.h)
    double puff_mass_per_opacity = 0;
    double buoyancy_decay_s = 0;
    double curl_amplitude_mps = 0;
    double curl_scale_m = 0;
    double curl_time_s = 0;
    double curl_base_turbulence = 0;
    double fade_out_s = 0;
    double collision_radius_fraction = 0;
    double collision_radius_max_m = 0;
    double max_puff_speed_mps = 0;
    double cabin_margin_m = 0;
    double trail_spacing_m = 0;
    double trail_max_samples = 0;
    double trail_max_cars = 0;
    double collider_max_cars = 0;
    double hull_directions = 0;
    double sdf_cell_m = 0;
    double sdf_cells_x = 0;
    double sdf_cells_y = 0;
    double sdf_cells_z = 0;
    double sdf_rebuild_interval_s = 0;
    double sdf_probe_radius_fraction = 0;
    double sdf_max_distance_m = 0;
    double sdf_ground_tolerance_m = 0;
    double grid_cells_x = 0;
    double grid_cells_y = 0;
    double grid_cells_z = 0;
    double grid_cell_min_m = 0;
    double grid_cell_max_m = 0;
    double grid_cell_cap_m = 0;
    double grid_lod_distance_m = 0;
    double grid_max_grids = 0;
    double grid_sigma_fraction = 0;
    double grid_density_full = 0;
    double grid_kernel_max_radius_cells = 0;
    double grid_edge_fade_cells = 0;
    double grid_noise_scale = 0;
    double grid_noise_strength = 0;
    double grid_noise_wind = 0;
    double grid_noise_rise_per_s = 0;
    double grid_detail_scale = 0;                         // second, finer noise octave: cells per metre (wisps in thin smoke)
    double grid_wisp_strength = 0;                        // how much that octave erodes thin smoke, 0 = off
    double light_multi_scatter = 0;                       // weight of the 2nd/3rd scattering octave of the sun term, 0 = single scattering
    double sdf_probes_per_step = 0;
    // ---- raymarch (S2 renderer): step budget and the short sun shadow march
    double grid_raymarch_steps_near = 0;
    double grid_raymarch_steps_far = 0;
    double grid_raymarch_far_distance_m = 0;
    double grid_shadow_steps = 0;
    double grid_shadow_distance_m = 0;
    // ---- tread zones: lateral position of the zone centres across the tread (-1 inner .. +1 outer, half-width units)
    std::array<double, 3> zone_offset{-0.667, 0.0, 0.667};
    double zone_half_width = 0.333;                       // half width of one zone, same units
    // ---- surfaces
    std::map<std::string, double> surface_factor;         // surface name -> rubber smoke factor 0..1
    double unknown_surface_factor = 0;
    // ---- cabin
    TyreSmokeCabin default_cabin;
    std::map<std::string, TyreSmokeCabin> cabin_by_model; // model id (glb file name without extension)
};

// Strict loader (rg.tyre_smoke/1): unknown keys, a missing key, a bad range or a number without a [C]/[D]/[AS] source tag in
// "sources" is an error. std::nullopt + *err on failure.
[[nodiscard]] std::optional<TyreSmokeConfig> load_tyre_smoke_config(const std::string& path, std::string* err);
[[nodiscard]] std::optional<TyreSmokeConfig> parse_tyre_smoke_config(const std::string& json_text, std::string* err);

// What the law reads for one wheel. Built only by tyre_smoke_inputs() from the snapshot.
struct TyreSmokeInput {
    bool valid = false;               // the wheel has a tyre wear model (else no smoke)
    double slip_power_w = 0;          // tick mean of P_x + P_y (physics)
    double slip_fraction = 0;         // |(slip ratio, tan slip angle)|, tyre_smoke_slip_fraction(); 0 = rolling, no smoke
    double ground_speed_mps = 0;      // contact patch speed along the rolling direction
    bool has_zones = false;
    double zone_c[3] = {0, 0, 0};     // tread temperature per zone (inner, middle, outer); all = surface_c without zones
    double load_n = 0;
    bool burst = false;
    std::string surface;              // surface name under the patch ("" = none)
    double wetness = 0;               // 0..1, the visual wet look under the car
};

struct TyreSmokeOutput {
    double intensity = 0;             // 0..1, smoothed
    double rate_per_s = 0;            // particles per second, <= pool / lifetime
    double amount_ratio = 0;          // rate_per_s / (pool / lifetime): the emitter pool's emitting fraction
    double opacity = 0;
    double size_scale = 1;            // multiplies the puff size curve
    double rgb[3] = {1, 1, 1};
    double exit_speed_mps = 0;
    double lateral_centre = 0;        // where across the tread it comes out, -1 inner .. +1 outer
    double lateral_half = 0;          // spread, same units
    double zone_weight[3] = {0, 0, 0}; // share of the emission per zone, sums to 1 (0 when no smoke)
    double hottest_c = 0;
    bool puff = false;                // a tyre burst this frame: one puff
    double puff_particles = 0, puff_size_m = 0, puff_opacity = 0;
};

// The FIXED particle pool of one emitter (one wheel): ceil(max_rate * lifetime), at least 1. An emitter is never resized
// while it runs (that restarts it and wipes the smoke in the air); the scene budget only scales how much of the pool emits.
[[nodiscard]] int tyre_smoke_pool(const TyreSmokeConfig& cfg);

// One smoking car for the shared scene budget.
struct TyreSmokeCar {
    int emitters = 4;          // wheels with an emitter
    double distance_m = 0;     // from the camera
    bool visible = true;       // in the view frustum
    bool player = false;       // the player's own car
};
struct TyreSmokeShare {
    double ratio_cap = 1.0;    // fraction of each emitter's pool that may emit, 0..1
    double size_boost = 1.0;   // puff size multiplier (fewer, larger puffs keep the look of a thinned cloud)
};
// The scene budget shared out: the player's car gets its full pool (or all of the budget if that is smaller) whatever the
// traffic does; the rest is divided among the other cars by weight 1 / (1 + (distance / far_ref_distance_m)^2), invisible
// cars 0, by water-filling (no car above its full pool). sum(ratio_cap * pool * emitters) <= scene_particle_budget.
[[nodiscard]] std::vector<TyreSmokeShare> allocate_tyre_smoke_budget(const TyreSmokeConfig& cfg, const std::vector<TyreSmokeCar>& cars);

// The instantaneous (unsmoothed) intensity of one wheel. The whole law above without the filter.
[[nodiscard]] double tyre_smoke_target(const TyreSmokeInput& in, const TyreSmokeConfig& cfg);
// Combined slip |(kappa, tan alpha)| from the physics' slip ratio and slip angle (rad); the angle is clamped short of 90 deg.
[[nodiscard]] double tyre_smoke_slip_fraction(double slip_ratio, double slip_angle_rad);

// Per-wheel state: the smoothed intensity and the burst edge.
class TyreSmokeWheel {
public:
    TyreSmokeOutput update(const TyreSmokeInput& in, const TyreSmokeConfig& cfg, const TyreSmokeShare& share, double dt_s);
    void reset();
    [[nodiscard]] double intensity() const { return intensity_; }

private:
    double intensity_ = 0;
    bool prev_burst_ = false;
};

// The law's inputs of every wheel of the published frame, with the visual wetness (0..1). Reads the physics values only.
[[nodiscard]] std::vector<TyreSmokeInput> tyre_smoke_inputs(const FrameSnapshot& snap, const TelemetryStatic& vehicle,
                                                            double wetness);
// The same mapping from one telemetry wheel (the overlay's copy of the snapshot).
[[nodiscard]] TyreSmokeInput tyre_smoke_input(const TelemetryWheel& w, double wetness);

// The box in which no smoke / rain is drawn: `aabb_min/max` the body's bounding box in the model's frame (wheels left out),
// `model_id` selects a per-model entry (default entry otherwise).
[[nodiscard]] const TyreSmokeCabin& tyre_smoke_cabin(const TyreSmokeConfig& cfg, const std::string& model_id);
[[nodiscard]] TyreSmokeBox cabin_volume(const double aabb_min[3], const double aabb_max[3], const TyreSmokeCabin& cabin);

} // namespace rg
