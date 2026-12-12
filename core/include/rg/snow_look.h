#pragma once
// Snow look (visuals): maps the physics snow pack of one surface class (mm, as the HUD prints it) to what the renderer
// shows - how much of the ground is covered (dusting, patchy -> white), how deep it reads (raised look, soft edges), how
// much of the road's wheel paths show through, and slush. Engine-neutral; every number is in data/world/snow_look.json
// (rg.snow_look/1), per look class: "ground" (fields, verges, terrain) and "road" (any ploughed / salted road tier -
// the tiers differ by their own physics snow pack, not by their own curves). The renderer only applies SnowLook.
#include <array>
#include <optional>
#include <string>
#include <vector>

namespace rg {

struct SnowCurvePoint { double mm = 0; double value = 0; };

// Piecewise-linear curve, mm ascending, clamped at both ends; empty = 0.
double snow_curve(const std::vector<SnowCurvePoint>& pts, double mm);

// Wheel paths on a road: wet dark asphalt (not black) with soft edges, a slight lateral wander and low-frequency break-up.
// The renderer places them in the driven lanes only (never the shoulder or the marking areas).
struct SnowTrackConfig {
    std::array<double, 3> albedo{0.2, 0.21, 0.23};  // wet dark asphalt
    double roughness = 0.3;
    double edge_m = 0.2;          // half the falloff width of each path edge
    double wander_m = 0.25;       // lateral wander amplitude along the road
    double break_up = 0.5;        // 0..1 how much low-frequency noise breaks the path up
    double separation_m = 0.8;    // path centre to lane centre
    double half_width_m = 0.3;    // half width of one path where it is fully bare
};

struct SnowClassConfig {
    std::vector<SnowCurvePoint> cover;   // ground covered 0..1 (patchy below ~0.8, white at 1)
    std::vector<SnowCurvePoint> deep;    // 0..1 raised look (normal softening, relief loss, bluish white)
    std::vector<SnowCurvePoint> tracks;  // 0..1 wheel paths still bare (roads; empty = none)
    std::array<double, 3> albedo{0.86, 0.88, 0.92};       // fresh snow
    std::array<double, 3> deep_albedo{0.93, 0.95, 1.0};   // deep, undisturbed snow
    std::array<double, 3> slush_albedo{0.52, 0.5, 0.48};  // wet grey-brown
    double roughness = 0.8;
    double slush_roughness = 0.22;
    double relief_keep = 0.3;        // texture relief left at full cover
    double deep_relief_keep = 0.05;  // ... at deep 1
    double soften_deep = 0.85;       // normal smoothing at deep 1 (0..1)
    double fine_noise = 0.0;         // 0..1 fine tyre-texture noise on the lying snow (packed snow on roads)
    SnowTrackConfig track;
};

struct SnowLookConfig {
    double slush_water_mm = 0.3;     // water film at which snow turns to slush ...
    double slush_min_air_c = -0.5;   // ... but only at or above this air temperature
    SnowClassConfig ground;
    SnowClassConfig road;
};

// Strict loader (unknown keys, bad curves - empty cover, non-ascending mm, values outside 0..1 - refused).
std::optional<SnowLookConfig> load_snow_look_config(const std::string& path, std::string* err);

// What one class shows. The ten numbers below are what the shader gets (snow_look_pack).
struct SnowLook {
    double cover = 0;        // 0 none .. 1 fully white (patchy in between)
    double deep = 0;         // 0 .. 1
    double tracks = 0;       // 0 .. 1 wheel paths bare
    double slush = 0;        // 0 .. 1
    double relief_scale = 1; // multiply the texture relief by this
    double soften = 0;       // 0 .. 1 blend of the relief normal towards the geometric one
    std::array<double, 3> albedo{1, 1, 1};
    double roughness = 0.8;
};

// instantaneous look of one class: snow_mm physics snow pack (non-finite = 0), water_mm film, air temperature.
SnowLook snow_look(const SnowClassConfig& cls, const SnowLookConfig& cfg, double snow_mm, double water_mm,
                   double air_temp_c);

// Shader packing: A = (cover, tracks, relief_scale, soften), B = (albedo rgb, roughness).
std::array<float, 8> snow_look_pack(const SnowLook& l);

// The constant (not depth-dependent) shader parameters of one class, 12 floats = three vec4:
// C = (track edge_m, wander_m, break_up, fine_noise), D = (track albedo rgb, track roughness), E = (separation_m, half_width_m, 0, 0).
std::array<float, 12> snow_look_static(const SnowClassConfig& cls);

} // namespace rg
