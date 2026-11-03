#pragma once
// Wet look (visuals): maps the physics weather (water film under the car, rain rate, air temperature) to what the
// renderer shows - road wetness, puddles, falling drops or flakes. Engine-neutral; the numbers come from
// data/world/wet_look.json (rg.wet_look/1). The shading itself (how dark, how glossy) is the renderer's
// (data/textures/surface_textures.json "wet").
#include <optional>
#include <string>

namespace rg {

struct WetLookConfig {
    double wet_full_mm = 0.1;        // water film at which a surface reads fully wet
    double puddle_start_mm = 0.3;    // puddles start forming above this film
    double puddle_full_mm = 1.5;     // full puddle cover
    double rain_full_mm_h = 8.0;     // drop density 1 at this rate
    double rain_min_mm_h = 0.05;     // no drops below this rate
    double snow_below_c = 1.0;       // precipitation falls as snow below this air temperature
    double response_s = 2.0;         // smoothing time constant (wheel contact changes, surface changes)
    double snow_full_mm = 2.0;       // snow pack (water equivalent) at full white cover; optional key, default 2
};

// Strict loader: every field above except snow_full_mm is required, all >= 0, puddle_full_mm > puddle_start_mm, wet_full_mm > 0,
// rain_full_mm_h > rain_min_mm_h. std::nullopt + *err on failure.
std::optional<WetLookConfig> load_wet_look_config(const std::string& path, std::string* err);

struct WetLook {
    double wetness = 0;      // 0 dry .. 1 fully wet
    double puddles = 0;      // 0 none .. 1 full puddle cover
    double drops = 0;        // falling rain density 0..1
    double flakes = 0;       // falling snow density 0..1
    double snow = 0;         // snow lying on the ground 0 none .. 1 fully white
};

// Snow lying on a surface, 0 none .. 1 fully white: the physics snow pack (mm water equivalent) over cfg.snow_full_mm,
// clamped; 0 for a non-finite pack. The ONE normalisation of WetLook::snow and of the per-road-tier shader values
// (rg/road_tiers.h), so what a ribbon shows is the same number as the physics class value.
double snow_cover(double snow_mm, const WetLookConfig& cfg);

// The instantaneous target from one weather sample (no smoothing). snow_mm: the physics snow pack under the car
// (water equivalent).
WetLook wet_look_target(double water_mm, double precip_mm_h, double air_temp_c, const WetLookConfig& cfg,
                        double snow_mm = 0.0);

// First-order smoothing toward the target (time constant response_s); the first update jumps to the target.
class WetLookFilter {
public:
    explicit WetLookFilter(WetLookConfig cfg = {}) : cfg_(cfg) {}
    const WetLook& update(double water_mm, double precip_mm_h, double air_temp_c, double dt_s, double snow_mm = 0.0);
    const WetLook& value() const { return value_; }
    void reset() { primed_ = false; value_ = {}; }
    const WetLookConfig& config() const { return cfg_; }

private:
    WetLookConfig cfg_;
    WetLook value_;
    bool primed_ = false;
};

} // namespace rg
