#include "rg/weather_cheat.h"

#include <cmath>

namespace rg {
namespace {

bool bad(double v, double lo, double hi) { return !std::isfinite(v) || v < lo || v > hi; }

std::optional<ps::environment::WeatherPresetDesc> fail(std::string* error, const char* what) {
    if (error) *error = std::string("weather cheat: ") + what;
    return std::nullopt;
}

} // namespace

std::optional<ps::environment::WeatherPresetDesc> custom_weather_preset(const CustomWeather& c, std::string* error) {
    using ps::environment::PresetPrecipType;
    if (bad(c.rain_mm_h, 0, 500)) return fail(error, "rain must be in [0, 500] mm/h");
    if (bad(c.air_temp_c, -60, 55)) return fail(error, "temperature must be in [-60, 55] C");
    if (c.visibility_m != 0 && bad(c.visibility_m, 10, 100000)) return fail(error, "visibility must be 0 (auto) or in [10, 100000] m");
    if (bad(c.wind_m_s, 0, 60)) return fail(error, "wind must be in [0, 60] m/s");
    if (!std::isfinite(c.wind_dir_deg)) return fail(error, "wind direction must be finite");
    if (bad(c.gust_factor, 1, 3)) return fail(error, "gust factor must be in [1, 3]");
    if (bad(c.cloud_pct, 0, 100)) return fail(error, "cloud must be in [0, 100] %");
    if (bad(c.rh_pct, 0, 100)) return fail(error, "humidity must be in [0, 100] %");
    if (bad(c.lightning_per_min, 0, 30)) return fail(error, "lightning must be in [0, 30] per minute");
    ps::environment::WeatherPresetDesc p;
    p.regime = "cheat";
    p.source = "weather cheat panel";
    p.cloud_cover = c.cloud_pct / 100.0;
    p.precip_mm_h = c.rain_mm_h;
    if (c.type == "auto") p.precip_type = PresetPrecipType::Auto;
    else if (c.type == "rain") p.precip_type = PresetPrecipType::Rain;
    else if (c.type == "snow") p.precip_type = PresetPrecipType::Snow;
    else if (c.type == "sleet") p.precip_type = PresetPrecipType::Sleet;
    else if (c.type == "hail") p.precip_type = PresetPrecipType::Hail;
    else return fail(error, "type must be auto, rain, snow, sleet or hail");
    if (p.precip_type == PresetPrecipType::Hail) {
        if (!(c.rain_mm_h > 0)) return fail(error, "hail needs rain > 0");
        p.hail_diameter_mm = 10.0;   // [AS] the panel has no diameter field
    }
    p.wind_mean_m_s = c.wind_m_s;
    p.wind_dir_deg = std::fmod(std::fmod(c.wind_dir_deg, 360.0) + 360.0, 360.0);
    p.gust_factor = c.gust_factor;
    p.temp_is_override = true;
    p.temp_override_c = c.air_temp_c;
    p.rh = c.rh_pct / 100.0;
    p.lightning_per_min = c.lightning_per_min;
    p.visibility_m = c.visibility_m;
    return p;
}

std::string physics_weather_label(double precip_mm_h, double air_temp_c, double cloud_cover) {
    if (precip_mm_h >= 0.1) {
        if (air_temp_c <= 0.0) return precip_mm_h >= 5.0 ? "Heavy snow" : "Snow";
        if (air_temp_c < 2.0) return "Sleet";
        if (precip_mm_h < 2.5) return "Light rain";
        return precip_mm_h < 7.6 ? "Rain" : "Heavy rain";
    }
    if (cloud_cover < 0.25) return "Clear";
    return cloud_cover < 0.7 ? "Partly cloudy" : "Overcast";
}

std::optional<double> snow_depth_m(double depth_cm, std::string* error) {
    if (bad(depth_cm, 0, 300)) {
        if (error) *error = "weather cheat: snow depth must be in [0, 300] cm";
        return std::nullopt;
    }
    return depth_cm / 100.0;
}

} // namespace rg
