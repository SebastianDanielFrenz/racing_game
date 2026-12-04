// rg/weather_cheat.h - the weather cheat panel's explicit values (owner request 2026-12): one CustomWeather turns into a
// physics preset. Engine-neutral, pure (no World): the validation and unit conversion live here, the Session applies it
// (Session::set_custom_weather / set_snow_depth_cm / restore_normal_weather).
#pragma once

#include "ps/environment/weather_desc.h"

#include <optional>
#include <string>

namespace rg {

struct CustomWeather {
    double rain_mm_h = 0;          // liquid-equivalent precipitation rate, [0, 500]
    std::string type = "auto";     // auto | rain | snow | sleet | hail (auto: the physics picks from the air temperature)
    double air_temp_c = 15;        // [-60, 55]
    double visibility_m = 0;       // 0 = derived from the rain and humidity, else [10, 100000]
    double wind_m_s = 0;           // mean, [0, 60]
    double wind_dir_deg = 0;       // blowing FROM, compass degrees, any value (wrapped into [0, 360))
    double gust_factor = 1.3;      // [1, 3]
    double cloud_pct = 50;         // [0, 100]
    double rh_pct = 60;            // [0, 100]
    double lightning_per_min = 0;  // [0, 30]
};

// nullopt + *error ("weather cheat: <field> ...") for a non-finite or out-of-range value or an unknown type.
std::optional<ps::environment::WeatherPresetDesc> custom_weather_preset(const CustomWeather& c, std::string* error);

// Snow depth cm -> m for ps::World::set_surface_snow_depth; nullopt + *error outside [0, 300] cm.
std::optional<double> snow_depth_m(double depth_cm, std::string* error);

} // namespace rg
