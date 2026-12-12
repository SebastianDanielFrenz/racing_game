// Weather cheat panel (core): the explicit values -> physics preset conversion and rejections, and the Session round trip
// cheat -> restore_normal_weather returning the road bit for bit to a never-cheated session. Tags [weather][cheat].
//
// RECORDED SABOTAGES (applied by hand once, each seen to fail, then reverted): see the commit message of this file.
#include "rg/climate.h"
#include "rg/session.h"
#include "rg/weather_cheat.h"
#include "rg/world_config.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstring>
#include <memory>
#include <string>

namespace {
constexpr double kLat = 50.1109, kLon = 8.6821;
const rg::ClimateConfig& climate() {
    static const rg::ClimateConfig c = [] {
        std::string err;
        auto r = rg::load_climate_config(std::string(RG_SOURCE_DIR) + "/data/world/climate.json", &err);
        if (!r) FAIL(err);
        return *r;
    }();
    return c;
}
rg::SessionConfig config() {
    rg::SessionConfig c;
    c.vehicle_json_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/vehicles/car_sedan.json";
    c.surface_table_path = std::string(RG_SOURCE_DIR) + "/data/surfaces/surfaces.json";
    c.job_workers = 1;
    std::string err;
    auto w = rg::make_session_weather(climate(), kLat, kLon, 0.0, {2026, 10, 14}, 12.0, 1.0, "clear", &err);
    if (!w) FAIL(err);
    c.weather = std::make_shared<const rg::SessionWeather>(std::move(*w));
    return c;
}
bool same(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }
} // namespace

TEST_CASE("cheat: custom weather converts and rejects", "[weather][cheat]") {
    rg::CustomWeather c;
    c.rain_mm_h = 12;
    c.type = "snow";
    c.air_temp_c = -3;
    c.visibility_m = 150;
    c.wind_m_s = 9;
    c.wind_dir_deg = -90;
    c.gust_factor = 1.5;
    c.cloud_pct = 80;
    c.rh_pct = 90;
    std::string err;
    auto p = rg::custom_weather_preset(c, &err);
    REQUIRE(p);
    CHECK(p->precip_mm_h == 12);
    CHECK(p->precip_type == ps::environment::PresetPrecipType::Snow);
    CHECK(p->temp_is_override);
    CHECK(p->temp_override_c == -3);
    CHECK(p->visibility_m == 150);
    CHECK(p->wind_dir_deg == Catch::Approx(270.0));
    CHECK(p->cloud_cover == Catch::Approx(0.8));
    CHECK(p->rh == Catch::Approx(0.9));
    CHECK(ps::environment::weather_preset_validation_error(*p).empty());
    c.type = "hail";
    p = rg::custom_weather_preset(c, &err);
    REQUIRE(p);
    CHECK(p->hail_diameter_mm > 0);
    CHECK(ps::environment::weather_preset_validation_error(*p).empty());

    rg::CustomWeather bad;
    bad.rain_mm_h = -1;
    CHECK_FALSE(rg::custom_weather_preset(bad, &err));
    CHECK(err.find("rain") != std::string::npos);
    bad = {};
    bad.type = "fog";
    CHECK_FALSE(rg::custom_weather_preset(bad, &err));
    bad = {};
    bad.visibility_m = 5;
    CHECK_FALSE(rg::custom_weather_preset(bad, &err));
    bad = {};
    bad.rh_pct = std::nan("");
    CHECK_FALSE(rg::custom_weather_preset(bad, &err));
    bad = {};
    bad.type = "hail";
    CHECK_FALSE(rg::custom_weather_preset(bad, &err));   // hail needs rain
    CHECK(rg::snow_depth_m(25, &err).value() == Catch::Approx(0.25));
    CHECK_FALSE(rg::snow_depth_m(-1, &err));
    CHECK_FALSE(rg::snow_depth_m(1000, &err));
}

TEST_CASE("cheat: session cheat then normal weather returns the road to a never-cheated session",
          "[weather][cheat][v8]") {
    rg::Session a(config());
    rg::Session n(config());
    const auto both = [&](int k) {
        for (int i = 0; i < k; ++i) {
            a.step();
            n.step();
        }
    };
    both(240);
    CHECK_FALSE(a.weather_cheat_active());
    rg::CustomWeather cw;
    cw.rain_mm_h = 25;
    cw.air_temp_c = 6;
    cw.visibility_m = 120;
    cw.rh_pct = 97;
    cw.cloud_pct = 100;
    std::string err;
    const auto preset = rg::custom_weather_preset(cw, &err);
    REQUIRE(preset);
    a.set_custom_weather(*preset);
    a.set_snow_depth_m(0.1);
    both(240);
    CHECK(a.weather_cheat_active());
    CHECK(a.weather_state().visibility_m == Catch::Approx(120.0));
    CHECK(a.weather_state().precip_mm_h == Catch::Approx(25.0));
    CHECK(n.weather_state().visibility_m > 1000.0);
    CHECK(a.weather_state().wheel_snow_mm > 0.0);
    CHECK(n.weather_state().wheel_snow_mm == 0.0);
    CHECK(a.weather_state().ground_snow_mm > 0.0); // the ground class (grass), read without a wheel
    CHECK(n.weather_state().ground_snow_mm == 0.0);
    a.restore_normal_weather();
    both(240);
    CHECK_FALSE(a.weather_cheat_active());
    const rg::WeatherSnapshot wa = a.weather_state();
    const rg::WeatherSnapshot wn = n.weather_state();
    CHECK(same(wa.visibility_m, wn.visibility_m));
    CHECK(same(wa.precip_mm_h, wn.precip_mm_h));
    CHECK(same(wa.wheel_water_mm, wn.wheel_water_mm));
    CHECK(same(wa.wheel_snow_mm, wn.wheel_snow_mm));
    CHECK(same(wa.ground_snow_mm, wn.ground_snow_mm));
    CHECK(same(wa.wheel_ice_mm, wn.wheel_ice_mm));
    CHECK(same(wa.wheel_condition_factor, wn.wheel_condition_factor));
}

TEST_CASE("cheat: a natural weather change while a cheat holds is remembered, not applied", "[weather][cheat][v8]") {
    rg::Session s(config());
    s.step();
    rg::CustomWeather cw;
    cw.visibility_m = 120;
    std::string err;
    const auto cheat = rg::custom_weather_preset(cw, &err);
    REQUIRE(cheat);
    s.set_custom_weather(*cheat);
    for (int i = 0; i < 10; ++i) s.step();
    REQUIRE(s.weather_state().visibility_m == Catch::Approx(120.0));
    cw.visibility_m = 4000;
    const auto natural = rg::custom_weather_preset(cw, &err);
    REQUIRE(natural);
    s.set_weather(*natural, 0.0);
    for (int i = 0; i < 10; ++i) s.step();
    CHECK(s.weather_state().visibility_m == Catch::Approx(120.0));
    s.restore_normal_weather();
    for (int i = 0; i < 10; ++i) s.step();
    CHECK(s.weather_state().visibility_m == Catch::Approx(4000.0));
}

TEST_CASE("cheat: the weather label follows the real rain and cloud", "[weather][cheat]") {
    CHECK(rg::physics_weather_label(0, 15, 0.0) == "Clear");
    CHECK(rg::physics_weather_label(0, 15, 0.5) == "Partly cloudy");
    CHECK(rg::physics_weather_label(0, 15, 0.9) == "Overcast");
    CHECK(rg::physics_weather_label(1, 15, 1.0) == "Light rain");
    CHECK(rg::physics_weather_label(12, 15, 0.0) == "Heavy rain");   // rain wins over a clear sky
    CHECK(rg::physics_weather_label(4, 8, 1.0) == "Rain");
    CHECK(rg::physics_weather_label(3, -2, 1.0) == "Snow");
    CHECK(rg::physics_weather_label(3, 1, 1.0) == "Sleet");
}
