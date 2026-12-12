// A soaked engine follows a temperature cheat (owner 2026-12-09). Tags [session][thermal][weather_cheat].
//
// RECORDED SABOTAGES (applied by hand once, each seen to fail, then reverted; see the commit message):
//  S1 follow_air_change always returns lump_c (no shift)            -> owner case, 4 K case, clear case fail
//  S2 follow_air_change shifts every lump (band ignored)            -> warm-engine and 7 K cases fail
//  S3 note_air_before_cheat never records                           -> owner case fails (engine stays at the natural air)
//  S4 normal weather does not call note_air_before_cheat            -> clear case fails
//  S5 the new Session is not given the carry (Change car)         -> Change-car case fails (engine at the natural air, no cheat)
//  S7 cheat_follow_band_k 5 instead of 25                         -> idling-car case fails (engine stays 8 K above the old air)
//  S8 the preset path does not call note_air_before_cheat         -> menu-slider case fails (engine stays at the old air)
//  S6 finish_relocation does not call apply_weather_requests      -> respawn case fails (cheat not in force when priming ticks run)
#include "rg/climate.h"
#include "rg/engine_soak.h"
#include "rg/session.h"
#include "rg/weather_cheat.h"
#include "rg/world_config.h"

#include "ps/world/world.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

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
    c.vehicle_json_path = std::string(RG_SOURCE_DIR) + "/data/vehicles/car_city.json";
    c.surface_table_path = std::string(RG_SOURCE_DIR) + "/data/surfaces/surfaces.json";
    c.engine_soak_path = std::string(RG_SOURCE_DIR) + "/data/settings/engine_soak.json";
    c.job_workers = 1;
    std::string err;
    auto w = rg::make_session_weather(climate(), kLat, kLon, 0.0, {2026, 10, 14}, 12.0, 1.0, "clear", &err);
    if (!w) FAIL(err);
    c.weather = std::make_shared<const rg::SessionWeather>(std::move(*w));
    return c;
}
void run(rg::Session& s, int n) {
    for (int i = 0; i < n; ++i) s.step();
}
double air_c(rg::Session& s) { return s.world().vehicle_air(s.vehicle_id()).temperature_k - 273.15; }
ps::drivetrain::EngineThermalState thermal(rg::Session& s) { return s.world().engine_thermal_state(s.vehicle_id()); }
void cheat_air(rg::Session& s, double c) {
    rg::CustomWeather cw;
    cw.air_temp_c = c;
    std::string err;
    const auto p = rg::custom_weather_preset(cw, &err);
    REQUIRE(p);
    s.set_custom_weather(*p);
}
} // namespace

TEST_CASE("engine soak: the data file loads and rejects", "[session][thermal][weather_cheat]") {
    rg::EngineSoakSettings st;
    std::string err;
    REQUIRE(rg::load_engine_soak_settings(std::string(RG_SOURCE_DIR) + "/data/settings/engine_soak.json", st, &err));
    CHECK(st.cheat_follow_band_k == 25.0);
    CHECK_FALSE(rg::load_engine_soak_settings(std::string(RG_SOURCE_DIR) + "/data/settings/nope.json", st, &err));
    CHECK(rg::follow_air_change(-5, -5, 20, 5) == 20);
    CHECK(rg::follow_air_change(90, -5, 20, 5) == 90);
    CHECK(rg::follow_air_change(-1, -5, 20, 5) == 24);   // 4 K off: shifted
    CHECK(rg::follow_air_change(2, -5, 20, 5) == 2);     // 7 K off: not
}

TEST_CASE("engine soak: owner case - spawned at the natural air, cheat -30 C, engine follows, respawn keeps it",
          "[session][thermal][weather_cheat]") {
    rg::Session s(config());
    run(s, 30);
    const double natural = air_c(s);
    REQUIRE(natural > -10.0);
    CHECK(thermal(s).coolant_c == Catch::Approx(natural).margin(1.0));
    CHECK(thermal(s).oil_c == Catch::Approx(natural).margin(1.0));
    cheat_air(s, -30.0);
    run(s, 30);
    CHECK(air_c(s) == Catch::Approx(-30.0).margin(0.5));
    CHECK(thermal(s).coolant_c == Catch::Approx(-30.0).margin(1.0));
    CHECK(thermal(s).oil_c == Catch::Approx(-30.0).margin(1.0));
    s.request_reset_to_spawn();
    run(s, 30);
    CHECK(thermal(s).coolant_c == Catch::Approx(-30.0).margin(1.0));
    CHECK(thermal(s).oil_c == Catch::Approx(-30.0).margin(1.0));
}

TEST_CASE("engine soak: cheat in force before the first tick - a fresh spawn soaks at the cheated air",
          "[session][thermal][weather_cheat]") {
    rg::Session s(config());
    cheat_air(s, -30.0);
    run(s, 30);
    CHECK(thermal(s).coolant_c == Catch::Approx(-30.0).margin(1.0));
    CHECK(thermal(s).oil_c == Catch::Approx(-30.0).margin(1.0));
}

TEST_CASE("engine soak: a warm engine is untouched, a lump 4 K off follows, one 40 K off does not, clearing shifts back",
          "[session][thermal][weather_cheat]") {
    SECTION("warm engine") {
        rg::Session s(config());
        run(s, 30);
        s.world().set_engine_thermal_state(s.vehicle_id(), {90.0, 100.0});
        run(s, 2);
        const auto before = thermal(s);
        cheat_air(s, -30.0);
        run(s, 2);
        CHECK(thermal(s).coolant_c == Catch::Approx(before.coolant_c).margin(0.5));
        CHECK(thermal(s).oil_c == Catch::Approx(before.oil_c).margin(0.5));
    }
    SECTION("lumps judged individually, clear shifts back") {
        rg::Session s(config());
        run(s, 30);
        const double natural = air_c(s);
        s.world().set_engine_thermal_state(s.vehicle_id(), {natural + 4.0, natural + 40.0});
        run(s, 2);
        const auto before = thermal(s);
        cheat_air(s, 20.0);
        run(s, 5);
        const double delta = air_c(s) - natural;
        REQUIRE(std::abs(delta) > 3.0);
        CHECK(thermal(s).coolant_c == Catch::Approx(before.coolant_c + delta).margin(0.5));
        CHECK(thermal(s).oil_c == Catch::Approx(before.oil_c).margin(0.5));
        s.restore_normal_weather();
        run(s, 5);
        CHECK(thermal(s).coolant_c == Catch::Approx(before.coolant_c).margin(0.7));
        // The oil stays far above the air on both sides of the clear, so it never moves.
        CHECK(thermal(s).oil_c == Catch::Approx(before.oil_c).margin(0.7));
    }
}

// "Change car" builds a new Session (RgSimulation::teardown_current -> initialize). The cheat belongs to the game: the holder
// takes weather_cheat_carry() from the old Session and gives it to the new one before its first step (owner try 8).
TEST_CASE("engine soak: Change car under an active cheat - the new car soaks at the cheated air",
          "[session][thermal][weather_cheat]") {
    rg::Session::WeatherCheatCarry carry;
    {
        rg::Session old_car(config());
        run(old_car, 30);
        cheat_air(old_car, -30.0);
        run(old_car, 30);
        carry = old_car.weather_cheat_carry();
        REQUIRE_FALSE(carry.empty());
    }
    SECTION("carry handed over: the new car starts at the cheated air") {
        rg::Session s(config());
        s.restore_weather_cheat(carry); // S5: delete this line -> the car soaks at the natural air
        run(s, 30);
        CHECK(air_c(s) == Catch::Approx(-30.0).margin(0.5));
        CHECK(thermal(s).coolant_c == Catch::Approx(-30.0).margin(1.0));
        CHECK(thermal(s).oil_c == Catch::Approx(-30.0).margin(1.0));
        CHECK(s.weather_cheat_active());
    }
    SECTION("a cleared cheat is not carried") {
        rg::Session old_car(config());
        run(old_car, 5);
        cheat_air(old_car, -30.0);
        run(old_car, 5);
        old_car.restore_normal_weather();
        CHECK(old_car.weather_cheat_carry().empty());
    }
}

// Respawn / garage respawn / Change car in terrain mode: the first tick attempt is a relocation whose priming ticks step the
// World with the engine already built. The queued cheat must be applied before them (try 12). Flat mode has no priming ticks,
// so the observable is that the relocation attempt itself has put the cheat in force.
TEST_CASE("engine soak: a relocation attempt applies a queued cheat before its priming ticks",
          "[session][thermal][weather_cheat]") {
    rg::Session::WeatherCheatCarry carry;
    {
        rg::Session old_car(config());
        run(old_car, 5);
        cheat_air(old_car, -30.0);
        carry = old_car.weather_cheat_carry();
    }
    rg::Session s(config());
    s.restore_weather_cheat(carry);
    s.request_relocate(0.0, 0.0, 0.0);
    s.step(); // the relocation attempt (S6: without apply_weather_requests in finish_relocation the cheat is not yet in force)
    CHECK(s.weather_cheat_active());
    run(s, 30);
    CHECK(thermal(s).coolant_c == Catch::Approx(-30.0).margin(1.0));
    CHECK(thermal(s).oil_c == Catch::Approx(-30.0).margin(1.0));
}

// The real game's call sequence for a respawn / Change car (owner try 13): the new Session adopts the carried cheat, and in the
// same frames the sky controller's WeatherSync sends the clock and the NATURAL weather (set_environment_clock + set_weather).
// Neither may undo the cheat, whether the clock lands forwards, backwards or on a later day.
TEST_CASE("engine soak: respawn call sequence - carry, then the sync's clock and natural weather", "[session][thermal][weather_cheat]") {
    rg::Session::WeatherCheatCarry carry;
    {
        rg::Session old_car(config());
        run(old_car, 5);
        cheat_air(old_car, -30.0);
        carry = old_car.weather_cheat_carry();
    }
    for (const double env_s : {0.0, 3.0 * 3600.0, 20.0 * 86400.0 + 7200.0}) {
        DYNAMIC_SECTION("clock jump to env_s " << env_s) {
            rg::Session s(config());
            s.restore_weather_cheat(carry);
            rg::CustomWeather natural;
            natural.air_temp_c = 5.0;
            std::string err;
            const auto preset = rg::custom_weather_preset(natural, &err);
            REQUIRE(preset);
            s.set_environment_clock(env_s, -1, 24.0);
            s.set_weather(*preset, 1.0);
            run(s, 3);
            CHECK(thermal(s).coolant_c == Catch::Approx(-30.0).margin(1.0));
            run(s, 120);
            CHECK(air_c(s) == Catch::Approx(-30.0).margin(0.5));
            CHECK(thermal(s).oil_c == Catch::Approx(-30.0).margin(1.0));
            CHECK(s.weather_cheat_active());
        }
    }
}

// Owner try 14: "I loaded the game, have my car at ambient and change the temperature - the engine does not follow". The ICE idles
// from the spawn, so after a couple of minutes the lumps sit a few K above the air: outside the old 5 K band, inside the 25 K one.
TEST_CASE("engine soak: an idling car a few minutes after spawn still follows the panel's cheat",
          "[session][thermal][weather_cheat]") {
    rg::Session s(config());
    run(s, 240 * 150); // 2.5 min of idling at the natural air
    const auto idle = thermal(s);
    const double natural = air_c(s);
    REQUIRE(idle.coolant_c - natural > 6.0); // S7: a 5 K band would not have moved it
    REQUIRE(idle.coolant_c - natural < 20.0);
    cheat_air(s, -30.0);
    run(s, 5);
    const double delta = air_c(s) - natural;
    CHECK(delta < -40.0);
    CHECK(thermal(s).coolant_c == Catch::Approx(idle.coolant_c + delta).margin(1.5));
    CHECK(thermal(s).oil_c == Catch::Approx(idle.oil_c + delta).margin(1.5));
    CHECK(thermal(s).coolant_c < -20.0);
}

// Owner try 15 log: the menu's temperature slider reaches the Session as a plain weather PRESET (WeatherSync -> set_weather, a 1 s
// ramp), never as a cheat (cheat_active stayed 0, no shift). An engine at ambient must follow that too, tick by tick while it ramps.
TEST_CASE("engine soak: the menu slider's preset request moves an engine at ambient", "[session][thermal][weather_cheat]") {
    rg::Session s(config());
    run(s, 240 * 60);
    const auto before = thermal(s);
    const double natural = air_c(s);
    rg::CustomWeather w;
    w.air_temp_c = -30.0;
    std::string err;
    const auto preset = rg::custom_weather_preset(w, &err);
    REQUIRE(preset);
    s.set_weather(*preset, 1.0); // what WeatherSync sends for a temperature change
    run(s, 240 * 4);
    CHECK_FALSE(s.weather_cheat_active());
    const double delta = air_c(s) - natural;
    REQUIRE(delta < -40.0);
    CHECK(thermal(s).coolant_c == Catch::Approx(before.coolant_c + delta).margin(2.0)); // S8: no follow on a preset request
    CHECK(thermal(s).oil_c == Catch::Approx(before.oil_c + delta).margin(2.0));
    SECTION("a warm engine keeps its heat") {
        rg::Session w2(config());
        run(w2, 30);
        w2.world().set_engine_thermal_state(w2.vehicle_id(), {90.0, 100.0});
        run(w2, 2);
        w2.set_weather(*preset, 1.0);
        run(w2, 240 * 4);
        CHECK(thermal(w2).coolant_c > 80.0);
    }
}
