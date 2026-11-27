// FARM-7: soft ground in rg::Session (rg/soil_bearing.h, data/soil_bearing.json). Tag [soil].
// Hard ground is untouched (hash equal with and without the source), soft ground sinks the wheels and wet ground sinks them deeper,
// the compaction resistance slows a coasting car, worker counts agree, and the loader rejects a broken file.
//
// Recorded sabotage: S1 - bearing() without the `!cls.soft` guard (every class soft) -> asphalt wheels sink (mean sinkage 0.0200 m) and the
// state hash moves; both S1 checks fail. S2-S4 compare against the no-source run, so a source that does nothing fails them.
#include "rg/climate.h"
#include "rg/session.h"
#include "rg/soil_bearing.h"
#include "rg/world_config.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdio>
#include <fstream>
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
std::string soil_path() { return std::string(RG_SOURCE_DIR) + "/data/soil_bearing.json"; }

rg::SessionConfig soil_config(const std::string& weather_id, const std::string& ground, bool soil, unsigned workers = 0, double speed = 0.0) {
    rg::SessionConfig config;
    config.vehicle_json_path = std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/vehicles/car_sedan.json";
    config.surface_table_path = std::string(RG_SOURCE_DIR) + "/data/surfaces/surfaces.json";
    config.job_workers = workers;
    config.chassis_initial_velocity = ps::Vec3{speed, 0.0, 0.0};
    if (soil) config.soil_bearing_path = soil_path();
    std::string err;
    auto w = rg::make_session_weather(climate(), kLat, kLon, 0.0, {2026, 10, 14}, 12.0, 1.0, weather_id, &err);
    if (!w) FAIL(err);
    w->ground_surface = ground;
    config.weather = std::make_shared<const rg::SessionWeather>(std::move(*w));
    return config;
}
void soak_one_hour(rg::Session& s) {
    const auto p = rg::env_clock_point({2026, 10, 14}, 13.0, kLon);
    s.set_environment_clock(p.env_s, p.day_index, 1.0);
    for (int i = 0; i < 5; ++i) s.step();
}
double mean_sinkage(rg::Session& s) {
    double sum = 0.0;
    const std::size_t n = s.world().vehicle_wheel_count(s.vehicle_id());
    for (std::size_t i = 0; i < n; ++i) sum += s.world().wheel_soil_sinkage(s.vehicle_id(), i);
    return sum / static_cast<double>(n);
}
double settle_sinkage(const std::string& weather, const std::string& ground, bool soil) {
    rg::Session s(soil_config(weather, ground, soil));
    soak_one_hour(s);
    for (int i = 0; i < 240; ++i) s.step();
    return mean_sinkage(s);
}
// Speed lost coasting from 15 m/s for 4 s (no throttle, no brake): the rolling and compaction drag.
double coast_speed_loss(const std::string& weather, const std::string& ground, bool soil) {
    rg::Session s(soil_config(weather, ground, soil, 0, 15.0));
    soak_one_hour(s);
    const double v0 = s.world().get_motion(s.chassis_body()).linear.length();
    for (int i = 0; i < 240 * 4; ++i) s.step();
    return v0 - s.world().get_motion(s.chassis_body()).linear.length();
}
std::string write_temp(const std::string& name, const std::string& text) {
    const std::string p = std::string(RG_SOURCE_DIR) + "/out/" + name;
    std::ofstream(p, std::ios::binary) << text;
    return p;
}
} // namespace

TEST_CASE("soil S1: hard ground is bit-identical with and without the source", "[soil]") {
    rg::Session a(soil_config("rain", "asphalt", false));
    rg::Session b(soil_config("rain", "asphalt", true));
    soak_one_hour(a);
    soak_one_hour(b);
    for (int i = 0; i < 480; ++i) { a.step(); b.step(); }
    CHECK(a.world().state_hash() == b.world().state_hash());
    CHECK(mean_sinkage(b) == 0.0);
}

TEST_CASE("soil S2: dirt sinks the wheels and rain sinks them deeper", "[soil]") {
    const double dry = settle_sinkage("clear", "dirt", true);
    const double wet = settle_sinkage("rain", "dirt", true);
    const double none = settle_sinkage("rain", "dirt", false);
    std::printf("  soil S2: mean sinkage dry dirt %.4f m, wet dirt %.4f m, no source %.4f m\n", dry, wet, none);
    CHECK(none == 0.0);
    CHECK(dry > 0.0);
    CHECK(wet > dry * 1.2);
}

TEST_CASE("soil S3: the compaction resistance slows a coasting car, more on wet dirt", "[soil]") {
    const double hard = coast_speed_loss("rain", "dirt", false);
    const double dry = coast_speed_loss("clear", "dirt", true);
    const double wet = coast_speed_loss("rain", "dirt", true);
    std::printf("  soil S3: speed lost in 4 s from 15 m/s: no source %.3f, dry dirt %.3f, wet dirt %.3f m/s\n", hard, dry, wet);
    CHECK(dry > hard);
    CHECK(wet > dry);
}

TEST_CASE("soil S4: 1 and 4 workers agree on soft ground", "[soil][determinism]") {
    auto run = [](unsigned w) {
        rg::Session s(soil_config("rain", "dirt", true, w, 10.0));
        soak_one_hour(s);
        for (int i = 0; i < 480; ++i) s.step();
        return s.world().state_hash();
    };
    CHECK(run(1) == run(4));
}

TEST_CASE("soil S5: the table is wetter-softer and every class is named in the surface table", "[soil]") {
    rg::SoilBearingConfig c;
    std::string err;
    REQUIRE(rg::load_soil_bearing_config(soil_path(), c, &err));
    for (const char* name : {"dirt", "field", "grass", "compacted", "gravel", "sand"}) CHECK(c.surfaces.count(name) == 1);
    CHECK(c.surfaces.count("asphalt") == 0);
    const auto firm = c.table.at(ps::machine::SoilTexture::Medium, 0.5);
    const auto wet = c.table.at(ps::machine::SoilTexture::Medium, 1.6);
    CHECK(firm.valid);
    CHECK(wet.kphi < firm.kphi);
    CHECK(wet.cohesion_pa < firm.cohesion_pa);
    CHECK(c.table.at(ps::machine::SoilTexture::Medium, 0.5, 1.0).kphi > 50.0 * firm.kphi); // road-packed is much stiffer than loose
    // soil_bearing.h's law: the wetter parameters sink a loaded wheel deeper.
    const auto rf = ps::machine::wheel_soil_response(firm, 4000.0, 0.225, 0.32);
    const auto rw = ps::machine::wheel_soil_response(wet, 4000.0, 0.225, 0.32);
    CHECK(rw.sinkage_m > rf.sinkage_m);
}

TEST_CASE("soil S6: the loader rejects a broken file", "[soil][io]") {
    rg::SoilBearingConfig c;
    std::string err;
    CHECK_FALSE(rg::load_soil_bearing_config(std::string(RG_SOURCE_DIR) + "/out/no_such_soil.json", c, &err));
    CHECK_FALSE(rg::load_soil_bearing_config(write_temp("soil_bad_format.json", "{\"format\":\"nope/1\"}"), c, &err));
    CHECK(err.find("format") != std::string::npos);
    CHECK_FALSE(rg::load_soil_bearing_config(write_temp("soil_not_json.json", "{{"), c, &err));
    // an unknown texture
    std::ifstream in(soil_path(), std::ios::binary);
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto at = text.find("\"medium\",");
    REQUIRE(at != std::string::npos);
    text.replace(at, 8, "\"clayey\"");
    CHECK_FALSE(rg::load_soil_bearing_config(write_temp("soil_bad_texture.json", text), c, &err));
    CHECK(err.find("texture") != std::string::npos);
}

// Calibration table (step 6b): sinkage and TOTAL rolling resistance (the surface table's crr + the soil part) on dry and wet dirt, grass and field.
// soil crr = (coasting loss - loss without a source) / (g x 4 s), a mean over 15 -> ~10 m/s. Sources: Wong, Theory of Ground Vehicles 4th ed. Table 1.3 -
// hard-packed dirt/gravel road 0.03-0.05, firm sod 0.06-0.10, loose sand 0.15-0.30; surfaces.json crr dirt 0.04 / grass 0.08 / field 0.09 already hold the dry
// values, so the dry soil part of a packed class must be ~0 and the wetness adds the visible effect. Bands are wide: they catch a class drifting back to a
// ploughed field or a road turning into a bog, not a fitted number.
TEST_CASE("soil S7: unpaved roads are not ploughed fields, wet ground still bites", "[soil][calibration]") {
    struct Row { const char* ground; double surf_crr; double dry_sink = 0, wet_sink = 0, dry_soil = 0, wet_soil = 0; };
    Row rows[3] = {Row{"dirt", 0.04}, Row{"grass", 0.08}, Row{"field", 0.09}};
    for (Row& r : rows) {
        r.dry_sink = settle_sinkage("clear", r.ground, true);
        r.wet_sink = settle_sinkage("rain", r.ground, true);
        r.dry_soil = (coast_speed_loss("clear", r.ground, true) - coast_speed_loss("clear", r.ground, false)) / (9.81 * 4.0);
        r.wet_soil = (coast_speed_loss("rain", r.ground, true) - coast_speed_loss("rain", r.ground, false)) / (9.81 * 4.0);
        std::printf("  soil S7: %-5s sinkage dry %5.2f mm wet %5.2f mm | soil crr dry %.3f wet %.3f | total crr (surface %.3f + soil) dry %.3f wet %.3f\n", r.ground,
                    r.dry_sink * 1000.0, r.wet_sink * 1000.0, r.dry_soil, r.wet_soil, r.surf_crr, r.surf_crr + r.dry_soil, r.surf_crr + r.wet_soil);
    }
    // dirt: dry total inside Wong's hard-packed road 0.03-0.05 (soil part <= 0.01 incl. the coasting measurement's noise), wet clearly heavier
    CHECK(rows[0].dry_sink < 0.003);
    CHECK(rows[0].dry_soil < 0.01);
    CHECK(rows[0].surf_crr + rows[0].dry_soil < 0.055);
    CHECK(rows[0].wet_sink > rows[0].dry_sink + 0.001);
    CHECK(rows[0].wet_soil > rows[0].dry_soil + 0.015);
    // grass: dry total inside Wong's firm sod 0.06-0.10
    CHECK(rows[1].surf_crr + rows[1].dry_soil < 0.10);
    CHECK(rows[1].wet_soil > rows[1].dry_soil + 0.015);
    // field: loose, the farm's numbers; heavy dry, heavier wet
    CHECK(rows[2].dry_sink > 0.01);
    CHECK(rows[2].wet_sink > rows[2].dry_sink * 1.5);
    CHECK(rows[2].wet_soil > rows[2].dry_soil);
}
