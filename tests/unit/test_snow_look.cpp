// rg/snow_look.h: data/world/snow_look.json, physics snow pack (mm) -> what the ground shows, per look class.
//
//  SL1  the shipped config loads; 0 mm shows nothing
//  SL2  cover rises with depth, a field turns white earlier than a road, the road keeps bare wheel paths
//  SL3  the deep look only starts past the white cover: 20 mm and 100 mm differ
//  SL3b wheel paths fade between 2 and 10 mm, soft edge / wet-dark / packed-snow constants
//  SL4  slush needs snow, a wet film and air above the threshold
//  SL5  the loader refuses bad curves and unknown keys
//
// Recorded sabotage: forcing SnowLook::deep to 0 in snow_look() (core/src/snow_look.cpp) fails SL3 (deep, relief_scale,
// soften and albedo checks at 100 mm vs 20 mm); reverted. Second sabotage: the road tracks curve switching off at 2 mm
// ([[0,1],[2,0.9],[2.01,0]]) fails SL3b (the 6 mm and 10 mm fade checks); reverted.
// Recorded sabotage: surface_look_input() taking ground_snow_mm from wheel_snow_mm (the old bug) fails SL6 (ground cover
// 0.19 instead of 1, deep 0, and the thawed meadow takes the car's 60 mm).

#include "rg/session.h"
#include "rg/snow_look.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <string>

namespace {
rg::SnowLookConfig load() {
    std::string err;
    auto c = rg::load_snow_look_config(std::string(RG_SOURCE_DIR) + "/data/world/snow_look.json", &err);
    INFO(err);
    REQUIRE(c);
    return *c;
}
} // namespace

TEST_CASE("snow look: bare ground shows nothing", "[snow_look]") {
    const auto c = load();
    for (const auto* cls : {&c.ground, &c.road}) {
        const auto l = rg::snow_look(*cls, c, 0.0, 0.0, -5.0);
        CHECK(l.cover == 0.0);
        CHECK(l.deep == 0.0);
        CHECK(l.slush == 0.0);
        CHECK(l.relief_scale == 1.0);
        const auto bad = rg::snow_look(*cls, c, NAN, NAN, NAN);
        CHECK(bad.cover == 0.0);
    }
}

TEST_CASE("snow look: depth drives cover, field and road differ", "[snow_look]") {
    const auto c = load();
    const auto g2 = rg::snow_look(c.ground, c, 2.0, 0, -5), r2 = rg::snow_look(c.road, c, 2.0, 0, -5);
    CHECK(g2.cover > 0.8);
    CHECK(r2.cover < g2.cover - 0.2);
    CHECK(r2.tracks > 0.8);                       // wheel paths still show on a road
    CHECK(g2.tracks == 0.0);                      // fields have none
    const auto r20 = rg::snow_look(c.road, c, 20.0, 0, -5);
    CHECK(r20.cover == Catch::Approx(1.0));
    CHECK(r20.tracks == Catch::Approx(0.0));
    double prev = -1;
    for (double mm : {0.0, 0.1, 0.5, 2.0, 5.0, 20.0, 100.0}) {
        const double v = rg::snow_look(c.ground, c, mm, 0, -5).cover;
        CHECK(v >= prev);
        prev = v;
    }
}

TEST_CASE("snow look: deep snow looks different from a white cover", "[snow_look]") {
    const auto c = load();
    const auto a = rg::snow_look(c.ground, c, 20.0, 0, -5), b = rg::snow_look(c.ground, c, 100.0, 0, -5);
    CHECK(a.cover == 1.0);
    CHECK(b.cover == 1.0);
    CHECK(b.deep > a.deep + 0.3);
    CHECK(b.relief_scale < a.relief_scale);
    CHECK(b.soften > a.soften);
    CHECK(b.albedo[2] > a.albedo[2]);
}

TEST_CASE("snow look: wheel paths fade out gradually and packed snow is brighter", "[snow_look]") {
    const auto c = load();
    const double t2 = rg::snow_look(c.road, c, 2.0, 0, -5).tracks, t6 = rg::snow_look(c.road, c, 6.0, 0, -5).tracks,
                 t10 = rg::snow_look(c.road, c, 10.0, 0, -5).tracks, t14 = rg::snow_look(c.road, c, 14.0, 0, -5).tracks;
    CHECK(t2 > 0.8);
    CHECK((t6 < t2 && t6 > t10));                 // a gradual fade, not a switch
    CHECK((t10 > 0.05 && t10 < 0.4));
    CHECK(t14 == 0.0);
    // Packed snow on a road is brighter than the dusted ground class and carries a fine texture; the paths are wet dark, not black.
    const auto road = rg::snow_look(c.road, c, 20.0, 0, -5), ground = rg::snow_look(c.ground, c, 2.0, 0, -5);  // the dusted verge
    CHECK(road.albedo[0] >= ground.albedo[0] + 0.02);
    CHECK(road.albedo[2] > road.albedo[0]);       // blue-grey tint
    const auto s = rg::snow_look_static(c.road);
    CHECK(s[3] > 0.0);                            // fine noise
    CHECK((s[4] > 0.12 && s[4] < 0.35));          // track albedo: wet dark, not near-black
    CHECK(s[0] >= 0.15);                          // soft edges: falloff half width 15-25 cm
    CHECK(s[0] <= 0.25);
    CHECK(s[1] > 0.0);                            // wander
}

TEST_CASE("snow look: slush needs snow, water and mild air", "[snow_look]") {
    const auto c = load();
    CHECK(rg::snow_look(c.road, c, 2.0, 1.0, 1.0).slush == 1.0);
    CHECK(rg::snow_look(c.road, c, 2.0, 1.0, -8.0).slush == 0.0);   // frozen: no slush
    CHECK(rg::snow_look(c.road, c, 0.0, 1.0, 1.0).slush == 0.0);    // no snow: just a wet road
    CHECK(rg::snow_look(c.road, c, 2.0, 0.0, 1.0).slush == 0.0);    // no film
    const auto s = rg::snow_look(c.road, c, 2.0, 1.0, 1.0), d = rg::snow_look(c.road, c, 2.0, 0.0, 1.0);
    CHECK(s.roughness < d.roughness);
    CHECK(s.albedo[0] < d.albedo[0]);
    const auto p = rg::snow_look_pack(s);
    CHECK(p[0] == Catch::Approx(float(s.cover)));
    CHECK(p[7] == Catch::Approx(float(s.roughness)));
}

TEST_CASE("snow look: loader refuses bad files", "[snow_look]") {
    const std::string dir = std::string(RG_SOURCE_DIR) + "/out/test_tmp";
    std::filesystem::create_directories(dir);
    const std::string path = dir + "/snow_look_bad.json";
    std::string err;
    auto write = [&](const std::string& body) {
        std::ofstream(path, std::ios::binary) << body;
        err.clear();
        return rg::load_snow_look_config(path, &err);
    };
    auto cls = [](const std::string& cover) { return R"({"cover": )" + cover + R"(, "deep": [[0, 0]]})"; };
    auto doc = [&](const std::string& cover, const std::string& extra = "") {
        return R"({"format": "rg.snow_look/1", )" + extra + R"("ground": )" + cls(cover) + R"(, "road": )" + cls("[[0, 0], [1, 1]]") + "}";
    };
    CHECK(write(doc("[[0, 0], [1, 1]]")));
    CHECK_FALSE(write(doc("[]")));
    CHECK_FALSE(write(doc("[[1, 0], [1, 1]]")));      // not ascending
    CHECK_FALSE(write(doc("[[0, 0], [1, 1.5]]")));    // value > 1
    CHECK_FALSE(write(doc("[[0, 0], [1, 1]]", R"("bogus": 1, )")));
    CHECK(err.find("bogus") != std::string::npos);
    CHECK_FALSE(rg::load_snow_look_config(path + ".missing", &err));
}

// The bug the owner saw: every meadow took the snow of the surface under wheel 0.
TEST_CASE("snow look: the ground shows the ground class's snow, not the snow under the car", "[snow_look]") {
    const rg::SnowLookConfig c = load();
    rg::WeatherSnapshot w;
    w.installed = true;
    w.air_temp_c = 0.5;
    // The car stands on a cleared, salted, wet road; deep snow lies on the grass.
    w.wheel_surface = "road_t1";
    w.wheel_snow_mm = 0.2;
    w.wheel_water_mm = 1.0;
    w.road_tier_snow_mm[0] = 0.2;
    w.road_tier_water_mm[0] = 1.0;
    w.ground_snow_mm = 60.0;
    {
        const rg::SurfaceLookInput in = rg::surface_look_input(w);
        const auto ground = rg::snow_look(c.ground, c, in.ground_snow_mm, in.ground_water_mm, in.air_temp_c);
        CHECK(ground.cover == 1.0);
        CHECK(ground.deep > 0.4);
        CHECK(ground.slush == 0.0); // the road's wet film does not turn the meadows to slush
        CHECK(in.tier_snow_mm[0] == 0.2);
        CHECK(in.tier_water_mm[0] == 1.0);
        CHECK(in.wheel_water_mm == 1.0); // the wet film / puddle look still follows the car
    }
    // The other way round: deep snow under the car, a thawed meadow. The meadow stays bare.
    w.wheel_snow_mm = 60.0;
    w.ground_snow_mm = 0.0;
    const rg::SurfaceLookInput in = rg::surface_look_input(w);
    CHECK(rg::snow_look(c.ground, c, in.ground_snow_mm, in.ground_water_mm, in.air_temp_c).cover == 0.0);
}
