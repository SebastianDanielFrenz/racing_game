// rg/snow_look.h: data/world/snow_look.json, physics snow pack (mm) -> what the ground shows, per look class.
//
//  SL1  the shipped config loads; 0 mm shows nothing
//  SL2  cover rises with depth, a field turns white earlier than a road, the road keeps bare wheel paths
//  SL3  the deep look only starts past the white cover: 20 mm and 100 mm differ
//  SL4  slush needs snow, a wet film and air above the threshold
//  SL5  the loader refuses bad curves and unknown keys
//
// Recorded sabotage: forcing SnowLook::deep to 0 in snow_look() (core/src/snow_look.cpp) fails SL3 (deep, relief_scale,
// soften and albedo checks at 100 mm vs 20 mm); reverted.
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
