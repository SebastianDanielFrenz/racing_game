// rg/crops.h: deterministic crop choice, rotation by harvest year, growth
// stage (BBCH) and ground state by date, OSM crop=* override, fixed calendars,
// row direction, and data/world/crops.json (rg.crops/2, fields plan F2).
//
// Recorded sabotages (fields F2; each failed the named case, then reverted):
//   C1 crops.cpp field_hash hashes field_id >> 16 (the OSM id only) -> "two pieces of one block are two fields"
//   C2 crops.cpp the BBCH holds the stage's bbch (no ramp to bbch_to) -> "the BBCH ramps through a stage to its bbch_to"
#include "rg/crops.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>

namespace {
rg::CropConfig config() {
    std::string err;
    auto c = rg::load_crop_config(std::string(RG_SOURCE_DIR) + "/data/world/crops.json", &err);
    INFO(err);
    REQUIRE(c);
    return *c;
}
std::uint64_t field_with(const rg::CropConfig& c, const std::string& crop, int year) {
    for (std::uint64_t id = 1; id < 100000; ++id)
        if (rg::rotation_crop(c, id, year)->id == crop) return id;
    FAIL("no field found");
    return 0;
}
} // namespace

TEST_CASE("crops: data/world/crops.json loads", "[crops]") {
    const auto c = config();
    CHECK(c.crops.size() >= 10);
    CHECK(c.find("canola") == c.find("winter_rapeseed")); // alias
    std::string err;
    CHECK_FALSE(rg::load_crop_config(std::string(RG_SOURCE_DIR) + "/data/world/missing.json", &err));
    CHECK_FALSE(err.empty());
}

TEST_CASE("crops: same field, seed and date always give the same look", "[crops]") {
    const auto c = config();
    for (std::uint64_t id : {1ull, 42ull, 123456789ull, 4611686498330411008ull}) {
        const auto a = rg::field_look(c, id, "farmland", "", {2027, 6, 1});
        const auto b = rg::field_look(c, id, "farmland", "", {2027, 6, 1});
        REQUIRE(a);
        CHECK(a->crop_id == b->crop_id);
        CHECK(a->stage_id == b->stage_id);
        CHECK(a->bbch == b->bbch);
    }
    // Another seed changes the layout.
    auto other = c;
    other.world_seed += 1;
    int differ = 0;
    for (std::uint64_t id = 1; id <= 200; ++id)
        differ += rg::rotation_crop(c, id, 2027)->id != rg::rotation_crop(other, id, 2027)->id;
    CHECK(differ > 50);
}

TEST_CASE("crops: a field rotates by harvest year", "[crops]") {
    const auto c = config();
    const auto id = field_with(c, "winter_rapeseed", 2027);
    // The 3-crop rotation rapeseed -> wheat -> barley is the only one with rapeseed.
    CHECK(rg::rotation_crop(c, id, 2028)->id == "winter_wheat");
    CHECK(rg::rotation_crop(c, id, 2029)->id == "winter_barley");
    CHECK(rg::rotation_crop(c, id, 2030)->id == "winter_rapeseed");
}

TEST_CASE("crops: winter wheat through its season, sown before the harvest year", "[crops]") {
    const auto c = config();
    const auto id = field_with(c, "winter_wheat", 2027);
    struct Row {
        rg::CivilDate date;
        const char* stage;
    };
    for (const Row& r : {Row{{2026, 11, 15}, "emerged"}, Row{{2027, 3, 20}, "tillering"}, Row{{2027, 6, 10}, "heading"},
                         Row{{2027, 7, 25}, "ripe"}, Row{{2027, 8, 12}, "stubble"}}) {
        const auto look = rg::field_look(c, id, "farmland", "", r.date);
        REQUIRE(look);
        INFO(r.date.year << "-" << r.date.month << "-" << r.date.day);
        CHECK(look->crop_id == "winter_wheat");
        CHECK(look->harvest_year == 2027);
        CHECK(look->stage_id == r.stage);
    }
    const auto heading = rg::field_look(c, id, "farmland", "", {2027, 6, 10});
    CHECK(heading->has_crop);
    CHECK(heading->bbch >= 51.0);
    CHECK(heading->bbch <= 75.0);
    CHECK(heading->look == "winter_wheat");
    const auto stubble = rg::field_look(c, id, "farmland", "", {2027, 8, 12});
    CHECK_FALSE(stubble->has_crop);
    CHECK(stubble->straw > 0.5);
    // After the season end the field belongs to the next crop of its rotation.
    const auto autumn = rg::field_look(c, id, "farmland", "", {2027, 10, 15});
    CHECK(autumn->harvest_year == 2028);
    CHECK(autumn->crop_id == rg::rotation_crop(c, id, 2028)->id);
}

TEST_CASE("crops: crop=* tag, fixed calendars, unknown landuse", "[crops]") {
    const auto c = config();
    const auto maize = rg::field_look(c, 7, "farmland", "maize", {2027, 8, 1});
    REQUIRE(maize);
    CHECK(maize->crop_id == "maize");
    CHECK(maize->stage_id == "tall");
    CHECK(maize->bbch >= 65.0);
    CHECK(maize->look == "grain_maize");
    CHECK(maize->row_spacing_m == 0.75);
    const auto meadow = rg::field_look(c, 7, "meadow", "", {2027, 5, 25});
    REQUIRE(meadow);
    CHECK(meadow->crop_id == "meadow");
    CHECK(meadow->stage_id == "tall");
    CHECK(rg::field_look(c, 7, "vineyard", "", {2027, 10, 5})->stage_id == "harvest");
    CHECK_FALSE(rg::field_look(c, 7, "industrial", "", {2027, 5, 25}));
    // An unknown crop tag falls back to the rotation.
    CHECK(rg::field_look(c, 7, "farmland", "quinoa", {2027, 6, 1})->crop_id == rg::field_look(c, 7, "farmland", "", {2027, 6, 1})->crop_id);
}

TEST_CASE("crops: crop shares follow the rotation weights", "[crops]") {
    const auto c = config();
    std::map<std::string, int> count;
    const int n = 20000;
    for (std::uint64_t id = 1; id <= static_cast<std::uint64_t>(n); ++id) ++count[rg::rotation_crop(c, id, 2027)->id];
    const double wheat = double(count["winter_wheat"]) / n;
    CHECK(wheat > 0.25);
    CHECK(wheat < 0.45);
    CHECK(count["maize"] > 0);
    CHECK(count["sugar_beet"] > 0);
}

TEST_CASE("crops: row direction is the longest edge", "[crops]") {
    CHECK(rg::field_row_angle_deg({{0, 0}, {100, 0}, {100, 20}, {0, 20}}) == 0.0);
    const double a = rg::field_row_angle_deg({{0, 0}, {10, 10}, {5, 60}, {-5, 50}});
    CHECK(a > 90.0);  // edge (10,10)->(5,60) points up-left: ~95.7 deg
    CHECK(a < 100.0);
    CHECK(rg::field_row_angle_deg({{0, 0}}) == 0.0);
}

TEST_CASE("crops: the BBCH ramps through a stage to its bbch_to", "[crops][fields]") {
    auto c = config();
    c.date_jitter_days = 0; // exact days
    const auto id = field_with(c, "winter_wheat", 2027);
    // ripening starts on day 172 (21 June) at BBCH 75 and reaches 89 when "ripe" starts on day 195 (14 July).
    const auto start = rg::field_look(c, id, "farmland", "", {2027, 6, 21});
    REQUIRE(start);
    CHECK(start->stage_id == "ripening");
    CHECK(start->bbch == 75.0);
    const auto mid = rg::field_look(c, id, "farmland", "", {2027, 7, 3}); // day 184: 12 of 23 days
    CHECK(mid->bbch == 75.0 + 14.0 * 12.0 / 23.0);
    const auto ripe = rg::field_look(c, id, "farmland", "", {2027, 7, 14});
    CHECK(ripe->stage_id == "ripe");
    CHECK(ripe->bbch == 89.0); // "ripe" holds its BBCH (no bbch_to)
    // Across New Year: "emerged" (day 300, BBCH 11) runs to "tillering" (day 60, BBCH 21), 125 days.
    const auto winter = rg::field_look(c, id, "farmland", "", {2027, 1, 1}); // day 1: 66 days in
    CHECK(winter->stage_id == "emerged");
    CHECK(winter->bbch == 11.0 + 10.0 * 66.0 / 125.0);
    // A stage without a crop: no BBCH, the ground state of the data (stubble from day 215 until the season ends on 235).
    const auto stubble = rg::field_look(c, id, "farmland", "", {2027, 8, 8});
    CHECK(stubble->stage_id == "stubble");
    CHECK_FALSE(stubble->has_crop);
    CHECK(stubble->bbch == 0.0);
    CHECK(stubble->rough == 0.0);
    CHECK(stubble->straw == 0.8);
}

TEST_CASE("crops: two pieces of one block are two fields", "[crops][fields]") {
    const auto c = config();
    // g2m::pack_field_id puts the piece in the low bits: ids differing only there must not share one crop sequence.
    int differ = 0;
    for (std::uint64_t osm = 1; osm <= 200; ++osm) {
        const std::uint64_t base = osm << 16;
        differ += rg::rotation_crop(c, base, 2027)->id != rg::rotation_crop(c, base + 1, 2027)->id;
    }
    CHECK(differ > 50);
}

TEST_CASE("crops: the loader rejects rg.crops/1 and malformed stages", "[crops][fields]") {
    const auto dir = std::filesystem::temp_directory_path() / "rg_test_crops";
    std::filesystem::create_directories(dir);
    const auto write = [&](const std::string& name, const std::string& stage) {
        const auto p = dir / name;
        std::ofstream(p) << R"({"format": "rg.crops/2", "world_seed": 1, "date_jitter_days": 0, "crops": [{"id": "a", "label": "A",
            "row_spacing_m": 0.1, "season_end_doy": 200, "stages": [)" << stage << R"(]}], "rotations": [{"weight": 1, "sequence": ["a"]}]})";
        return p.string();
    };
    std::string err;
    CHECK(rg::load_crop_config(write("ok.json", R"({"id": "s", "start_doy": 10, "bbch": 10, "bbch_to": 20, "rough": 0.3})"), &err));
    INFO(err);
    CHECK_FALSE(rg::load_crop_config(write("rgb.json", R"({"id": "s", "start_doy": 10, "rgb": [0.1, 0.2, 0.3]})"), &err));
    CHECK(err.find("unknown key rgb") != std::string::npos);
    CHECK_FALSE(rg::load_crop_config(write("to.json", R"({"id": "s", "start_doy": 10, "bbch_to": 20})"), &err));
    CHECK_FALSE(rg::load_crop_config(write("range.json", R"({"id": "s", "start_doy": 10, "bbch": 120})"), &err));
    CHECK_FALSE(rg::load_crop_config(write("rough.json", R"({"id": "s", "start_doy": 10, "rough": 1.5})"), &err));
    const auto old = dir / "old.json";
    std::ofstream(old) << R"({"format": "rg.crops/1", "world_seed": 1, "date_jitter_days": 0})";
    CHECK_FALSE(rg::load_crop_config(old.string(), &err));
    CHECK(err.find("rg.crops/2") != std::string::npos);
}
