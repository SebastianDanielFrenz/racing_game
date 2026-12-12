#define _CRT_SECURE_NO_WARNINGS
// test_terrain_source.cpp - RACE-18: "terrain.source" (game_carve | carved) and the release that always holds g2m.terrain.carved.
//
// With roads on, the release holds the carved layer, so the service's height() serves CARVED heights. game_carve must keep carving the
// RAW DEM itself, so it reads g2m.terrain.height through raw_tile + decode (WorldTerrain::raw_height_tile). TS1 pins the config key;
// TS2 (real data, needs RG_G2M_HOME) pins that raw_height_tile of a roads-on terrain is bit-identical to height() of a roads-off one
// (a release without the carved layer, i.e. exactly what game_carve read before this change) on three areas, and that a neighbour
// tile differs (negative control).
//
// Recorded sabotages:
//   TS1: the "carved" branch of the loader flipped to false -> "source carved sets the flag" fails.
//   TS2: raw_height_tile returning service_->height() (the carved tile) -> "raw == roads-off height()" fails on every tile that has a
//        road in it (home and A5 areas), measured 2026-12-12; decode skipping the header height_offset -> every tile differs.
#include "rg/world_config.h"
#include "rg/world_terrain.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdlib>
#include <filesystem>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

namespace {
std::string read_all(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}
std::string write_config_with(const std::string& extra, const std::string& name) {
    std::string text = read_all(std::string(RG_SOURCE_DIR) + "/data/world/world_config.json");
    const std::string anchor = "\"render_classes\": \"none\",";
    const auto at = text.find(anchor);
    REQUIRE(at != std::string::npos);
    text.insert(at + anchor.size(), " " + extra + ",");
    const std::string out = std::string(RG_SOURCE_DIR) + "/data/world/_" + name; // beside the shipped config: its relative paths resolve the same
    std::filesystem::remove(out);
    std::ofstream(out, std::ios::binary) << text;
    return out;
}
} // namespace

TEST_CASE("TS1 terrain.source parses: default game_carve, carved, anything else rejected", "[terrain_source][io]") {
    std::string error;
    auto base = rg::load_world_config(std::string(RG_SOURCE_DIR) + "/data/world/world_config.json", &error);
    REQUIRE(base);
    CHECK_FALSE(base->terrain_source_carved);
    auto carved = rg::load_world_config(write_config_with("\"terrain\": {\"source\": \"carved\"}", "ts1_carved.json"), &error);
    INFO(error);
    REQUIRE(carved);
    CHECK(carved->terrain_source_carved);
    auto game = rg::load_world_config(write_config_with("\"terrain\": {\"source\": \"game_carve\"}", "ts1_game.json"), &error);
    REQUIRE(game);
    CHECK_FALSE(game->terrain_source_carved);
    CHECK_FALSE(rg::load_world_config(write_config_with("\"terrain\": {\"source\": \"bogus\"}", "ts1_bad.json"), &error));
    CHECK(error.find("terrain") != std::string::npos);
    for (const char* n : {"ts1_carved.json", "ts1_game.json", "ts1_bad.json"}) std::filesystem::remove(std::string(RG_SOURCE_DIR) + "/data/world/_" + n);
}

TEST_CASE("TS2 raw_height_tile of a release holding carved equals the raw height() of one without", "[.][realdata][terrain_source]") {
    if (!std::getenv("RG_G2M_HOME")) SKIP("Set RG_G2M_HOME for the local store");
    std::string error;
    auto config = rg::load_world_config(std::string(RG_SOURCE_DIR) + "/data/world/world_config.json", &error);
    REQUIRE(config);
    auto off = *config;
    off.physics.road_surfaces.enabled = false;
    off.physics.road_surfaces.tiers.clear();
    auto without_carved = rg::WorldTerrain::open(off, &error);
    REQUIRE(without_carved);
    auto with_carved = rg::WorldTerrain::open(*config, &error);
    REQUIRE(with_carved);
    // home (472512,5563220), the A5 near the Frankfurt spawn (457364,5544978), the hills (464000,5559000)
    const double spots[3][2] = {{472512, 5563220}, {457364, 5544978}, {464000, 5559000}};
    for (const auto& s : spots) {
        const g2m::TileKey key{{32}, 0, static_cast<int>(s[0] / 256), static_cast<int>(s[1] / 256)};
        const auto a = without_carved->raw_height_tile(key);
        const auto b = with_carved->raw_height_tile(key);
        INFO("tile " << key.x << "," << key.y);
        REQUIRE(a);
        REQUIRE(b);
        CHECK(std::memcmp(&a->h, &b->h, sizeof(a->h)) == 0);
        const g2m::TileKey next{{32}, 0, key.x + 1, key.y};
        const auto c = with_carved->raw_height_tile(next);
        REQUIRE(c);
        CHECK(std::memcmp(&a->h, &c->h, sizeof(a->h)) != 0); // negative control: a different tile is different
    }
}
