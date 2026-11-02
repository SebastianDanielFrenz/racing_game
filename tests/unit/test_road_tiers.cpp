// rg/road_tiers.h: road clearing tiers (data/world/road_tiers.json, physics classes road_t1..road_t6, per-tier snow).
//
//  RT1  the shipped config loads and assigns the tiers the owner listed (motorway/_link and motorroad=yes -> T1, trunk
//       -> T2, primary -> T3, secondary -> T4, tertiary -> T5, everything else paved -> T6, unpaved -> none)
//  RT2  the loader refuses bad files (unknown keys, tier out of range, double tier, empty highways without
//       require_motorroad_yes, ...)
//  RT3  the chain OSM tags -> extract_road_segments(tiers) -> RoadValueLut -> painted physics cells: a motorway cell is
//       road_t1, a residential cell road_t6, a track the unpaved class, empty land the off-road class
//  RT4  resolve_road_tier_surfaces on the game's surface table; a name missing from the table throws a clear error
//  RT5  per-tier snow: with a physics environment where road_t1 has snow and road_t6 none the six values are right and
//       the shader value of tier 0 is the same number as the physics class value (and as WetLook::snow)
//  RT6  clearing end to end in ENVIRONMENT seconds (rate independent: x600 only changes how fast the clock runs, the
//       physics steps the same grid): snow falls, the motorway pack (road_t1) is ploughed after 3 env hours while the
//       residential pack (road_t6) still lies and is ploughed only after 12 env hours; every tier at its own time; the
//       six shader values follow
//
// RECORDED SABOTAGES (performed by hand, reverted, 2026-11-03):
//  S1 data/world/road_tiers.json: tier of the primary rule 2 -> 0                                 -> RT1, RT3 fail
//  S2 road_tiers.cpp resolve_road_tier_surfaces: ids of tier 0 and 1 swapped                      -> RT3, RT4, RT6 fail
//  S3 road_tiers.cpp road_tier_snow_mm: every tier reads ids[0] (the per-tier selection removed)  -> RT5, RT6 fail
//  S4 road_tiers.cpp make_road_tier_lut: LUT built with tier 0 everywhere (by_tier given 1 value) -> RT3 fails
#include "rg/road_tiers.h"
#include "rg/wet_look.h"

#include "g2m/core/geo/utm.h"
#include "g2m/layer/osm_roads.h"
#include "ps/environment/surface_condition.h"
#include "ps/environment/surface_conditions_io.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

const std::string kRoot = RG_SOURCE_DIR;

rg::RoadTiersConfig shipped() {
    std::string err;
    auto c = rg::load_road_tiers_config(kRoot + "/data/world/road_tiers.json", &err);
    INFO(err);
    REQUIRE(c);
    return *c;
}

ps::io::SurfaceTable& game_table() {
    static ps::io::SurfaceTable table(kRoot + "/data/surfaces/surfaces.json");
    return table;
}

rg::WetLookConfig wet_look() {
    std::string err;
    auto c = rg::load_wet_look_config(kRoot + "/data/world/wet_look.json", &err);
    INFO(err);
    REQUIRE(c);
    return *c;
}

constexpr g2m::geo::UtmZone kZone{32, g2m::geo::Hemisphere::North};

void add_utm_node(g2m::osm::OsmBuilder& b, std::int64_t id, double e, double n) {
    const auto ll = g2m::geo::Utm{}.reverse(kZone, e, n);
    b.add_node(id, static_cast<std::int32_t>(std::llround(ll.lat * 1e7)), static_cast<std::int32_t>(std::llround(ll.lon * 1e7)));
}

// Writes `body` to a temp file and loads it.
std::optional<rg::RoadTiersConfig> load_text(const std::string& body, std::string* err) {
    const std::string dir = kRoot + "/out/test_tmp";
    std::filesystem::create_directories(dir);
    const std::string path = dir + "/road_tiers_test.json";
    std::ofstream(path, std::ios::binary) << body;
    err->clear();
    return rg::load_road_tiers_config(path, err);
}

const char* kTiersOk =
    R"("tiers": [{"tier":0,"physics_surface":"road_t1"},{"tier":1,"physics_surface":"road_t2"},{"tier":2,"physics_surface":"road_t3"},)"
    R"({"tier":3,"physics_surface":"road_t4"},{"tier":4,"physics_surface":"road_t5"},{"tier":5,"physics_surface":"road_t6"}])";

} // namespace

TEST_CASE("road tiers: the shipped config assigns the owner's tiers", "[road_tiers]") {
    const rg::RoadTiersConfig c = shipped();
    for (int t = 0; t < rg::kRoadTierCount; ++t) CHECK(c.surface[static_cast<std::size_t>(t)] == "road_t" + std::to_string(t + 1));
    struct Case { const char* highway; bool motorroad; int tier; };
    const Case cases[] = {
        {"motorway", false, 0},  {"motorway_link", false, 0}, {"trunk", true, 0},       {"trunk_link", true, 0},
        {"trunk", false, 1},     {"trunk_link", false, 1},    {"primary", false, 2},    {"primary_link", false, 2},
        {"secondary", false, 3}, {"secondary_link", false, 3}, {"tertiary", false, 4}, {"tertiary_link", false, 4},
        {"residential", false, 5}, {"unclassified", false, 5}, {"service", false, 5},   {"living_street", false, 5},
        {"primary", true, 0},    {"residential", true, 0},
    };
    for (const Case& k : cases) {
        INFO(k.highway << " motorroad=" << k.motorroad);
        CHECK(c.map.tier_for(k.highway, k.motorroad) == k.tier);
        CHECK(c.map.tier_of(k.highway, k.motorroad, g2m::LandClass::PavedRoad) == k.tier);
        CHECK(c.map.tier_of(k.highway, k.motorroad, g2m::LandClass::UnpavedRoad) == g2m::kNoRoadTier);
    }
}

TEST_CASE("road tiers: the loader refuses bad files", "[road_tiers]") {
    std::string err;
    CHECK_FALSE(rg::load_road_tiers_config(kRoot + "/out/test_tmp/road_tiers_missing.json", &err));
    const std::string head = R"({"format": "rg.road_tiers/1", )" + std::string(kTiersOk) + ", ";
    const std::string rule_ok = R"({"tier":0,"highways":["motorway"]})";
    CHECK(load_text(head + R"("rules": [)" + rule_ok + R"(], "default_tier": 5})", &err));
    CHECK_FALSE(load_text(R"({"format": "rg.road_tiers/2", "rules": [], "default_tier": 5})", &err));
    CHECK_FALSE(load_text(head + R"("rules": [], "default_tier": 5, "extra": 1})", &err));
    CHECK_THAT(err, ContainsSubstring("extra"));
    CHECK_FALSE(load_text(head + R"("rules": [{"tier":6,"highways":["motorway"]}], "default_tier": 5})", &err));
    CHECK_FALSE(load_text(head + R"("rules": [{"tier":0,"highways":[]}], "default_tier": 5})", &err));
    CHECK_THAT(err, ContainsSubstring("require_motorroad_yes"));
    CHECK(load_text(head + R"("rules": [{"tier":0,"highways":[],"require_motorroad_yes":true}], "default_tier": 5})", &err));
    CHECK_FALSE(load_text(head + R"("rules": [{"tier":0,"highways":["motorway"],"require_motorroad_yes":true,"exclude_motorroad_yes":true}], "default_tier": 5})", &err));
    CHECK_FALSE(load_text(head + R"("rules": [{"tier":0,"highways":[""]}], "default_tier": 5})", &err));
    CHECK_FALSE(load_text(head + R"("rules": [{"tier":0,"highways":["motorway"],"colour":"red"}], "default_tier": 5})", &err));
    CHECK_FALSE(load_text(head + R"("rules": [], "default_tier": 6})", &err));
    CHECK_FALSE(load_text(head + R"("rules": []})", &err));
    // Tiers: five entries, a tier twice, a surface twice, an empty surface.
    const std::string tail = R"("rules": [], "default_tier": 5})";
    CHECK_FALSE(load_text(R"({"format": "rg.road_tiers/1", "tiers": [{"tier":0,"physics_surface":"a"}], )" + tail, &err));
    CHECK_FALSE(load_text(R"({"format": "rg.road_tiers/1", "tiers": [{"tier":0,"physics_surface":"a"},{"tier":0,"physics_surface":"b"},{"tier":2,"physics_surface":"c"},)"
                          R"({"tier":3,"physics_surface":"d"},{"tier":4,"physics_surface":"e"},{"tier":5,"physics_surface":"f"}], )" + tail, &err));
    CHECK_FALSE(load_text(R"({"format": "rg.road_tiers/1", "tiers": [{"tier":0,"physics_surface":"a"},{"tier":1,"physics_surface":"a"},{"tier":2,"physics_surface":"c"},)"
                          R"({"tier":3,"physics_surface":"d"},{"tier":4,"physics_surface":"e"},{"tier":5,"physics_surface":"f"}], )" + tail, &err));
    CHECK_FALSE(load_text(R"({"format": "rg.road_tiers/1", "tiers": [{"tier":0,"physics_surface":""},{"tier":1,"physics_surface":"b"},{"tier":2,"physics_surface":"c"},)"
                          R"({"tier":3,"physics_surface":"d"},{"tier":4,"physics_surface":"e"},{"tier":5,"physics_surface":"f"}], )" + tail, &err));
}

TEST_CASE("road tiers: OSM tags -> segment tier -> physics surface id -> painted cell", "[road_tiers]") {
    const rg::RoadTiersConfig cfg = shipped();
    const rg::RoadTierSurfaceIds ids = rg::resolve_road_tier_surfaces(game_table(), cfg);
    const ps::SurfaceId grass = game_table().id_for("grass"), dirt = game_table().id_for("dirt");
    const g2m::RoadValueLut lut = rg::make_road_tier_lut(ids, grass, dirt);

    struct Way { std::int64_t id; double north; g2m::osm::OsmBuilder::TagList tags; int tier; ps::SurfaceId expect; };
    const double e0 = 358910.0, n0 = 5581290.0;
    std::vector<Way> ways = {
        {7, n0 + 10, {{"highway", "motorway"}}, 0, ids[0]},
        {8, n0 + 20, {{"highway", "trunk"}, {"motorroad", "yes"}}, 0, ids[0]},
        {9, n0 + 30, {{"highway", "trunk"}}, 1, ids[1]},
        {10, n0 + 40, {{"highway", "primary"}}, 2, ids[2]},
        {11, n0 + 50, {{"highway", "secondary"}}, 3, ids[3]},
        {12, n0 + 60, {{"highway", "tertiary"}}, 4, ids[4]},
        {13, n0 + 70, {{"highway", "residential"}}, 5, ids[5]},
        {14, n0 + 80, {{"highway", "service"}}, 5, ids[5]},
        {15, n0 + 90, {{"highway", "track"}}, -1, dirt},
    };
    g2m::osm::OsmBuilder builder;
    for (std::size_t i = 0; i < ways.size(); ++i) {
        add_utm_node(builder, static_cast<std::int64_t>(2 * i + 1), e0, ways[i].north);
        add_utm_node(builder, static_cast<std::int64_t>(2 * i + 2), e0 + 40.0, ways[i].north);
        builder.add_way(ways[i].id, {static_cast<std::int64_t>(2 * i + 1), static_cast<std::int64_t>(2 * i + 2)}, ways[i].tags);
    }
    const auto data = builder.build();
    REQUIRE(data);
    const auto segments = g2m::extract_road_segments(*data, kZone, g2m::RoadStyle::default_style(), &cfg.map);
    REQUIRE(segments.size() == ways.size());
    for (const auto& seg : segments) {
        const auto way = std::find_if(ways.begin(), ways.end(), [&](const Way& w) { return w.id == seg.way_id; });
        REQUIRE(way != ways.end());
        INFO("way " << seg.way_id);
        if (way->tier >= 0) CHECK(seg.tier == way->tier);
        CHECK(lut.at(seg.land_class, seg.surface, seg.tier) == way->expect);
    }
    // Painted: 1 m lattice, a cell on each road's line, and one between two roads.
    const int nx = 40, ny = 100;
    const g2m::Lattice lattice{static_cast<std::int64_t>(e0 * 1000.0), static_cast<std::int64_t>(n0 * 1000.0), 1000, nx, ny};
    std::vector<std::uint16_t> cells(static_cast<std::size_t>(nx) * ny, static_cast<std::uint16_t>(grass));
    g2m::paint_road_segments(segments, lattice, g2m::RasterParams{}, lut, cells, static_cast<std::size_t>(nx));
    const auto at = [&](double north) { return cells[static_cast<std::size_t>(std::lround(north - n0)) * nx + 20]; };
    for (const Way& w : ways) {
        INFO("painted way " << w.id);
        CHECK(at(w.north) == w.expect);
    }
    CHECK(at(n0 + 99) == grass);   // 9 m past the track: empty land
    CHECK(ids[0] == game_table().id_for("road_t1"));
    CHECK(ids[5] == game_table().id_for("road_t6"));
    CHECK(ids[0] != ids[5]);
}

TEST_CASE("road tiers: surface ids resolve on the game's table, a missing name throws", "[road_tiers]") {
    rg::RoadTiersConfig cfg = shipped();
    const auto ids = rg::resolve_road_tier_surfaces(game_table(), cfg);
    for (int t = 0; t < rg::kRoadTierCount; ++t) {
        CHECK(ids[static_cast<std::size_t>(t)] == game_table().id_for("road_t" + std::to_string(t + 1)));
        CHECK(ids[static_cast<std::size_t>(t)] < 255);
        CHECK(game_table().lambda_mu_for(ids[static_cast<std::size_t>(t)]) == Approx(game_table().lambda_mu_for(game_table().id_for("asphalt"))));
    }
    cfg.surface[3] = "road_t99";
    try {
        (void)rg::resolve_road_tier_surfaces(game_table(), cfg);
        FAIL("expected std::invalid_argument");
    } catch (const std::invalid_argument&) {
        SUCCEED();
    }
    CHECK_THROWS_WITH(rg::resolve_road_tier_surfaces(game_table(), cfg), ContainsSubstring("T4"));
    CHECK_THROWS_WITH(rg::resolve_road_tier_surfaces(game_table(), cfg), ContainsSubstring("road_t99"));
}

TEST_CASE("road tiers: the six snow values come from the tier classes and equal the shader value", "[road_tiers]") {
    const rg::RoadTierSurfaceIds ids = rg::resolve_road_tier_surfaces(game_table(), shipped());
    const rg::WetLookConfig wl = wet_look();
    ps::environment::EnvironmentSnapshot snap;
    snap.has_surfaces = true;
    snap.surface_count = static_cast<std::int32_t>(game_table().size());
    // road_t1 has snow, road_t6 none; the others differ; asphalt (the class every wheel read before) has a third value.
    const double mm[6] = {1.5, 0.75, 0.25, 0.1, 5.0, 0.0};
    for (int t = 0; t < 6; ++t) snap.surfaces[ids[static_cast<std::size_t>(t)]].snow_mm = mm[t];
    snap.surfaces[game_table().id_for("asphalt")].snow_mm = 9.0;

    const auto got = rg::road_tier_snow_mm(&snap, ids);
    for (int t = 0; t < 6; ++t) CHECK(got[static_cast<std::size_t>(t)] == mm[t]);
    const auto cover = rg::road_tier_snow_cover(got, wl);
    // snow_full_mm is 2: the same normalisation as WetLook::snow.
    CHECK(cover[0] == Approx(1.5 / wl.snow_full_mm));
    CHECK(cover[1] == Approx(0.75 / wl.snow_full_mm));
    CHECK(cover[4] == 1.0);   // clamped
    CHECK(cover[5] == 0.0);
    CHECK(cover[0] > cover[5]);
    for (int t = 0; t < 6; ++t) {
        const double physics_mm = snap.surfaces[ids[static_cast<std::size_t>(t)]].snow_mm;
        CHECK(cover[static_cast<std::size_t>(t)] == rg::snow_cover(physics_mm, wl));
        CHECK(cover[static_cast<std::size_t>(t)] == rg::wet_look_target(0, 0, -5, wl, physics_mm).snow);
    }
    // No environment / no surface classes: zeros.
    for (const double v : rg::road_tier_snow_mm(nullptr, ids)) CHECK(v == 0.0);
    ps::environment::EnvironmentSnapshot none;
    for (const double v : rg::road_tier_snow_mm(&none, ids)) CHECK(v == 0.0);
}

namespace {

// Frozen air at -5 C with a snowfall of 36 mm/h (water equivalent) for the first 10 env minutes, none afterwards.
class Snowfall final : public ps::environment::ISurfaceForcingSource {
public:
    ps::environment::SurfaceForcing forcing_at(ps::real t_env) const override {
        ps::environment::SurfaceForcing f;
        f.air_temp_k = 268.15;
        f.bottom_temp_k = 268.15;
        f.wind_m_s = 2.0;
        f.vapour_pressure_hpa = 3.0;
        f.cloud_cover = 0.5;
        f.ghi_w_m2 = 0.0;
        f.snow_mm_h = (t_env >= 0.0 && t_env < 600.0) ? 36.0 : 0.0;
        return f;
    }
    ps::environment::InitialProfile initial_at(ps::real) const override { return {268.15, 268.15}; }
};

} // namespace

TEST_CASE("road tiers: the motorway pack is ploughed after 3 env hours, the residential one after 12", "[road_tiers]") {
    const rg::RoadTiersConfig cfg = shipped();
    const rg::RoadTierSurfaceIds ids = rg::resolve_road_tier_surfaces(game_table(), cfg);
    const rg::WetLookConfig wl = wet_look();
    const auto desc = ps::io::load_surface_conditions_json(std::filesystem::path(kRoot) / "external/physics_sim/data/surface_conditions/default.json");
    ps::environment::ConditionGridDesc gd;
    gd.dt_env_s = 60.0;
    gd.spinup_s = 600.0;
    gd.max_fast_forward_s = 30.0 * 86400.0;
    ps::environment::ConditionGrid grid(desc, game_table().names(), gd);
    Snowfall source;

    // The owner's times, read from the physics data (the plough timing lives there).
    const char* names[6] = {"road_t1", "road_t2", "road_t3", "road_t4", "road_t5", "road_t6"};
    double plough_after[6];
    double residual[6];
    for (int t = 0; t < 6; ++t) {
        const auto* c = desc.find(names[t]);
        REQUIRE(c != nullptr);
        REQUIRE(c->maintenance.present);
        plough_after[t] = c->maintenance.plough_after_s;
        residual[t] = c->maintenance.residual_mm;
    }
    CHECK(plough_after[0] == 3.0 * 3600.0);
    CHECK(plough_after[5] == 12.0 * 3600.0);

    const auto snapshot_at = [&](double t_env) {
        grid.advance_to(t_env, source);
        ps::environment::EnvironmentSnapshot s;
        s.has_surfaces = true;
        s.surface_count = grid.class_count();
        for (int i = 0; i < grid.class_count(); ++i) s.surfaces[static_cast<std::size_t>(i)].snow_mm = grid.prev(i).snow_mm;
        return s;
    };

    grid.advance_to(0.0, source);   // spin-up before the snowfall, then forward in env seconds only
    // Snow has fallen (10 min x 36 mm/h = 6 mm w.e.) on every tier class.
    {
        const auto s = snapshot_at(1200.0);
        for (const double v : rg::road_tier_snow_mm(&s, ids)) CHECK(v == Approx(6.0).margin(0.2));
    }
    const double kStep = 120.0;
    for (int t = 0; t < 6; ++t) {
        // Just before this tier's plough time every tier that is not yet ploughed still lies; just after it, this one is
        // down to its residual while later tiers still lie.
        const auto before = snapshot_at(plough_after[t] - kStep);
        const auto mm_before = rg::road_tier_snow_mm(&before, ids);
        const auto after = snapshot_at(plough_after[t] + kStep);
        const auto mm_after = rg::road_tier_snow_mm(&after, ids);
        INFO("tier T" << t + 1 << " plough_after_s " << plough_after[t]);
        CHECK(mm_before[static_cast<std::size_t>(t)] > 5.0);
        CHECK(mm_after[static_cast<std::size_t>(t)] == Approx(residual[t]).margin(1e-6));
        for (int u = 0; u < 6; ++u) {
            if (u > t) CHECK(mm_after[static_cast<std::size_t>(u)] > 5.0);       // later tiers: still the full pack
            if (u < t) CHECK(mm_after[static_cast<std::size_t>(u)] == Approx(residual[u]).margin(1e-6));   // earlier: already down
        }
        // The shader values follow the physics number of the same class.
        const auto cover = rg::road_tier_snow_cover(mm_after, wl);
        for (int u = 0; u < 6; ++u) CHECK(cover[static_cast<std::size_t>(u)] == rg::snow_cover(mm_after[static_cast<std::size_t>(u)], wl));
        // The owner's acceptance in words: shortly after 3 h the motorway is cleared and the residential road is still
        // white; shortly after 12 h the residential road is cleared too.
        if (t == 0) {
            CHECK(cover[0] < 0.5);
            CHECK(cover[5] == 1.0);
        }
        if (t == 5) CHECK(cover[5] < 0.5);
    }
}
