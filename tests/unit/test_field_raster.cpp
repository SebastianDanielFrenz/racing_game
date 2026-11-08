// tests/unit/test_field_raster.cpp - fields plan F4, the id raster of the low tier: data/world/field_render.json and its
// loader, rg::FieldGeometry (the resident outlines with a table slot), rg::FieldRaster (the farm's RegionFields over that
// geometry: exact distance, ownership, the page bytes, the lookup reference) and rg::FieldRasterStreamer (pages around
// the camera, signatures, the mailbox). Synthetic fields built with geo2map's own ring helpers; the farm's
// tests/farm/test_field_outlines.cpp is the model of the raster cases, its FR numbers (edge p99 0.09 m near, 0.22 m far)
// the bounds of the edge census. Hidden measurement: rg_unit_tests "[field_raster][perf]" prints the raster cost per page.
//
// Recorded sabotages (2026-11-04, release build; each was made by hand in the named source, the named cases failed, then
// it was reverted):
//   R1  field_raster_config.cpp: the near-reach check against the toroid disabled
//         -> "field raster config: rejections"
//   R2  field_raster.cpp id_layer_of: the page index taken with C++ % instead of floor_mod
//         -> "field raster: layers, slot texels and the angle byte"
//   R3  field_raster.cpp field_angle_step: the lower half turn adds 64 instead of 128
//         -> the layers/angle case, "edge census", "the lookup keeps the fields apart", "overlap goes to the deeper field",
//            "a strip thinner than a texel"
//   R4  field_raster.cpp rasterise: the stored distance step range / 100 instead of range / 127
//         -> "field raster: edge census"
//   R5  field_raster.cpp exact_distance: only the first ring walked (a hole ignored)
//         -> "field raster: exact distance across a hole and a notch, and on the outline"
//   R6  field_raster.cpp rasterise: the contest `>` made `>=` (the later row wins a tie)
//         -> "field raster: overlap goes to the deeper field, a tie to the lower slot"
//   R7  field_geometry.cpp assemble: fields sorted by id instead of by slot
//         -> "overlap goes to the deeper field", "field geometry: rows ascend with the slot, not the id", "field geometry:
//            ascending slot, mean width, candidates against a brute force"
//   R8  field_raster.cpp ownership_bias_mm: always 0
//         -> "field raster: a strip thinner than a texel is kept by the thin-field bias"
//   R9  field_raster.cpp rasterise: best_slot_plus1 resized, not cleared (the scratch leaks into the next page)
//         -> "field raster: same inputs, same bytes", "field raster streamer: a slot change re-rasterises exactly the pages
//            that touch the field", "field raster streamer: the worker thread builds the pages and stops"
//   R10 field_raster.cpp page_signature: the slot left out of the hash
//         -> "field raster streamer: a slot change re-rasterises exactly the pages that touch the field"
//   R11 field_raster_streamer.cpp replan: a held page of the wanted key rebuilt on every new geometry (no signature test)
//         -> "field raster streamer: an equal geometry rebuilds nothing" and the slot-change case
//   R12 field_raster_streamer.cpp replan: the wanted pages farthest first
//         -> "field raster streamer: nearest first, near level before far"
//   R13 field_raster_streamer.cpp take_pages: the stale-key test disabled
//         -> "field raster streamer: the toroid replaces the trailing pages"
//   R14 field_streamer.cpp publish: a new geometry object every publish (no reuse on an equal content hash)
//         -> "field geometry: the streamer publishes it and shares it across a day"
//   R15 field_geometry.cpp assemble: a field without a slot (slot -1) kept
//         -> "field geometry: from an index and a feed" and the ascending-slot case
//   R16 field_raster_census.cpp level_census: the pages read from the other level (1 - level)
//         -> "field census: edge census and near/far agreement of the shared function on a synthetic scene"
//   R17 field_raster_census.cpp field_drive_late_pages: a missing page not recorded as late
//         -> "field drive: a page that costs six seconds goes late at reach 1500" and the first-late sweep case
//   (the drive check's other half: near reach 1800 at 305 ms does NOT go late - the first late raster time is 1000 ms at
//   reach 1800 and 1600 ms at reach 1500 on the worst of four headings; the sweep case pins 1800 < 1500 and 1500 > 305.)
//   R18 field_raster_census.cpp field_long_edges: the inward direction flipped (side = -side)
//         -> "field edges: the long outline edges point into their field"
//   R19 field_raster.cpp field_lookup_reference: the farm's hop restored (below one texel, any field, unclamped)
//         -> "field raster: the hop texel never extrapolates across a thin neighbour's midline"
//   R20 field_raster.cpp field_lookup_reference: the clamp to -sd_a dropped
//         -> the same case (its gap block)
//   R21 field_raster.cpp field_lookup_reference: the hop only across opposed directions (a rejected variant)
//         -> the same case and "a strip thinner than a texel is kept by the thin-field bias" (drawn 0.755)
// A race the sabotage runs exposed and the code now avoids: step() used to mark the inputs seen before it updated the
// pending count, so pending() could read false while a round was half done ("the worker thread builds the pages" failed
// once under R4's timing).
#include "rg/crop_looks.h"
#include "rg/crops.h"
#include "rg/field_colours.h"
#include "rg/field_geometry.h"
#include "rg/field_index.h"
#include "rg/field_looks.h"
#include "rg/field_raster.h"
#include "rg/field_raster_census.h"
#include "rg/field_raster_config.h"
#include "rg/field_raster_streamer.h"
#include "rg/field_streamer.h"
#include "rg/field_table_feed.h"
#include "rg/world_config.h"
#include "rg/world_terrain.h"

#include "g2m/layer/field_rules.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using g2m::geom::PointMm;
using g2m::geom::Ring;

// ---- the config ---------------------------------------------------------------------------------------------------

std::string config_path() { return std::string(RG_SOURCE_DIR) + "/data/world/field_render.json"; }

const rg::FieldRasterConfig& cfg() {
    static const rg::FieldRasterConfig c = [] {
        std::string err;
        auto v = rg::load_field_raster_config(config_path(), &err);
        INFO(err);
        REQUIRE(v);
        return *v;
    }();
    return c;
}

std::string read_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// ---- synthetic fields ---------------------------------------------------------------------------------------------

// The south-west corner of a 4096 m far page that is also a 1024 m near page boundary: 113 x 4096 = 462848 east,
// 1357 x 4096 = 5558272 north (near page 452, 5428).
constexpr double kE0 = 462848.0, kN0 = 5558272.0;

PointMm pt(double e_m, double n_m) { return {static_cast<std::int64_t>(std::llround(e_m * 1000.0)), static_cast<std::int64_t>(std::llround(n_m * 1000.0))}; }

Ring ring_m(std::initializer_list<std::pair<double, double>> pts, double scale = 1.0) {
    Ring r;
    for (const auto& [e, n] : pts) r.push_back(pt(kE0 + e * scale, kN0 + n * scale));
    return r;
}

rg::FieldGeometry::Source source(std::uint64_t id, std::int32_t slot, Ring outer, std::vector<Ring> holes = {}) {
    rg::FieldGeometry::Source s;
    s.id = id;
    s.slot = slot;
    g2m::normalise_field_ring(outer, true);
    s.polygon.outer = std::move(outer);
    for (Ring& h : holes) {
        g2m::normalise_field_ring(h, false);
        s.polygon.holes.push_back(std::move(h));
    }
    return s;
}

Ring rect_m(double e0, double n0, double e1, double n1, double scale = 1.0) { return ring_m({{e0, n0}, {e1, n0}, {e1, n1}, {e0, n1}}, scale); }

// Four fields a near page can hold at scale 1 (and a far page at scale 4), more than 100 m (25 near texels) apart: a
// rectangle turned by 23 degrees, a U with a notch 14 m wide, a rectangle with a hole, and an irregular pentagon.
std::vector<rg::FieldGeometry::Source> scene(double scale, std::int32_t slot_a = 5, std::int32_t slot_b = 2, std::int32_t slot_c = 9, std::int32_t slot_d = 0) {
    std::vector<rg::FieldGeometry::Source> out;
    {
        const double a = 23.0 * 3.14159265358979 / 180.0, c = std::cos(a), s = std::sin(a);
        Ring r;
        for (const auto& [x, y] : std::vector<std::pair<double, double>>{{-70, -45}, {70, -45}, {70, 45}, {-70, 45}})
            r.push_back(pt(kE0 + (150 + x * c - y * s) * scale, kN0 + (150 + x * s + y * c) * scale));
        out.push_back(source(1001, slot_a, std::move(r)));
    }
    out.push_back(source(1002, slot_b, ring_m({{300, 80}, {400, 80}, {400, 180}, {357, 180}, {357, 120}, {343, 120}, {343, 180}, {300, 180}}, scale)));
    out.push_back(source(1003, slot_c, rect_m(100, 350, 220, 430, scale), {rect_m(140, 375, 180, 405, scale)}));
    out.push_back(source(1004, slot_d, ring_m({{420, 350}, {520, 380}, {540, 460}, {470, 520}, {410, 450}}, scale)));
    return out;
}

struct Lcg {
    std::uint64_t s = 0x2545F4914F6CDD1Dull;
    double next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<double>((s >> 11) & ((1ull << 53) - 1)) / static_cast<double>(1ull << 53);
    }
};

// A level's page of a set of fields, rasterised, and the shader's lookup over it.
struct PageRig {
    std::shared_ptr<const rg::FieldGeometry> geometry;
    rg::FieldRaster raster;
    int level;
    rg::FieldPageKey key;
    std::vector<std::uint8_t> rgba;
    rg::FieldRaster::Scratch scratch;
    rg::FieldRasterConfig config;
    PageRig(std::vector<rg::FieldGeometry::Source> sources, int lvl, double e_m, double n_m, const rg::FieldRasterConfig& c = cfg())
        : geometry(rg::FieldGeometry::build_from(std::move(sources))), raster(geometry), level(lvl), config(c) {
        key = rg::page_key_at(config, lvl, static_cast<std::int64_t>(std::llround(e_m * 1000.0)), static_cast<std::int64_t>(std::llround(n_m * 1000.0)));
        raster.rasterise(config, key, rgba, scratch);
    }
    rg::IdTexelFetch fetch() const {
        const std::int64_t n = config.id_texels;
        const std::int64_t tx0 = static_cast<std::int64_t>(key.px) * n, ty0 = static_cast<std::int64_t>(key.py) * n;
        return [this, n, tx0, ty0](std::int64_t tx, std::int64_t ty) -> std::array<std::uint8_t, 4> {
            const std::int64_t i = tx - tx0, j = ty - ty0;
            if (i < 0 || j < 0 || i >= n || j >= n) return {0, 0, 0, 0};
            const std::size_t k = (static_cast<std::size_t>(j) * static_cast<std::size_t>(n) + static_cast<std::size_t>(i)) * 4;
            return {rgba[k], rgba[k + 1], rgba[k + 2], rgba[k + 3]};
        };
    }
    rg::IdSample look(double e_m, double n_m) const { return rg::field_lookup_reference(config, level, fetch(), e_m * 1000.0, n_m * 1000.0); }
    std::size_t row_of(std::uint64_t id) const { return static_cast<std::size_t>(geometry->row_of(id)); }
    // The field the lookup draws at a point: its slot + 1, 0 where the pixel is outside every field.
    std::uint32_t winner(double e_m, double n_m) const {
        const rg::IdSample s = look(e_m, n_m);
        return s.slot_plus1 != 0 && s.sd_m > 0.0 ? s.slot_plus1 : 0u;
    }
};

bool same_page(const std::vector<std::uint8_t>& a, const std::vector<std::uint8_t>& b) { return a == b; }

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double rank = std::ceil(p * static_cast<double>(v.size()));
    const std::size_t i = rank < 1.0 ? 0 : std::min(v.size() - 1, static_cast<std::size_t>(rank) - 1);
    return v[i];
}

} // namespace

// ---- config -------------------------------------------------------------------------------------------------------

TEST_CASE("field raster config: field_render.json loads with the farm's raster numbers", "[fields][field_raster]") {
    const rg::FieldRasterConfig& c = cfg();
    CHECK(c.id_texels == 256);
    CHECK(c.sd_range_texels == 2);
    CHECK(c.thin_bias_permille == 0);
    CHECK(c.id_layers_per_frame == 1);
    CHECK(c.plan_hz == 4);
    CHECK(c.levels[0].id == "near");
    CHECK(c.levels[0].texel_mm == 4000);
    CHECK(c.levels[0].toroid == 6);
    CHECK(c.levels[0].reach_m == 1500);
    CHECK(c.levels[1].id == "far");
    CHECK(c.levels[1].texel_mm == 16000);
    CHECK(c.levels[1].toroid == 6);
    CHECK(c.levels[1].reach_m == 0);
    CHECK(c.table_layers_per_frame == 2);
    CHECK(c.fade_m[0] == 2500.0);
    CHECK(c.fade_m[1] == 3000.0);
    CHECK(c.soil_range_m == 250.0);
    CHECK(c.map.texels == 256);
    CHECK(c.map.cache_tiles == 64);
    CHECK(c.page_mm(0) == 1024000);
    CHECK(c.page_mm(1) == 4096000);
    CHECK(c.id_layers_total() == 72);
    CHECK(c.level_first_layer(0) == 0);
    CHECK(c.level_first_layer(1) == 36);
    // The table the raster's 16-bit slot has to cover: the feed's own default.
    CHECK(rg::FieldTableConfig{}.max_fields() == 32768);
}

TEST_CASE("field raster config: rejections", "[fields][field_raster]") {
    namespace fs = std::filesystem;
    const std::string text = read_file(config_path());
    REQUIRE_FALSE(text.empty());
    const fs::path dir = fs::temp_directory_path() / "rg_field_raster_cfg";
    std::error_code ec;
    fs::create_directories(dir, ec);
    int n = 0;
    // Replaces `from` (which must occur once) by `to`, loads the result and expects `expect` in the error.
    const auto reject = [&](const std::string& from, const std::string& to, const std::string& expect) {
        INFO("replacing " << from);
        REQUIRE(text.find(from) != std::string::npos);
        REQUIRE(text.find(from, text.find(from) + 1) == std::string::npos);
        std::string t = text;
        t.replace(t.find(from), from.size(), to);
        const fs::path file = dir / ("case" + std::to_string(n++) + ".json");
        {
            std::ofstream out(file, std::ios::binary);
            out << t;
        }
        std::string err;
        const auto v = rg::load_field_raster_config(file.string(), &err);
        CHECK_FALSE(v.has_value());
        INFO("error: " << err);
        CHECK(err.find(expect) != std::string::npos);
        CHECK(err.find(file.string()) == 0); // "<path>: <what>"
    };
    reject("\"rg.field_render/1\"", "\"rg.field_render/2\"", "format must be");
    reject("\"texels\": 256", "\"texels\": 250", "power of two");
    reject("\"texels\": 256,", "\"texels\": 256, \"extra\": 1,", "unknown key \"extra\"");
    reject("\"plan_hz\": 4,", "", "missing key \"plan_hz\"");
    reject("\"reach_m\": 1500", "\"reach_m\": 2100", "reach_m"); // more than the toroid keeps resident
    reject("\"reach_m\": 1500", "\"reach_m\": 0", "needs a reach");
    reject("\"texel_mm\": 16000", "\"texel_mm\": 15000", "far page must be a whole number of near pages");
    reject("\"texel_mm\": 4000, \"toroid\": 6, \"reach_m\": 1500", "\"texel_mm\": 125, \"toroid\": 6, \"reach_m\": 30", "64 m");
    reject("[2500.0, 3000.0]", "[3000.0, 2500.0]", "start < end");
    reject("\"soil_range_m\": 250.0", "\"soil_range_m\": \"far\"", "a number expected");
    reject("\"layers_per_frame\": 2", "\"layers_per_frame\": 0", "out of range");
    reject("\"tile_texels\": 256", "\"tile_texels\": 200", "tile_texels: must be a power of two");
    reject("\"cache_tiles\": 64", "\"cache_tiles\": 0", "out of range");
    reject("\"map\": \"AS: one map tile", "\"maps\": \"AS: one map tile", "no source for \"map\"");
    reject("\"view\": \"AS: fade_m", "\"views\": \"AS: fade_m", "no source for \"view\"");
    reject("{\"id\": \"far\", \"texel_mm\": 16000, \"toroid\": 6, \"reach_m\": 0}",
           "{\"id\": \"far\", \"texel_mm\": 16000, \"toroid\": 6, \"reach_m\": 0}, {\"id\": \"x\", \"texel_mm\": 16000, \"toroid\": 6, \"reach_m\": 0}",
           "two levels expected");
    std::string err;
    CHECK_FALSE(rg::load_field_raster_config((dir / "absent.json").string(), &err).has_value());
    CHECK(err.find("cannot read") != std::string::npos);
    {
        const fs::path file = dir / "garbage.json";
        std::ofstream(file) << "{ not json";
        CHECK_FALSE(rg::load_field_raster_config(file.string(), &err).has_value());
        CHECK(err.find("not JSON") != std::string::npos);
    }
    fs::remove_all(dir, ec);
}

// ---- page keys, layers and the angle byte -------------------------------------------------------------------------

TEST_CASE("field raster: layers, slot texels and the angle byte", "[fields][field_raster]") {
    const rg::FieldRasterConfig& c = cfg();
    // The toroid maps a window of 6 x 6 pages onto 36 distinct layers, whatever the window's corner (negative too).
    for (const int level : {0, 1}) {
        for (const std::pair<int, int> corner : std::vector<std::pair<int, int>>{{0, 0}, {-7, 3}, {113, 1357}, {-1, -1}, {5, -13}}) {
            std::set<std::int32_t> layers;
            for (int dy = 0; dy < 6; ++dy)
                for (int dx = 0; dx < 6; ++dx) {
                    const std::int32_t l = rg::id_layer_of(c, {level, corner.first + dx, corner.second + dy});
                    CHECK(l >= c.level_first_layer(level));
                    CHECK(l < c.level_first_layer(level) + 36);
                    layers.insert(l);
                }
            CHECK(layers.size() == 36);
        }
    }
    CHECK(rg::id_layer_of(c, {0, 0, 0}) == 0);
    CHECK(rg::id_layer_of(c, {0, 1, 0}) == 1);
    CHECK(rg::id_layer_of(c, {0, 0, 1}) == 6);
    CHECK(rg::id_layer_of(c, {0, -1, 0}) == 5); // floor_mod, not C++ %
    CHECK(rg::id_layer_of(c, {0, 0, -1}) == 30);
    CHECK(rg::id_layer_of(c, {1, 0, 0}) == 36);
    CHECK(rg::id_layer_of(c, {1, 7, -2}) == 36 + 4 * 6 + 1);

    CHECK(rg::id_slot_texel({0, 0x1234, 0x0056}) == std::array<std::uint8_t, 4>{0x34, 0x12, 0x56, 0x00});
    CHECK(rg::id_slot_texel({0, -1, -1}) == std::array<std::uint8_t, 4>{255, 255, 255, 255});
    CHECK(rg::kIdSlotEmpty == std::array<std::uint8_t, 4>{255, 255, 255, 255});

    CHECK(rg::page_key_at(c, 0, 462848000, 5558272000) == rg::FieldPageKey{0, 452, 5428});
    CHECK(rg::page_key_at(c, 0, -1, 0) == rg::FieldPageKey{0, -1, 0});
    CHECK(rg::page_key_at(c, 1, 462848000, 5558272000) == rg::FieldPageKey{1, 113, 1357});

    // The angle byte: a full turn over 256 steps, 0 = east, north = 64.
    CHECK(rg::field_angle_step(1.0, 0.0) == 0);
    CHECK(rg::field_angle_step(0.0, 1.0) == 64);
    CHECK(rg::field_angle_step(-1.0, 0.0) == 128);
    CHECK(rg::field_angle_step(0.0, -1.0) == 192);
    for (int deg = 0; deg < 360; ++deg) {
        const double a = deg * 3.14159265358979 / 180.0;
        const int expect = static_cast<int>(std::lround(deg / 360.0 * 256.0)) & 255;
        const int got = rg::field_angle_step(std::cos(a), std::sin(a));
        const int diff = std::min((got - expect + 256) % 256, (expect - got + 256) % 256);
        INFO("deg " << deg);
        CHECK(diff <= 1);
    }
}

// ---- exact distance ------------------------------------------------------------------------------------------------

TEST_CASE("field raster: exact distance across a hole and a notch, and on the outline", "[fields][field_raster]") {
    const PageRig rig(scene(1.0), 0, kE0 + 10, kN0 + 10);
    const auto sd = [&](std::uint64_t id, double e, double n) { return rig.raster.exact_distance(rig.row_of(id), (kE0 + e) * 1000.0, (kN0 + n) * 1000.0); };
    // field 1003: 100..220 x 350..430, hole 140..180 x 375..405
    CHECK(sd(1003, 160, 390).sd_mm < -14000.0); // the middle of the hole: 15 m from its nearest edge, outside
    CHECK(sd(1003, 120, 390).sd_mm > 19000.0);  // 20 m from the outer edge and from the hole: inside
    CHECK(sd(1003, 135, 390).sd_mm > 4000.0);   // 5 m short of the hole: inside
    CHECK(sd(1003, 145, 390).sd_mm < -4000.0);  // 5 m into the hole: outside
    CHECK(sd(1003, 90, 390).sd_mm < -9000.0);   // outside the outer edge
    // field 1002, the U: 300..400 x 80..180, notch 343..357 x 120..180
    CHECK(sd(1002, 350, 150).sd_mm < -6900.0); // in the notch: outside, 7 m from either arm
    CHECK(sd(1002, 350, 100).sd_mm > 19000.0); // below its end: inside
    // On the outline: the normal points to the inside, whichever way the edge runs.
    const auto bottom = sd(1002, 350, 80); // on the bottom edge: inside is up
    CHECK(std::abs(bottom.sd_mm) < 1e-6);
    CHECK(bottom.ny > 0.99);
    const auto top_left = sd(1002, 320, 180); // on the top edge of the left arm: inside is down
    CHECK(top_left.ny < -0.99);
    const auto hole_edge = sd(1003, 140, 390); // on the hole's west edge: the field is to the west
    CHECK(hole_edge.nx < -0.99);
    // The direction grows towards the inside: a step along it deepens the distance.
    const auto in = sd(1004, 470, 420);
    const auto step = rig.raster.exact_distance(rig.row_of(1004), (kE0 + 470) * 1000.0 + in.nx * 100.0, (kN0 + 420) * 1000.0 + in.ny * 100.0);
    CHECK(step.sd_mm > in.sd_mm);
}

// ---- the edge census ----------------------------------------------------------------------------------------------

namespace {

struct Census {
    int checked = 0, wrong = 0, measured = 0;
    double p50 = 0, p99 = 0, worst = 0;
};

// Samples within two texels of the scene's edges (rings of every field, holes included; length weighted), away from the
// corners, and compares the shader's lookup with the exact polygon: the side (drawn as the field or not) and, where the
// lookup returns the field within a texel of the edge, its distance against the exact one.
Census edge_census(int level, double scale, int samples, double corner_texels) {
    const double texel_m = cfg().levels[static_cast<std::size_t>(level)].texel_mm / 1000.0;
    const auto sources = scene(scale);
    const PageRig rig(sources, level, kE0 + 10, kN0 + 10);
    struct Edge {
        std::size_t src;
        double ax, ay, bx, by, len;
    };
    std::vector<Edge> edges;
    double total = 0.0;
    std::vector<std::vector<std::pair<double, double>>> verts(sources.size());
    for (std::size_t s = 0; s < sources.size(); ++s) {
        const auto add_ring = [&](const Ring& r) {
            for (std::size_t i = 0; i < r.size(); ++i) {
                const PointMm& a = r[i];
                const PointMm& b = r[(i + 1) % r.size()];
                const double ax = static_cast<double>(a.x) / 1000.0, ay = static_cast<double>(a.y) / 1000.0;
                const double bx = static_cast<double>(b.x) / 1000.0, by = static_cast<double>(b.y) / 1000.0;
                verts[s].push_back({ax, ay});
                const double len = std::hypot(bx - ax, by - ay);
                edges.push_back({s, ax, ay, bx, by, len});
                total += len;
            }
        };
        add_ring(sources[s].polygon.outer);
        for (const Ring& h : sources[s].polygon.holes) add_ring(h);
    }
    Lcg rng;
    Census out;
    std::vector<double> errors;
    for (int i = 0; i < samples; ++i) {
        double pick = rng.next() * total;
        std::size_t k = 0;
        while (k + 1 < edges.size() && pick > edges[k].len) pick -= edges[k++].len;
        const Edge& e = edges[k];
        const double t = rng.next();
        const double d = (rng.next() * 2.0 - 1.0) * 2.0 * texel_m;
        const double px = e.ax + (e.bx - e.ax) * t + (-(e.by - e.ay) / e.len) * d;
        const double py = e.ay + (e.by - e.ay) * t + ((e.bx - e.ax) / e.len) * d;
        bool corner = false;
        for (const auto& v : verts[e.src])
            if (std::hypot(v.first - px, v.second - py) < corner_texels * texel_m) corner = true;
        if (corner) continue;
        const std::size_t row = rig.row_of(sources[e.src].id);
        const double sd = rig.raster.exact_distance(row, px * 1000.0, py * 1000.0).sd_mm / 1000.0;
        if (std::abs(sd) < 0.025 * texel_m) continue; // on the edge itself the side is a coin toss of the byte step
        const rg::IdSample got = rig.look(px, py);
        const std::uint32_t slot_plus1 = static_cast<std::uint32_t>(sources[e.src].slot) + 1;
        const bool drawn = got.slot_plus1 == slot_plus1 && got.sd_m > 0.0;
        ++out.checked;
        if (drawn != (sd > 0.0)) ++out.wrong;
        if (got.slot_plus1 == slot_plus1 && std::abs(sd) < texel_m) {
            errors.push_back(std::abs(got.sd_m - sd));
            ++out.measured;
        }
    }
    out.p50 = percentile(errors, 0.50);
    out.p99 = percentile(errors, 0.99);
    out.worst = errors.empty() ? 0.0 : *std::max_element(errors.begin(), errors.end());
    return out;
}

} // namespace

TEST_CASE("field raster: edge census, the lookup against the exact polygons (near and far)", "[fields][field_raster]") {
    // The far scene is the near one at four times the size, so both levels see the same shapes in texels.
    const Census near_c = edge_census(0, 1.0, 20000, 1.5);
    const Census far_c = edge_census(1, 4.0, 20000, 1.5);
    std::printf("RG_FIELD_RASTER edge census near: checked %d wrong %d measured %d p50 %.4f p99 %.4f worst %.4f m\n", near_c.checked, near_c.wrong,
                near_c.measured, near_c.p50, near_c.p99, near_c.worst);
    std::printf("RG_FIELD_RASTER edge census far:  checked %d wrong %d measured %d p50 %.4f p99 %.4f worst %.4f m\n", far_c.checked, far_c.wrong,
                far_c.measured, far_c.p50, far_c.p99, far_c.worst);
    CHECK(near_c.checked > 10000);
    CHECK(far_c.checked > 10000);
    CHECK(near_c.measured > 5000);
    CHECK(far_c.measured > 5000);
    CHECK(near_c.wrong == 0);
    CHECK(far_c.wrong == 0);
    CHECK(near_c.p99 <= 0.1); // the farm's FR: 0.09 m
    CHECK(far_c.p99 <= 0.25); // the farm's FR: 0.22 m
}

// ---- the lookup keeps fields apart --------------------------------------------------------------------------------

TEST_CASE("field raster: the lookup keeps the fields apart, near and far agree away from the edges", "[fields][field_raster]") {
    // The scene at four times the size: the far page holds all of it, the near pages that touch it are rasterised one by
    // one. Away from every outline (more than 1.5 far texels) the exact owner, the near lookup and the far lookup agree.
    const auto sources = scene(4.0);
    const PageRig far_rig(sources, 1, kE0 + 10, kN0 + 10);
    std::map<std::pair<int, int>, std::unique_ptr<PageRig>> near_rigs;
    const auto near_at = [&](double e, double n) -> const PageRig& {
        const rg::FieldPageKey k = rg::page_key_at(cfg(), 0, static_cast<std::int64_t>(std::llround((kE0 + e) * 1000.0)), static_cast<std::int64_t>(std::llround((kN0 + n) * 1000.0)));
        auto& slot = near_rigs[{k.px, k.py}];
        if (!slot) slot = std::make_unique<PageRig>(sources, 0, kE0 + e, kN0 + n);
        return *slot;
    };
    Lcg rng;
    int checked = 0, in_field = 0;
    for (int i = 0; i < 6000; ++i) {
        const double e = rng.next() * 2300.0 - 60.0, n = rng.next() * 2200.0 - 60.0;
        const double pe = (kE0 + e) * 1000.0, pn = (kN0 + n) * 1000.0;
        // exact: the field containing the point, and the distance to the nearest outline of any field
        std::uint32_t exact = 0;
        double nearest = 1.0e18;
        for (const auto& s : sources) {
            const auto d = far_rig.raster.exact_distance(far_rig.row_of(s.id), pe, pn);
            nearest = std::min(nearest, std::abs(d.sd_mm) / 1000.0);
            if (d.sd_mm > 0.0) exact = static_cast<std::uint32_t>(s.slot) + 1;
        }
        if (nearest < 24.0) continue;
        ++checked;
        if (exact != 0) ++in_field;
        INFO("e " << e << " n " << n);
        CHECK(far_rig.winner(kE0 + e, kN0 + n) == exact);
        CHECK(near_at(e, n).winner(kE0 + e, kN0 + n) == exact);
    }
    CHECK(checked > 3000);
    CHECK(in_field > 400); // the premise: a good share of the samples lies inside a field
}

// ---- overlap, ownership, thin fields ------------------------------------------------------------------------------

TEST_CASE("field raster: overlap goes to the deeper field, a tie to the lower slot", "[fields][field_raster]") {
    // Two identical rectangles. The ids run against the slots (id 7 holds slot 7, id 8 slot 3), so a tie that went to the
    // lower id or to the later row would show.
    {
        std::vector<rg::FieldGeometry::Source> s;
        s.push_back(source(7, 7, rect_m(100, 100, 300, 260)));
        s.push_back(source(8, 3, rect_m(100, 100, 300, 260)));
        const PageRig rig(std::move(s), 0, kE0 + 10, kN0 + 10);
        REQUIRE(rig.geometry->size() == 2);
        CHECK(rig.geometry->field(0).slot == 3); // ascending slot, not id
        CHECK(rig.geometry->field(1).slot == 7);
        for (const auto& p : std::vector<std::pair<double, double>>{{200, 180}, {150, 150}, {250, 220}, {120, 240}}) {
            INFO(p.first << "," << p.second);
            CHECK(rig.winner(kE0 + p.first, kN0 + p.second) == 4); // slot 3 + 1
        }
    }
    // A small field (slot 1) inside a big one (slot 8). Deeper than the stored range (two texels) both depths clamp to it
    // and tie, so the small one (the lower slot) owns its middle; within a texel of its edge the big one is deeper.
    {
        std::vector<rg::FieldGeometry::Source> s;
        s.push_back(source(30, 8, rect_m(100, 100, 400, 400)));
        s.push_back(source(31, 1, rect_m(240, 240, 260, 260)));
        const PageRig rig(std::move(s), 0, kE0 + 10, kN0 + 10);
        CHECK(rig.winner(kE0 + 250, kN0 + 250) == 2); // slot 1 + 1: the tie at the clamp
        CHECK(rig.winner(kE0 + 241, kN0 + 250) == 9); // the small one is 2 m deep here, the big one 8 m (clamped)
        CHECK(rig.winner(kE0 + 150, kN0 + 150) == 9);
        CHECK(rig.winner(kE0 + 50, kN0 + 50) == 0);
    }
    // Abutting fields sharing an edge: every point away from the edge is its own field's.
    {
        std::vector<rg::FieldGeometry::Source> s;
        s.push_back(source(40, 10, rect_m(100, 100, 300, 300)));
        s.push_back(source(41, 11, rect_m(300, 100, 500, 300)));
        const PageRig rig(std::move(s), 0, kE0 + 10, kN0 + 10);
        Lcg rng;
        int wrong = 0, n = 0;
        for (int i = 0; i < 4000; ++i) {
            const double e = 110.0 + rng.next() * 380.0, north = 110.0 + rng.next() * 180.0;
            if (std::abs(e - 300.0) < 1.0) continue;
            ++n;
            const std::uint32_t want = e < 300.0 ? 11 : 12;
            if (rig.winner(kE0 + e, kN0 + north) != want) ++wrong;
        }
        CHECK(n > 3000);
        CHECK(wrong == 0);
    }
}

TEST_CASE("field raster: the hop texel never extrapolates across a thin neighbour's midline", "[fields][field_raster]") {
    // Field A (x up to 299 m) abuts a 4.5 m strip B (299 to 303.5 m); near texel centres lie at 4k + 2 m from the page
    // origin. A pixel 1-3 m inside A reads the texel at 298 m (A's, exact) and would hop to the one at 302 m: B's, 1.5 m
    // in from B's FAR edge, its direction pointing back at A. Extrapolated 4-6 m from there it claimed the pixel 6 m inside
    // B (the Hessen census found the same, up to 11 m on 4 m texels). The pixel is A's, B's distance at it negative.
    std::vector<rg::FieldGeometry::Source> s;
    s.push_back(source(50, 2, rect_m(100, 100, 299, 300)));
    s.push_back(source(51, 1, rect_m(299, 100, 303.5, 300)));
    const PageRig rig(std::move(s), 0, kE0 + 10, kN0 + 10);
    const std::size_t ra = rig.row_of(50);
    double worst = 0.0;
    int wrong = 0, n = 0;
    for (double e = 296.05; e < 299.0; e += 0.1) {
        for (double north = 150.0; north < 250.0; north += 7.3) {
            const double pe = (kE0 + e) * 1000.0, pn = (kN0 + north) * 1000.0;
            if (std::abs(rig.raster.exact_distance(ra, pe, pn).sd_mm) < 100.0) continue;
            ++n;
            if (rig.winner(kE0 + e, kN0 + north) != 3) ++wrong; // slot 2 + 1
            const rg::IdSample got = rig.look(kE0 + e, kN0 + north);
            REQUIRE(got.slot_plus1 == 3);
            worst = std::max(worst, std::abs(got.sd_m - rig.raster.exact_distance(ra, pe, pn).sd_mm / 1000.0));
        }
    }
    INFO("worst " << worst);
    CHECK(n > 300);
    CHECK(wrong == 0);
    CHECK(worst < 0.05); // A's straight edge: first order is exact up to the byte step
    // ... and just outside A, inside B, the hop still finds B, held to the mirror of A's distance: exact on a shared edge,
    // although B's texel lies past B's midline and its own extrapolation says 3.5-4 m.
    for (double e = 299.2; e < 300.0; e += 0.1) {
        INFO("e " << e);
        const rg::IdSample got = rig.look(kE0 + e, kN0 + 200.0);
        CHECK(got.slot_plus1 == 2);
        CHECK(got.sd_m == Catch::Approx(e - 299.0).margin(0.05));
    }
    // A 1 m strip C (300-301 m) across a 1 m gap from A, no thin bias: a pixel in the gap reads A's texel at 298 m and hops
    // to the one at 302 m - C's, outside C beyond it, facing back over C - whose extrapolation runs 2.6 m across C. The
    // clamp holds the claim to the pixel's distance from A's edge.
    {
        std::vector<rg::FieldGeometry::Source> g2;
        g2.push_back(source(60, 2, rect_m(100, 100, 299, 300)));
        g2.push_back(source(61, 1, rect_m(300, 100, 301, 300)));
        rg::FieldRasterConfig c = cfg();
        c.thin_bias_permille = 0;
        const PageRig gap(std::move(g2), 0, kE0 + 10, kN0 + 10, c);
        for (double e = 299.15; e < 299.9; e += 0.1) {
            INFO("gap e " << e);
            CHECK(gap.look(kE0 + e, kN0 + 200.0).sd_m <= e - 299.0 + 0.05);
        }
    }
}

TEST_CASE("field raster: a strip thinner than a texel is kept by the thin-field bias", "[fields][field_raster]") {
    // Two big fields with a 2 m strip between them (half a near texel, between two texel centres): without the bias the
    // strip owns no texel, with it the texels within half a texel of it.
    const auto strip_share = [&](int permille) {
        std::vector<rg::FieldGeometry::Source> s;
        s.push_back(source(50, 1, rect_m(100, 100, 298.5, 500)));
        s.push_back(source(51, 2, rect_m(298.5, 100, 300.5, 500)));
        s.push_back(source(52, 3, rect_m(300.5, 100, 500, 500)));
        rg::FieldRasterConfig c = cfg();
        c.thin_bias_permille = permille;
        const PageRig rig(std::move(s), 0, kE0 + 10, kN0 + 10, c);
        Lcg rng;
        int n = 0, ok = 0;
        for (int i = 0; i < 3000; ++i) {
            const double e = 298.5 + 2.0 * rng.next(), north = 150.0 + 300.0 * rng.next();
            ++n;
            if (rig.winner(kE0 + e, kN0 + north) == 3) ++ok; // slot 2 + 1
        }
        return static_cast<double>(ok) / n;
    };
    const double off = strip_share(0), on = strip_share(1000);
    std::printf("RG_FIELD_RASTER strip 2 m at 4 m texels: drawn %.3f without the bias, %.3f with\n", off, on);
    CHECK(off < 0.5);
    CHECK(on > 0.9);
}

// FieldGeometry::contains (F5: the crop view's in-field marks) against the raster's exact signed distance, an independent walk of the
// same rings. Sabotage seen to fail (2026-11-04): only the outer ring walked (the hole ignored) -> the hole's middle reads as in.
TEST_CASE("field geometry: contains agrees with the exact distance, holes included", "[fields][field_geometry][field_raster]") {
    const PageRig rig(scene(1.0), 0, kE0 + 10, kN0 + 10);
    std::vector<std::uint32_t> scratch;
    const auto in = [&](double e, double n) {
        return rig.geometry->contains(static_cast<std::int64_t>(std::llround((kE0 + e) * 1000.0)), static_cast<std::int64_t>(std::llround((kN0 + n) * 1000.0)), scratch);
    };
    // field 1003: 100..220 x 350..430, hole 140..180 x 375..405
    CHECK(in(120, 390));
    CHECK_FALSE(in(160, 390)); // the hole
    CHECK(in(140, 390));       // on the hole's edge
    CHECK_FALSE(in(90, 390));
    Lcg rng;
    int checked = 0, inside = 0;
    for (int i = 0; i < 4000; ++i) {
        const double e = rng.next() * 600.0, n = rng.next() * 600.0;
        double best = -1e18;
        for (std::uint32_t r = 0; r < rig.geometry->size(); ++r)
            best = std::max(best, static_cast<double>(rig.raster.exact_distance(r, (kE0 + e) * 1000.0, (kN0 + n) * 1000.0).sd_mm));
        if (std::fabs(best) < 1.0) continue; // on an outline to the millimetre: either answer is fine
        ++checked;
        if (best > 0.0) ++inside;
        INFO("e " << e << " n " << n << " sd " << best);
        CHECK(in(e, n) == (best > 0.0));
    }
    CHECK(checked > 3900);
    CHECK(inside > 400);
}

// ---- determinism --------------------------------------------------------------------------------------------------

TEST_CASE("field raster: same inputs, same bytes", "[fields][field_raster]") {
    const auto sources = scene(1.0);
    auto shuffled = sources;
    std::reverse(shuffled.begin(), shuffled.end());
    const auto g1 = rg::FieldGeometry::build_from(sources);
    const auto g2 = rg::FieldGeometry::build_from(shuffled);
    CHECK(g1->content_hash() == g2->content_hash()); // the order the sources come in does not matter
    const rg::FieldRaster r1(g1), r2(g2);
    rg::FieldRaster::Scratch s1, s2;
    std::vector<std::uint8_t> bytes1, bytes2, junk;
    // r2 rasterises other pages first, so its scratch carries leftovers the next page must not see.
    for (const rg::FieldPageKey& other : std::vector<rg::FieldPageKey>{{0, 452, 5428}, {1, 113, 1357}}) r2.rasterise(cfg(), other, junk, s2);
    int with_content = 0;
    for (const rg::FieldPageKey& key : std::vector<rg::FieldPageKey>{{0, 452, 5429}, {0, 452, 5428}, {1, 113, 1357}, {0, 450, 5420}, {0, 452, 5428}}) {
        r1.rasterise(cfg(), key, bytes1, s1);
        r2.rasterise(cfg(), key, bytes2, s2);
        INFO(key.level << " " << key.px << "," << key.py);
        CHECK(same_page(bytes1, bytes2)); // a bool: a failing vector comparison would print 262,144 bytes
        CHECK(r1.page_signature(cfg(), key, s1.cand) == r2.page_signature(cfg(), key, s2.cand));
        if (std::any_of(bytes1.begin(), bytes1.end(), [](std::uint8_t b) { return b != 0; })) ++with_content;
    }
    CHECK(with_content == 3); // the scene's near page (twice) and its far page; the two pages elsewhere are empty
}

// ---- the geometry -------------------------------------------------------------------------------------------------

TEST_CASE("field geometry: ascending slot, mean width, candidates against a brute force", "[fields][field_geometry][field_raster]") {
    std::vector<rg::FieldGeometry::Source> s = scene(1.0, 40, 3, 17, 9);
    s.push_back(source(1005, -1, rect_m(600, 600, 650, 650)));    // no slot: left out
    s.push_back(source(1006, 70000, rect_m(700, 600, 750, 650))); // a slot the raster's 16 bits cannot hold: left out
    s.push_back(source(1007, 11, rect_m(800, 600, 802, 1500)));   // a 2 m strip: mean width 2A/P
    const auto g = rg::FieldGeometry::build_from(s);
    REQUIRE(g->size() == 5);
    CHECK(g->skipped_no_slot() == 2);
    CHECK(g->skipped_degenerate() == 0);
    std::vector<std::int32_t> slots;
    for (const auto& f : g->fields()) slots.push_back(f.slot);
    CHECK(slots == std::vector<std::int32_t>{3, 9, 11, 17, 40}); // ascending slot
    CHECK(g->row_of(1007) == 2);
    CHECK(g->row_of(1005) == -1);
    const rg::GeomField& strip = g->field(2);
    CHECK(strip.ring_count == 1);
    CHECK(strip.point_count == 4);
    CHECK(strip.width_mm == 1995); // 2A/P = 2 * 1.8e9 / 1,804,000
    const rg::GeomField& holed = g->field(static_cast<std::size_t>(g->row_of(1003)));
    CHECK(holed.ring_count == 2);
    CHECK(holed.point_count == 8);
    CHECK(holed.area_mm2 == 120000LL * 80000LL - 40000LL * 30000LL);
    // candidates: the bins give the fields whose box grown by the margin touches the box, ascending
    Lcg rng;
    std::vector<std::uint32_t> got;
    for (int i = 0; i < 300; ++i) {
        const std::int64_t e = static_cast<std::int64_t>((kE0 + rng.next() * 1200.0) * 1000.0), n = static_cast<std::int64_t>((kN0 + rng.next() * 1600.0) * 1000.0);
        const std::int64_t w = static_cast<std::int64_t>(rng.next() * 300000.0), margin = static_cast<std::int64_t>(rng.next() * 20000.0);
        g->candidates({e, n, e + w, n + w}, margin, got);
        std::vector<std::uint32_t> expect;
        for (std::uint32_t r = 0; r < g->size(); ++r) {
            const auto& f = g->field(r);
            if (f.bbox[2] >= e - margin && f.bbox[0] <= e + w + margin && f.bbox[3] >= n - margin && f.bbox[1] <= n + w + margin) expect.push_back(r);
        }
        CHECK(got == expect);
    }
    // the content hash moves with a slot and with an outline, not with the order of the sources
    auto s2 = s;
    std::reverse(s2.begin(), s2.end());
    CHECK(rg::FieldGeometry::build_from(s2)->content_hash() == g->content_hash());
    s2 = s;
    s2[0].slot = 41;
    CHECK(rg::FieldGeometry::build_from(s2)->content_hash() != g->content_hash());
    s2 = s;
    s2[0].polygon.outer[0].x += 1;
    CHECK(rg::FieldGeometry::build_from(s2)->content_hash() != g->content_hash());
    // two fields on one slot are a programming error
    s2 = s;
    s2[1].slot = s2[0].slot;
    CHECK_THROWS_AS(rg::FieldGeometry::build_from(s2), std::invalid_argument);
}

TEST_CASE("field geometry: rows ascend with the slot, not the id", "[fields][field_geometry][field_raster]") {
    std::vector<rg::FieldGeometry::Source> s;
    s.push_back(source(900, 30, rect_m(0, 0, 10, 10)));
    s.push_back(source(100, 40, rect_m(20, 0, 30, 10)));
    s.push_back(source(500, 20, rect_m(40, 0, 50, 10)));
    const auto g = rg::FieldGeometry::build_from(s);
    REQUIRE(g->size() == 3);
    CHECK(g->field(0).id == 500); // slot 20 first, although its id sits in the middle
    CHECK(g->field(1).id == 900);
    CHECK(g->field(2).id == 100);
}

namespace {

std::shared_ptr<const rg::CropLooks> looks() {
    static const auto l = [] {
        std::string err;
        auto v = rg::load_crop_looks(std::string(RG_SOURCE_DIR) + "/data/world/crop_looks.json", &err);
        INFO(err);
        REQUIRE(v);
        return std::make_shared<const rg::CropLooks>(std::move(*v));
    }();
    return l;
}

std::shared_ptr<const rg::FieldLookChain> default_chain() {
    static const auto chain = [] {
        std::string err;
        auto crops = rg::load_crop_config(std::string(RG_SOURCE_DIR) + "/data/world/crops.json", &err);
        INFO(err);
        REQUIRE(crops);
        auto src = rg::DefaultFieldLooks::create(std::make_shared<const rg::CropConfig>(std::move(*crops)), looks(), &err);
        INFO(err);
        REQUIRE(src);
        auto c = std::make_shared<rg::FieldLookChain>();
        c->push_back(src);
        return std::shared_ptr<const rg::FieldLookChain>(c);
    }();
    return chain;
}

constexpr std::int64_t kT = 1024 * 1000;
constexpr std::int32_t kX = 453, kY = 5428;

g2m::FieldRecord record(std::int64_t osm, std::int64_t w, std::int64_t s, std::int64_t dx, std::int64_t dy) {
    g2m::FieldRecord r;
    r.osm_id = osm;
    r.id = *g2m::pack_field_id(r.source, osm, 0);
    w += kX * kT;
    s += kY * kT;
    r.polygon.outer = Ring{{w, s}, {w + dx, s}, {w + dx, s + dy}, {w, s + dy}};
    g2m::normalise_field_ring(r.polygon.outer, true);
    const int code = g2m::builtin_field_rules_de().landuse_code("farmland");
    REQUIRE(code >= 0);
    r.landuse = static_cast<std::uint8_t>(code);
    g2m::finalize_field_record(r, g2m::builtin_field_rules_de());
    r.flags |= g2m::field_flag::Owned;
    return r;
}

std::shared_ptr<const g2m::FieldTile> tile_of(std::int32_t x, std::int32_t y, std::vector<g2m::FieldRecord> recs) {
    auto t = std::make_shared<g2m::FieldTile>();
    t->key.zone = g2m::geo::UtmZone{32};
    t->key.level = 2;
    t->key.x = x;
    t->key.y = y;
    t->fields = std::move(recs);
    std::sort(t->fields.begin(), t->fields.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    return t;
}

} // namespace

TEST_CASE("field geometry: from an index and a feed", "[fields][field_geometry][field_raster]") {
    rg::FieldIndex index;
    const auto a = record(10, 10'000, 10'000, 200'000, 100'000), b = record(11, 400'000, 10'000, 100'000, 100'000), c = record(12, 600'000, 10'000, 100'000, 100'000);
    index.put_tile(tile_of(kX, kY, {a, b, c}));
    // a table of two slots only: the third field (the highest id) gets none
    rg::FieldTableConfig table;
    table.layers = 1;
    table.width = 8;
    table.height = 1;
    rg::FieldTableFeed feed(table, default_chain(), looks());
    feed.update(index, rg::CivilDate{2027, 5, 20});
    REQUIRE(feed.slot_of(a.id) == 0);
    REQUIRE(feed.slot_of(b.id) == 1);
    REQUIRE(feed.slot_of(c.id) == -1);
    const auto g = rg::FieldGeometry::build(index, feed);
    REQUIRE(g->size() == 2);
    CHECK(g->skipped_no_slot() == 1);
    CHECK(g->field(0).id == a.id);
    CHECK(g->field(0).slot == 0);
    CHECK(g->field(1).id == b.id);
    CHECK(g->field(1).slot == 1);
    // the outline is the record's own, its area exact
    CHECK(g->field(0).area_mm2 == static_cast<std::int64_t>(a.area_mm2));
    CHECK(g->field(0).bbox == std::array<std::int64_t, 4>{a.bbox.w, a.bbox.s, a.bbox.e, a.bbox.n});
    CHECK(g->points()[g->field(0).first_point] == a.polygon.outer[0]);
    // the same index and feed give the same content
    CHECK(rg::FieldGeometry::build(index, feed)->content_hash() == g->content_hash());
}

TEST_CASE("field geometry: the streamer publishes it and shares it across a day", "[fields][field_geometry][field_streamer][field_raster]") {
    const auto a = record(40, 100'000, 100'000, 200'000, 150'000);
    const auto t = tile_of(kX, kY, {a});
    std::map<g2m::TileKey, std::shared_ptr<const g2m::FieldTile>> tiles;
    tiles[t->key] = t;
    rg::FieldTileFetch fetch = [&](const g2m::TileKey& k) -> std::shared_ptr<const g2m::FieldTile> {
        const auto it = tiles.find(k);
        return it != tiles.end() ? it->second : std::make_shared<const g2m::FieldTile>();
    };
    auto board = std::make_shared<rg::FieldColourBoard>();
    rg::FieldStreamerConfig scfg;
    scfg.reach_m = 100.0;
    scfg.fetches_per_step = 16;
    rg::FieldStreamer s(scfg, g2m::geo::UtmZone{32}, fetch, default_chain(), looks(), board);
    s.set_focus((kX + 0.5) * 1024.0, (kY + 0.5) * 1024.0);
    s.set_day({2027, 5, 20});
    REQUIRE(s.step());
    const auto snap1 = board->current();
    REQUIRE(snap1->geometry != nullptr);
    REQUIRE(snap1->geometry->size() == 1);
    CHECK(snap1->geometry->field(0).id == a.id);
    CHECK(snap1->geometry->field(0).slot == 0);
    // a new day changes the rows, not a slot or an outline: the geometry is the same object
    s.set_day({2027, 9, 10});
    REQUIRE(s.step());
    const auto snap2 = board->current();
    CHECK(snap2->version > snap1->version);
    CHECK(snap2->geometry == snap1->geometry);
    // disabling publishes an empty board, without geometry
    s.set_enabled(false);
    REQUIRE(s.step());
    CHECK(board->current()->geometry == nullptr);
}

// ---- the streamer ------------------------------------------------------------------------------------------------

namespace {

constexpr double kCamE = kE0 + 300.3, kCamN = kN0 + 700.7;

// Steps until the streamer has nothing left to build, collecting the pages taken after every step.
std::vector<rg::FieldRasterPage> run_to_idle(rg::FieldRasterStreamer& s, int max_steps = 400) {
    std::vector<rg::FieldRasterPage> out;
    for (int i = 0; i < max_steps; ++i) {
        const bool built = s.step();
        s.take_pages(1000, out);
        if (!built && !s.pending()) break;
    }
    return out;
}

// Which of the wanted pages (the camera's windows at both levels) lie within the stored range of one of the boxes: an
// independent bbox overlap, not the geometry's bin index.
std::set<rg::FieldPageKey> touching_pages(const rg::FieldRasterConfig& c, double cam_e, double cam_n, const std::vector<std::array<std::int64_t, 4>>& boxes) {
    std::set<rg::FieldPageKey> out;
    for (int level = 0; level < 2; ++level) {
        const auto& lv = c.levels[static_cast<std::size_t>(level)];
        const std::int64_t page = c.page_mm(level), range = static_cast<std::int64_t>(c.sd_range_texels) * lv.texel_mm;
        const rg::FieldPageKey center = rg::page_key_at(c, level, static_cast<std::int64_t>(std::floor(cam_e * 1000.0)), static_cast<std::int64_t>(std::floor(cam_n * 1000.0)));
        for (int dy = -lv.toroid / 2 + 1; dy <= lv.toroid / 2; ++dy)
            for (int dx = -lv.toroid / 2 + 1; dx <= lv.toroid / 2; ++dx) {
                const rg::FieldPageKey k{level, center.px + dx, center.py + dy};
                const std::int64_t e0 = static_cast<std::int64_t>(k.px) * page, n0 = static_cast<std::int64_t>(k.py) * page;
                for (const auto& b : boxes)
                    if (b[2] >= e0 - range && b[0] <= e0 + page + range && b[3] >= n0 - range && b[1] <= n0 + page + range) {
                        out.insert(k);
                        break;
                    }
            }
    }
    return out;
}

std::array<std::int64_t, 4> bbox_of(const rg::FieldGeometry::Source& s) {
    std::array<std::int64_t, 4> b{s.polygon.outer[0].x, s.polygon.outer[0].y, s.polygon.outer[0].x, s.polygon.outer[0].y};
    for (const PointMm& p : s.polygon.outer) {
        b[0] = std::min(b[0], p.x);
        b[1] = std::min(b[1], p.y);
        b[2] = std::max(b[2], p.x);
        b[3] = std::max(b[3], p.y);
    }
    return b;
}

// Fields around the camera at distances that touch only some of the pages: one on the camera's page, one 2.8 km east, one
// 3.3 km west (inside the far window, outside the near one).
std::vector<rg::FieldGeometry::Source> spread(std::int32_t slot_east = 1) {
    std::vector<rg::FieldGeometry::Source> s;
    s.push_back(source(1, 0, rect_m(200, 600, 400, 800)));
    s.push_back(source(2, slot_east, rect_m(2800, 700, 3000, 900)));
    s.push_back(source(3, 2, rect_m(-3300, 400, -3100, 600)));
    return s;
}

} // namespace

TEST_CASE("field raster streamer: nothing before a camera and a geometry; the pages are the raster's own", "[fields][field_raster]") {
    rg::FieldRasterStreamer s(cfg());
    CHECK_FALSE(s.step());
    s.set_camera(kCamE, kCamN);
    CHECK_FALSE(s.step()); // no geometry yet
    CHECK(s.stats().rasters == 0);
    const auto g = rg::FieldGeometry::build_from(spread());
    s.set_geometry(g);
    CHECK(s.pending());
    const auto pages = run_to_idle(s);
    CHECK(pages.size() == 72);
    CHECK_FALSE(s.pending());
    CHECK(s.stats().resident == 72);
    CHECK(s.stats().wanted == 72);
    CHECK(s.stats().rasters == 72);
    CHECK(s.stats().level[0].rasters == 36);
    CHECK(s.stats().level[1].rasters == 36);
    CHECK(s.stats().level[0].raster_ms_max >= s.stats().level[0].raster_ms_mean);
    const rg::FieldRaster raster(g);
    rg::FieldRaster::Scratch scratch;
    std::vector<std::uint8_t> bytes;
    std::set<std::int32_t> layers;
    int with_content = 0;
    for (const auto& p : pages) {
        CHECK(p.layer == rg::id_layer_of(cfg(), p.key));
        layers.insert(p.layer);
        raster.rasterise(cfg(), p.key, bytes, scratch);
        CHECK(same_page(p.bytes, bytes));
        CHECK(p.bytes.size() == 256u * 256u * 4u);
        if (std::any_of(p.bytes.begin(), p.bytes.end(), [](std::uint8_t b) { return b != 0; })) ++with_content;
    }
    CHECK(layers.size() == 72);
    CHECK(with_content >= 3); // the premise: the fields' pages are not all empty
    // The same pointer again, or no new geometry: nothing to do.
    s.set_geometry(g);
    CHECK_FALSE(s.pending());
    CHECK_FALSE(s.step());
}

TEST_CASE("field raster streamer: nearest first, near level before far", "[fields][field_raster]") {
    rg::FieldRasterStreamer s(cfg());
    s.set_camera(kCamE, kCamN);
    s.set_geometry(rg::FieldGeometry::build_from(spread()));
    std::vector<rg::FieldRasterPage> order;
    for (int i = 0; i < 72; ++i) {
        REQUIRE(s.step());
        s.take_pages(8, order);
    }
    REQUIRE(order.size() == 72);
    CHECK_FALSE(s.step());
    // the camera's own near page first
    CHECK(order[0].key == rg::page_key_at(cfg(), 0, static_cast<std::int64_t>(std::floor(kCamE * 1000.0)), static_cast<std::int64_t>(std::floor(kCamN * 1000.0))));
    double last = -1.0;
    for (std::size_t i = 0; i < 72; ++i) {
        const auto& k = order[i].key;
        CHECK(k.level == (i < 36 ? 0 : 1)); // the near window, then the far one
        const double page_m = static_cast<double>(cfg().page_mm(k.level)) / 1000.0;
        const double dx = (k.px + 0.5) * page_m - kCamE, dy = (k.py + 0.5) * page_m - kCamN;
        const double d2 = dx * dx + dy * dy;
        if (i == 36) last = -1.0;
        INFO("page " << i << " level " << k.level << " " << k.px << "," << k.py);
        CHECK(d2 >= last);
        last = d2;
    }
}

TEST_CASE("field raster streamer: an equal geometry rebuilds nothing", "[fields][field_raster]") {
    rg::FieldRasterStreamer s(cfg());
    s.set_camera(kCamE, kCamN);
    s.set_geometry(rg::FieldGeometry::build_from(spread()));
    run_to_idle(s);
    REQUIRE(s.stats().rasters == 72);
    // a new geometry object with the same fields, in another order: every page's signature is the same
    auto again = spread();
    std::reverse(again.begin(), again.end());
    s.set_geometry(rg::FieldGeometry::build_from(again));
    CHECK(s.pending());
    const auto pages = run_to_idle(s);
    CHECK(pages.empty());
    CHECK(s.stats().rasters == 72);
    CHECK(s.stats().skipped_same_signature == 72);
    CHECK(s.stats().geometries == 2);
    CHECK(s.stats().resident == 72);
}

TEST_CASE("field raster streamer: a slot change re-rasterises exactly the pages that touch the field", "[fields][field_raster]") {
    rg::FieldRasterStreamer s(cfg());
    s.set_camera(kCamE, kCamN);
    const auto base = spread();
    s.set_geometry(rg::FieldGeometry::build_from(base));
    run_to_idle(s);
    REQUIRE(s.stats().rasters == 72);

    // field 2 moves from slot 1 to slot 5 (its row of the table changed place): only the pages near it change
    const auto moved_sources = spread(5);
    const auto expect = touching_pages(cfg(), kCamE, kCamN, {bbox_of(base[1])});
    REQUIRE(expect.size() >= 2);
    REQUIRE(expect.size() < 20); // the premise: a few pages, not all of them
    s.set_geometry(rg::FieldGeometry::build_from(moved_sources));
    const auto pages = run_to_idle(s);
    std::set<rg::FieldPageKey> got;
    for (const auto& p : pages) got.insert(p.key);
    CHECK(pages.size() == got.size());
    CHECK(got == expect);
    CHECK(s.stats().rasters == 72 + expect.size());
    CHECK(s.stats().skipped_same_signature == 72 - expect.size());
    // and the rebuilt pages carry the new slot
    const rg::FieldRaster raster(rg::FieldGeometry::build_from(moved_sources));
    rg::FieldRaster::Scratch scratch;
    std::vector<std::uint8_t> bytes;
    for (const auto& p : pages) {
        raster.rasterise(cfg(), p.key, bytes, scratch);
        CHECK(same_page(p.bytes, bytes));
    }

    // field 2 leaves and another field takes its slot, west of the camera: both places change, nothing else
    std::vector<rg::FieldGeometry::Source> reused;
    reused.push_back(base[0]);
    reused.push_back(base[2]);
    reused.push_back(source(4, 5, rect_m(-1200, 1000, -1000, 1200)));
    const auto expect2 = touching_pages(cfg(), kCamE, kCamN, {bbox_of(base[1]), bbox_of(reused[2])});
    s.set_geometry(rg::FieldGeometry::build_from(reused));
    std::set<rg::FieldPageKey> got2;
    for (const auto& p : run_to_idle(s)) got2.insert(p.key);
    CHECK(got2 == expect2);
}

TEST_CASE("field raster streamer: the toroid replaces the trailing pages", "[fields][field_raster]") {
    rg::FieldRasterStreamer s(cfg());
    s.set_camera(kCamE, kCamN);
    s.set_geometry(rg::FieldGeometry::build_from(spread()));
    // build everything but take nothing, so the mailbox holds 72 pages
    for (int i = 0; i < 72; ++i) REQUIRE(s.step());
    REQUIRE(s.stats().mailbox == 72);
    const rg::FieldPageKey cam_page = rg::page_key_at(cfg(), 0, static_cast<std::int64_t>(std::floor(kCamE * 1000.0)), static_cast<std::int64_t>(std::floor(kCamN * 1000.0)));
    // one near page east (the camera stays in its far page)
    REQUIRE(cam_page.px % 4 != 3);
    s.set_camera(kCamE + 1024.0, kCamN);
    REQUIRE(s.step()); // replans and builds the first page of the new column
    std::vector<rg::FieldRasterPage> got;
    s.take_pages(1000, got);
    // the old column's pages (6 near pages, px = cam - 2) are stale: dropped, not handed out; the pages of the other
    // columns and the far level are still right
    int near_pages = 0, far_pages = 0;
    std::set<std::int32_t> layers;
    for (const auto& p : got) {
        (p.key.level == 0 ? near_pages : far_pages) += 1;
        layers.insert(p.layer);
        if (p.key.level == 0) {
            CHECK(p.key.px >= cam_page.px - 1);
            CHECK(p.key.px <= cam_page.px + 4);
        }
    }
    CHECK(far_pages == 36);
    CHECK(near_pages == 36 - 6 + 1); // 30 still-wanted pages plus the one just built
    CHECK(layers.size() == got.size());
    CHECK(s.stats().pending == 5);
    // the 6 new pages of column cam.px + 4 take the layers of the leaving column cam.px - 2
    const auto run = run_to_idle(s);
    std::set<std::int32_t> new_layers;
    for (const auto& p : got)
        if (p.key.level == 0 && p.key.px == cam_page.px + 4) new_layers.insert(p.layer);
    for (const auto& p : run) {
        CHECK(p.key.px == cam_page.px + 4);
        new_layers.insert(p.layer);
    }
    std::set<std::int32_t> leaving;
    for (int dy = -2; dy <= 3; ++dy) leaving.insert(rg::id_layer_of(cfg(), {0, cam_page.px - 2, cam_page.py + dy}));
    CHECK(new_layers == leaving);
    CHECK(s.stats().resident == 72);
    // a far move: both windows replaced, 72 pages again
    s.set_camera(kCamE + 40000.0, kCamN - 30000.0);
    const auto far_run = run_to_idle(s);
    CHECK(far_run.size() == 72);
}

TEST_CASE("field raster streamer: the worker thread builds the pages and stops", "[fields][field_raster]") {
    rg::FieldRasterStreamer s(cfg());
    const auto g = rg::FieldGeometry::build_from(spread());
    s.start();
    s.set_camera(kCamE, kCamN);
    s.set_geometry(g);
    std::vector<rg::FieldRasterPage> pages;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (pages.size() < 72 && std::chrono::steady_clock::now() < deadline) {
        s.take_pages(8, pages);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(pages.size() == 72);
    // a camera move into another page is noticed
    s.set_camera(kCamE + 1024.0, kCamN);
    const auto deadline2 = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (s.pending() && std::chrono::steady_clock::now() < deadline2) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK_FALSE(s.pending());
    CHECK(s.stats().rasters == 72 + 6);
    s.stop();
    const rg::FieldRaster raster(g);
    rg::FieldRaster::Scratch scratch;
    std::vector<std::uint8_t> bytes;
    for (std::size_t i = 0; i < pages.size(); i += 9) {
        raster.rasterise(cfg(), pages[i].key, bytes, scratch);
        CHECK(same_page(pages[i].bytes, bytes));
    }
    s.stop(); // idempotent
}

// ---- cost ---------------------------------------------------------------------------------------------------------

namespace {

// A concave star of m edges (with a hole when asked) around (cx, cy) metres of the scene origin.
rg::FieldGeometry::Source star(std::uint64_t id, std::int32_t slot, double cx, double cy, double r, int m, bool hole) {
    Ring outer;
    for (int k = 0; k < m; ++k) {
        const double a = 6.283185307179586 * k / m, rr = r * (0.55 + 0.45 * ((k * 7) % 5) / 4.0);
        outer.push_back(pt(kE0 + cx + rr * std::cos(a), kN0 + cy + rr * std::sin(a)));
    }
    std::vector<Ring> holes;
    if (hole) holes.push_back(rect_m(cx - r * 0.15, cy - r * 0.15, cx + r * 0.15, cy + r * 0.15));
    return source(id, slot, std::move(outer), std::move(holes));
}

} // namespace

TEST_CASE("field raster: cost per page on dense synthetic fields", "[.][field_raster][perf]") {
    // Rhein-Main has about 26,000 fields on 56,000 ha: 40 a km^2 on average; a town edge several times that.
    struct Case {
        const char* name;
        int fields_per_km2;
        int edges;
    };
    for (const Case c : {Case{"typical 40 fields/km2, 60 edges", 40, 60}, Case{"dense 150 fields/km2, 80 edges", 150, 80}, Case{"town 400 fields/km2, 120 edges", 400, 120}}) {
        std::vector<rg::FieldGeometry::Source> s;
        Lcg rng;
        std::int32_t slot = 0;
        const int pages = 4; // 4 x 4 near pages of fields around the origin
        for (int i = 0; i < c.fields_per_km2 * pages * pages; ++i) {
            const double cx = rng.next() * 1024.0 * pages, cy = rng.next() * 1024.0 * pages;
            const double r = 400.0 / std::sqrt(static_cast<double>(c.fields_per_km2)) * 1.6;
            s.push_back(star(static_cast<std::uint64_t>(i + 1), slot++, cx, cy, r, c.edges, (i % 3) == 0));
        }
        const auto g = rg::FieldGeometry::build_from(std::move(s));
        const rg::FieldRaster raster(g);
        rg::FieldRaster::Scratch scratch;
        std::vector<std::uint8_t> bytes;
        for (int level = 0; level < 2; ++level) {
            std::vector<double> ms;
            const int span = level == 0 ? pages : 1;
            const double page_m = level == 0 ? 1024.0 : 4096.0;
            for (int py = 0; py < span; ++py)
                for (int px = 0; px < span; ++px) {
                    const rg::FieldPageKey key{level, static_cast<std::int32_t>(kE0 / page_m) + px, static_cast<std::int32_t>(kN0 / page_m) + py};
                    const auto t0 = std::chrono::steady_clock::now();
                    raster.rasterise(cfg(), key, bytes, scratch);
                    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
                }
            double mean = 0.0;
            for (double v : ms) mean += v;
            mean /= static_cast<double>(ms.size());
            std::printf("RG_FIELD_RASTER cost %s, level %d: %zu pages, mean %.2f ms, max %.2f ms (%zu fields in the geometry)\n", c.name, level, ms.size(), mean,
                        *std::max_element(ms.begin(), ms.end()), g->size());
        }
    }
}

// ---- the census and the drive check (F4 part 2) -------------------------------------------------------------------

TEST_CASE("field census: edge census and near/far agreement of the shared function on a synthetic scene", "[fields][field_raster][field_census]") {
    // The scene at four times the size, the camera in its south-west corner: the near reach (1500 m) holds most of it,
    // the pentagon lies in the far band (1500-2500 m).
    const auto g = rg::FieldGeometry::build_from(scene(4.0));
    const rg::FieldCensus c = rg::field_raster_census(cfg(), g, kE0 + 250.0, kN0 + 250.0, 4000, 7);
    std::printf("RG_FIELD_RASTER census near: checked %d wrong %d measured %d p50 %.4f p99 %.4f max %.4f m\n", c.near_level.checked, c.near_level.wrong,
                c.near_level.measured, c.near_level.p50, c.near_level.p99, c.near_level.max);
    std::printf("RG_FIELD_RASTER census far:  checked %d wrong %d measured %d p50 %.4f p99 %.4f max %.4f m\n", c.far_level.checked, c.far_level.wrong,
                c.far_level.measured, c.far_level.p50, c.far_level.p99, c.far_level.max);
    std::printf("RG_FIELD_RASTER census agreement: %d of %d (near wrong %d, far wrong %d), %d pages\n", c.agree_same, c.agree_checked, c.agree_near_wrong,
                c.agree_far_wrong, c.pages_rasterised);
    CHECK(c.fields_in_range == 4);
    CHECK(c.near_level.checked > 1000);
    CHECK(c.far_level.checked > 100);
    CHECK(c.near_level.measured > 500);
    CHECK(c.far_level.measured > 50);
    CHECK(c.near_level.wrong == 0);
    CHECK(c.far_level.wrong == 0);
    CHECK(c.near_level.p99 <= 0.1);  // the farm's FR: 0.09 m
    CHECK(c.far_level.p99 <= 0.25);  // the farm's FR: 0.22 m
    CHECK(c.agree_checked > 1000);
    CHECK(c.agree_same == c.agree_checked);
    CHECK(c.agree_near_wrong == 0);
    CHECK(c.agree_far_wrong == 0);
    // The same inputs, the same census.
    const rg::FieldCensus again = rg::field_raster_census(cfg(), g, kE0 + 250.0, kN0 + 250.0, 4000, 7);
    CHECK(again.near_level.p99 == c.near_level.p99);
    CHECK(again.agree_same == c.agree_same);
    CHECK(again.near_level.checked == c.near_level.checked);
}

TEST_CASE("field drive: reach 1500 m at 83 m/s and 305 ms a page installs every page in time", "[fields][field_raster][field_drive]") {
    // Fields do not matter to the plan: an empty geometry builds a page in microseconds and the virtual clock charges the
    // 305 ms of the farm's slowest (town) page. 83 m/s = 300 km/h; the camera drives 90 s along an axis and a diagonal.
    int worst_late = 0;
    for (double heading : {0.0, 90.0, 180.0, 270.0, 45.0, 135.0, 225.0, 315.0, 20.0}) {
        for (double offset : {10.0, 500.0, 990.0}) {
            rg::FieldDriveSpec s;
            s.start_east_m = kE0 + 1024.0 * 3 + offset;
            s.start_north_m = kN0 + 1024.0 * 3 + 1024.0 - offset;
            s.heading_deg = heading;
            s.speed_mps = 83.0;
            s.seconds = 90.0;
            s.raster_ms = 305.0;
            const rg::FieldDriveResult r = rg::field_drive_late_pages(cfg(), s);
            INFO("heading " << heading << " offset " << offset);
            CHECK(r.late_near_pages == 0);
            CHECK(r.late_far_pages == 0);
            worst_late = std::max(worst_late, r.late_near_pages);
            CHECK(r.pages_built > 10);
        }
    }
    std::printf("RG_FIELD_RASTER drive reach 1500, 305 ms, 83 m/s: worst late near pages %d\n", worst_late);
}

TEST_CASE("field drive: the old reach of 1800 m goes late once a page costs enough, 1500 m holds longer", "[fields][field_raster][field_drive]") {
    // The margin after a page change is 2048 m minus the reach: 548 m (6.6 s) at 1500, 248 m (3.0 s) at 1800. A column
    // of six pages at 305 ms is 1.8 s and a diagonal change twice that, so both hold at 305 ms; the reach shows in how slow
    // a page may get. Record the first raster time (steps of 50 ms) at which each reach goes late on the worst heading.
    const auto first_late = [&](double reach_m) {
        for (double ms = 100.0; ms <= 8000.0; ms += 100.0) {
            for (double heading : {0.0, 45.0, 90.0, 225.0}) {
                rg::FieldDriveSpec s;
                s.start_east_m = kE0 + 1024.0 * 3 + 10.0;
                s.start_north_m = kN0 + 1024.0 * 3 + 10.0;
                s.heading_deg = heading;
                s.seconds = 90.0;
                s.raster_ms = ms;
                s.near_reach_m = reach_m;
                if (rg::field_drive_late_pages(cfg(), s).late_near_pages > 0) return ms;
            }
        }
        return 1.0e9;
    };
    const double at_1500 = first_late(1500.0), at_1800 = first_late(1800.0);
    std::printf("RG_FIELD_RASTER drive first late raster time: reach 1500 -> %.0f ms, reach 1800 -> %.0f ms (83 m/s)\n", at_1500, at_1800);
    CHECK(at_1800 < at_1500); // the smaller margin goes late at a cheaper page
    CHECK(at_1500 > 305.0);
}

TEST_CASE("field drive: a page that costs six seconds goes late at reach 1500", "[fields][field_raster][field_drive]") {
    // The negative control of the drive check: the function does count late pages when the worker cannot keep up.
    rg::FieldDriveSpec s;
    s.start_east_m = kE0 + 1024.0 * 3 + 10.0;
    s.start_north_m = kN0 + 1024.0 * 3 + 10.0;
    s.heading_deg = 45.0;
    s.seconds = 90.0;
    s.raster_ms = 6000.0;
    const rg::FieldDriveResult slow = rg::field_drive_late_pages(cfg(), s);
    std::printf("RG_FIELD_RASTER drive 6000 ms a page, reach 1500, diagonal: late near %d, late far %d, late frames %d, max missing %d\n", slow.late_near_pages,
                slow.late_far_pages, slow.late_near_frames, slow.max_missing_near);
    CHECK(slow.late_near_pages > 0);
    CHECK(slow.late_near_frames > 0);
    // A parked camera is never late, whatever a page costs.
    s.speed_mps = 0.0;
    CHECK(rg::field_drive_late_pages(cfg(), s).late_near_pages == 0);
}

TEST_CASE("field edges: the long outline edges point into their field", "[fields][field_raster][field_edges]") {
    // The 140 x 90 m rectangle turned 23 degrees about (150, 150): its two long sides are the only edges of 130 m or more.
    for (bool reversed : {false, true}) { // source() normalises the winding, so both feed the same ring; the loop pins that
        const double a = 23.0 * 3.14159265358979 / 180.0, c = std::cos(a), s = std::sin(a);
        std::vector<std::pair<double, double>> corners{{-70, -45}, {70, -45}, {70, 45}, {-70, 45}};
        if (reversed) std::reverse(corners.begin(), corners.end());
        Ring r;
        for (const auto& [x, y] : corners) r.push_back(pt(kE0 + 150 + x * c - y * s, kN0 + 150 + x * s + y * c));
        std::vector<rg::FieldGeometry::Source> src;
        src.push_back(source(1001, 3, std::move(r)));
        const auto g = rg::FieldGeometry::build_from(std::move(src));
        const auto edges = rg::field_long_edges(*g, kE0 + 150.0, kN0 + 150.0, 0.0, 200.0, 130.0, 8);
        INFO("reversed " << reversed);
        REQUIRE(edges.size() == 2);
        for (const rg::FieldEdgeView& e : edges) {
            CHECK(e.id == 1001);
            CHECK(e.length_m == Catch::Approx(140.0).margin(0.01));
            CHECK(std::hypot(e.in_x, e.in_y) == Catch::Approx(1.0).margin(1e-9));
            // one step in is closer to the centre than the edge's midpoint is (the long sides lie 45 m from it)
            const double before = std::hypot(e.mid_east_m - (kE0 + 150.0), e.mid_north_m - (kN0 + 150.0));
            const double after = std::hypot(e.mid_east_m + e.in_x * 10.0 - (kE0 + 150.0), e.mid_north_m + e.in_y * 10.0 - (kN0 + 150.0));
            CHECK(after < before);
            CHECK(before == Catch::Approx(45.0).margin(0.05));
        }
    }
    // a range that holds neither edge, and a length no edge reaches, give nothing; the count caps
    const auto g = rg::FieldGeometry::build_from(scene(1.0));
    CHECK(rg::field_long_edges(*g, kE0 + 150.0, kN0 + 150.0, 300.0, 400.0, 130.0, 8).empty());
    CHECK(rg::field_long_edges(*g, kE0 + 150.0, kN0 + 150.0, 0.0, 600.0, 1000.0, 8).empty());
    CHECK(rg::field_long_edges(*g, kE0 + 150.0, kN0 + 150.0, 0.0, 600.0, 50.0, 3).size() == 3);
}

TEST_CASE("field census: abutting strips report", "[.][diag][field_census]") {
    // Real parcels touch: strips 20-70 m wide side by side (turned 17 degrees), what the synthetic scene above leaves out. Prints
    // the census so the real-store numbers can be read against a scene with the same property.
    std::vector<rg::FieldGeometry::Source> src;
    const double a = 17.0 * 3.14159265358979 / 180.0, c = std::cos(a), s = std::sin(a);
    double x = -400.0;
    Lcg rng;
    for (int i = 0; i < 26; ++i) {
        const double w = 20.0 + rng.next() * 50.0;
        Ring r;
        for (const auto& [px, py] : std::vector<std::pair<double, double>>{{x, -150}, {x + w, -150}, {x + w, 150}, {x, 150}})
            r.push_back(pt(kE0 + 600.0 + px * c - py * s, kN0 + 600.0 + px * s + py * c));
        src.push_back(source(2000 + i, i, std::move(r)));
        x += w;
    }
    const auto g = rg::FieldGeometry::build_from(std::move(src));
    const rg::FieldCensus cen = rg::field_raster_census(cfg(), g, kE0 + 600.0, kN0 + 600.0, 20000, 3);
    std::printf("RG_F4 abutting strips near: checked %d wrong %d (%.4f) measured %d p50 %.4f p99 %.4f max %.4f m\n", cen.near_level.checked,
                cen.near_level.wrong, cen.near_level.wrong_share(), cen.near_level.measured, cen.near_level.p50, cen.near_level.p99, cen.near_level.max);
    std::printf("RG_F4 abutting strips far:  checked %d wrong %d (%.4f) measured %d p50 %.4f p99 %.4f max %.4f m\n", cen.far_level.checked,
                cen.far_level.wrong, cen.far_level.wrong_share(), cen.far_level.measured, cen.far_level.p50, cen.far_level.p99, cen.far_level.max);
}

// ---- real store (hidden): what the edge census misses on the Hessen fields ----------------------------------------
//
// The fields layer around the spawn of world_config_rhein_main_hessen_fields.json (RG_G2M_CACHE's baked derived store),
// slots from a default FieldTableFeed, the census on that geometry, then every outline edge of the level's ring sampled
// once per texel of length within two texels of the edge, and for the worst samples what the lookup did: whether the
// hop texel (b) won, and the nearest texel's (a) own extrapolation against the exact distance of its field.
TEST_CASE("field census: the worst real-store samples", "[.][realdata][diag][field_census]") {
    std::string err;
    auto wc = rg::load_world_config(std::string(RG_SOURCE_DIR) + "/data/world/world_config_rhein_main_hessen_fields.json", &err);
    INFO(err);
    REQUIRE(wc);
    auto terrain = rg::WorldTerrain::open(*wc, &err);
    INFO(err);
    REQUIRE(terrain);
    REQUIRE(terrain->has_fields_layer());
    const double se = 465364.0, sn = 5552485.0; // the spawn, UTM 32
    const double reach_m = 3300.0;
    rg::FieldIndex idx;
    const g2m::geom::BoxMm box{static_cast<std::int64_t>((se - reach_m) * 1000), static_cast<std::int64_t>((sn - reach_m) * 1000),
                               static_cast<std::int64_t>((se + reach_m) * 1000), static_cast<std::int64_t>((sn + reach_m) * 1000)};
    for (const auto& k : rg::FieldIndex::keys_for(g2m::geo::UtmZone{32}, box, rg::FieldIndex::neighbour_radius())) {
        auto t = terrain->field_tile(k, g2m::world::Priority::Render);
        if (t) idx.put_tile(t);
    }
    rg::FieldTableFeed feed(rg::FieldTableConfig{}, default_chain(), looks());
    feed.update(idx, rg::CivilDate{2027, 6, 20});
    const auto g = rg::FieldGeometry::build(idx, feed);
    std::printf("RG_DIAG fields=%zu skipped_no_slot=%zu\n", g->size(), g->skipped_no_slot());

    const auto cen = rg::field_raster_census(cfg(), g, se, sn, 20000, 11);
    std::printf("RG_DIAG census near checked %d wrong %d measured %d p50 %.3f p99 %.3f max %.3f | far checked %d wrong %d p99 %.3f max %.3f\n",
                cen.near_level.checked, cen.near_level.wrong, cen.near_level.measured, cen.near_level.p50, cen.near_level.p99, cen.near_level.max,
                cen.far_level.checked, cen.far_level.wrong, cen.far_level.p99, cen.far_level.max);
    for (const double corner : {1.5, 6.0}) {
        const auto c = rg::field_raster_census(cfg(), g, se, sn, 20000, 11, corner);
        std::printf("RG_DIAG census corner %.1f texels: near p99 %.3f long edges n %d p99 %.3f wrong %d/%d | far p99 %.3f long edges n %d p99 %.3f wrong %d/%d | agree %d/%d\n",
                    corner, c.near_level.p99, c.near_level.measured_long, c.near_level.p99_long, c.near_level.wrong, c.near_level.checked, c.far_level.p99,
                    c.far_level.measured_long, c.far_level.p99_long, c.far_level.wrong, c.far_level.checked, c.agree_same, c.agree_checked);
    }

    const rg::FieldRaster raster(g);
    rg::FieldRaster::Scratch scratch;
    std::map<rg::FieldPageKey, std::vector<std::uint8_t>> pages;
    const auto fdiv = [](std::int64_t a, std::int64_t b) { return a / b - (((a % b != 0) && ((a < 0) != (b < 0))) ? 1 : 0); };
    const auto texel = [&](int level, std::int64_t tx, std::int64_t ty) {
        const std::int64_t n = cfg().id_texels;
        const rg::FieldPageKey key{level, static_cast<std::int32_t>(fdiv(tx, n)), static_cast<std::int32_t>(fdiv(ty, n))};
        auto it = pages.find(key);
        if (it == pages.end()) {
            std::vector<std::uint8_t> bytes;
            raster.rasterise(cfg(), key, bytes, scratch);
            it = pages.emplace(key, std::move(bytes)).first;
        }
        const std::size_t k = (static_cast<std::size_t>(ty - static_cast<std::int64_t>(key.py) * n) * static_cast<std::size_t>(n) +
                               static_cast<std::size_t>(tx - static_cast<std::int64_t>(key.px) * n)) * 4;
        return std::array<std::uint8_t, 4>{it->second[k], it->second[k + 1], it->second[k + 2], it->second[k + 3]};
    };
    const auto row_of_slot = [&](std::uint32_t slot_plus1, double e_mm, double n_mm, std::vector<std::uint32_t>& rows) -> long {
        const auto e = static_cast<std::int64_t>(e_mm), n = static_cast<std::int64_t>(n_mm);
        raster.candidates({e, n, e, n}, 20000, rows);
        for (std::uint32_t r : rows)
            if (static_cast<std::uint32_t>(g->field(r).slot) + 1u == slot_plus1) return static_cast<long>(r);
        return -1;
    };

    for (int level = 0; level < 2; ++level) {
        const double ts = static_cast<double>(cfg().levels[static_cast<std::size_t>(level)].texel_mm);
        const double tm = ts / 1000.0;
        const double r_lo = level == 0 ? 0.0 : static_cast<double>(cfg().levels[0].reach_m);
        const double r_hi = level == 0 ? static_cast<double>(cfg().levels[0].reach_m) : cfg().fade_m[0];
        const rg::IdTexelFetch fetch = [&](std::int64_t tx, std::int64_t ty) { return texel(level, tx, ty); };
        struct Bad {
            double err, px, py;
            std::uint32_t got;
            bool hop;
            double sd_got, sd_exact, a_err, a_sd_exact, b_dist, width;
            int inside;
            double turn;
        };
        std::vector<Bad> bad;
        std::vector<std::uint32_t> rows, rows2;
        std::uint64_t s = 0x9E3779B97F4A7C15ull * static_cast<std::uint64_t>(level + 7);
        const auto rnd = [&] {
            s = s * 6364136223846793005ull + 1442695040888963407ull;
            return static_cast<double>((s >> 11) & ((1ull << 53) - 1)) / static_cast<double>(1ull << 53);
        };
        for (std::size_t row = 0; row < g->size(); ++row) {
            const rg::GeomField& f = g->field(row);
            const g2m::geom::PointMm* base = g->points().data() + f.first_point;
            const std::uint32_t n = g->ring_sizes()[f.first_ring];
            for (std::uint32_t i = 0; i < n; ++i) {
                const auto& a = base[i];
                const auto& b = base[i + 1 == n ? 0 : i + 1];
                const double ax = a.x / 1000.0, ay = a.y / 1000.0, bx = b.x / 1000.0, by = b.y / 1000.0, len = std::hypot(bx - ax, by - ay);
                if (len <= 0.0) continue;
                const double mid = std::hypot((ax + bx) * 0.5 - se, (ay + by) * 0.5 - sn);
                if (mid < r_lo || mid >= r_hi) continue;
                const int count = std::max(1, static_cast<int>(len / tm));
                for (int c = 0; c < count; ++c) {
                    const double t = rnd(), d = (rnd() * 2.0 - 1.0) * 2.0 * tm;
                    const double px = ax + (bx - ax) * t + (-(by - ay) / len) * d, py = ay + (by - ay) * t + ((bx - ax) / len) * d;
                    const rg::IdSample got = rg::field_lookup_reference(cfg(), level, fetch, px * 1000.0, py * 1000.0);
                    if (got.slot_plus1 == 0) continue;
                    const long gr = row_of_slot(got.slot_plus1, px * 1000.0, py * 1000.0, rows);
                    if (gr < 0) continue;
                    const double sd_exact = raster.exact_distance(static_cast<std::size_t>(gr), px * 1000.0, py * 1000.0).sd_mm / 1000.0;
                    if (std::abs(sd_exact) >= tm || std::abs(sd_exact) < 0.1) continue;
                    // the lookup, step by step: the nearest texel a and its own extrapolation
                    const auto tx = static_cast<std::int64_t>(std::floor(px * 1000.0 / ts)), ty = static_cast<std::int64_t>(std::floor(py * 1000.0 / ts));
                    const auto ab = texel(level, tx, ty);
                    const rg::IdTexel ta = rg::decode_id_texel(cfg(), level, ab.data());
                    const double cx = (static_cast<double>(tx) + 0.5) * tm, cy = (static_cast<double>(ty) + 0.5) * tm;
                    const double sd_a = ta.sd_m + ta.nx * (px - cx) + ta.ny * (py - cy);
                    const long ar = row_of_slot(ta.slot_plus1, px * 1000.0, py * 1000.0, rows2);
                    const double a_sd_exact = ar >= 0 ? raster.exact_distance(static_cast<std::size_t>(ar), px * 1000.0, py * 1000.0).sd_mm / 1000.0 : 0.0;
                    const bool hop = got.slot_plus1 != ta.slot_plus1 || std::abs(got.sd_m - sd_a) > 1e-9;
                    double b_dist = 0.0;
                    if (hop) {
                        const double hx = px - ta.nx * tm, hy = py - ta.ny * tm;
                        const double bcx = (std::floor(hx / tm) + 0.5) * tm, bcy = (std::floor(hy / tm) + 0.5) * tm;
                        b_dist = std::hypot(px - bcx, py - bcy);
                    }
                    const auto dp = raster.exact_distance(static_cast<std::size_t>(gr), px * 1000.0, py * 1000.0);
                    const auto dc = raster.exact_distance(static_cast<std::size_t>(gr), cx * 1000.0, cy * 1000.0);
                    const double turn = dp.nx * dc.nx + dp.ny * dc.ny;
                    int inside = 0;
                    const auto pe = static_cast<std::int64_t>(px * 1000), pn = static_cast<std::int64_t>(py * 1000);
                    raster.candidates({pe, pn, pe, pn}, 0, rows2);
                    for (std::uint32_t r : rows2)
                        if (raster.exact_distance(r, px * 1000.0, py * 1000.0).sd_mm > 0.0) ++inside;
                    bad.push_back({std::abs(got.sd_m - sd_exact), px, py, got.slot_plus1, hop, got.sd_m, sd_exact, sd_a - a_sd_exact, a_sd_exact, b_dist,
                                   static_cast<double>(g->field(static_cast<std::size_t>(gr)).width_mm) / 1000.0, inside, turn});
                }
            }
        }
        // Lookup variants over the same sample set: 0 the farm's (below one texel, no limits), 1 as shipped (hop clamped to
        // -s_a and never to a's own field), 2 = 1 plus opposed normals, 3 = 1 plus opposed normals where b lies inside its
        // own field.
        {
            const auto variant = [&](int v, double px, double py) {
                const auto at = [&](double e, double n, rg::IdTexel& t, double& cx, double& cy) {
                    const auto tx = static_cast<std::int64_t>(std::floor(e / tm)), ty = static_cast<std::int64_t>(std::floor(n / tm));
                    const auto b4 = texel(level, tx, ty);
                    t = rg::decode_id_texel(cfg(), level, b4.data());
                    cx = (static_cast<double>(tx) + 0.5) * tm;
                    cy = (static_cast<double>(ty) + 0.5) * tm;
                };
                rg::IdSample best;
                rg::IdTexel a, b;
                double cx = 0, cy = 0, bx = 0, by = 0;
                at(px, py, a, cx, cy);
                if (a.slot_plus1 == 0) return best;
                const double sa = a.sd_m + a.nx * (px - cx) + a.ny * (py - cy);
                best = {a.slot_plus1, sa};
                if (sa >= tm) return best;
                at(px - a.nx * tm, py - a.ny * tm, b, bx, by);
                if (b.slot_plus1 == 0) return best;
                double sb = b.sd_m + b.nx * (px - bx) + b.ny * (py - by);
                if (v >= 1) {
                    if (b.slot_plus1 == a.slot_plus1) return best;
                    sb = std::min(sb, -sa);
                }
                if ((v == 2 || (v == 3 && b.sd_m > 0.0)) && a.nx * b.nx + a.ny * b.ny >= 0.0) return best;
                if (sb > best.sd_m) best = {b.slot_plus1, sb};
                return best;
            };
            const std::int64_t range_mm = static_cast<std::int64_t>(cfg().sd_range_texels) * cfg().levels[static_cast<std::size_t>(level)].texel_mm;
            std::uint64_t s2 = 0x51ED27F1ull * static_cast<std::uint64_t>(level + 3);
            const auto rnd2 = [&] {
                s2 = s2 * 6364136223846793005ull + 1442695040888963407ull;
                return static_cast<double>((s2 >> 11) & ((1ull << 53) - 1)) / static_cast<double>(1ull << 53);
            };
            int checked = 0, wrong[4] = {0, 0, 0, 0};
            std::vector<double> errs[4];
            for (std::size_t row = 0; row < g->size(); ++row) {
                const rg::GeomField& f = g->field(row);
                const g2m::geom::PointMm* base = g->points().data() + f.first_point;
                const std::uint32_t n = g->ring_sizes()[f.first_ring];
                for (std::uint32_t i = 0; i < n; ++i) {
                    const auto& a = base[i];
                    const auto& b = base[i + 1 == n ? 0 : i + 1];
                    const double ax = a.x / 1000.0, ay = a.y / 1000.0, bx = b.x / 1000.0, by = b.y / 1000.0, len = std::hypot(bx - ax, by - ay);
                    if (len <= 0.0) continue;
                    const double mid = std::hypot((ax + bx) * 0.5 - se, (ay + by) * 0.5 - sn);
                    if (mid < r_lo || mid >= r_hi) continue;
                    const int count = std::max(1, static_cast<int>(len / tm));
                    for (int c = 0; c < count; ++c) {
                        const double t = rnd2(), d = (rnd2() * 2.0 - 1.0) * 2.0 * tm;
                        const double px = ax + (bx - ax) * t + (-(by - ay) / len) * d, py = ay + (by - ay) * t + ((bx - ax) / len) * d;
                        const auto pe = static_cast<std::int64_t>(px * 1000), pn = static_cast<std::int64_t>(py * 1000);
                        raster.candidates({pe, pn, pe, pn}, range_mm, rows);
                        std::uint32_t owner = 0;
                        double best_depth = 0.0, min_abs = 1e18;
                        for (std::uint32_t r : rows) {
                            const double sd = raster.exact_distance(r, px * 1000.0, py * 1000.0).sd_mm;
                            min_abs = std::min(min_abs, std::abs(sd));
                            const double depth = std::min(sd, static_cast<double>(range_mm));
                            if (sd > 0.0 && depth > best_depth) {
                                best_depth = depth;
                                owner = static_cast<std::uint32_t>(g->field(r).slot) + 1u;
                            }
                        }
                        if (min_abs < 100.0) continue;
                        ++checked;
                        for (int v = 0; v < 4; ++v) {
                            const rg::IdSample got = variant(v, px, py);
                            const std::uint32_t drawn = got.slot_plus1 != 0 && got.sd_m > 0.0 ? got.slot_plus1 : 0u;
                            if (drawn != owner) ++wrong[v];
                            if (got.slot_plus1 == 0) continue;
                            for (std::uint32_t r : rows) {
                                if (static_cast<std::uint32_t>(g->field(r).slot) + 1u != got.slot_plus1) continue;
                                const double sd = raster.exact_distance(r, px * 1000.0, py * 1000.0).sd_mm / 1000.0;
                                if (std::abs(sd) < tm) errs[v].push_back(std::abs(got.sd_m - sd));
                                break;
                            }
                        }
                    }
                }
            }
            for (int v = 0; v < 4; ++v) {
                std::vector<double>& e = errs[v];
                std::sort(e.begin(), e.end());
                const auto q = [&](double p) { return e.empty() ? 0.0 : e[std::min(e.size() - 1, static_cast<std::size_t>(p * static_cast<double>(e.size())))]; };
                std::printf("RG_DIAG level %d variant %d checked %d wrong %d (%.4f) measured %zu p50 %.3f p90 %.3f p99 %.3f max %.3f\n", level, v, checked, wrong[v],
                            checked ? static_cast<double>(wrong[v]) / checked : 0.0, e.size(), q(0.5), q(0.9), q(0.99), e.empty() ? 0.0 : e.back());
            }
        }
        std::sort(bad.begin(), bad.end(), [](const Bad& x, const Bad& y) { return x.err > y.err; });
        std::vector<double> e_all, e_nohop, e_hop, e_overlap, e_wide, e_thin; int big = 0, big_turned = 0, big_hop = 0;
        for (const Bad& b : bad) {
            e_all.push_back(b.err);
            (b.hop ? e_hop : e_nohop).push_back(b.err);
            if (b.inside > 1) e_overlap.push_back(b.err);
            (b.width >= 4.0 * tm ? e_wide : e_thin).push_back(b.err);
            if (b.err > 0.5) {
                ++big;
                if (b.turn < 0.87) ++big_turned;
                if (b.hop) ++big_hop;
            }
        }
        const auto pct = [](std::vector<double> v, double p) {
            if (v.empty()) return 0.0;
            std::sort(v.begin(), v.end());
            return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())))];
        };
        const auto mx = [](const std::vector<double>& v) { return v.empty() ? 0.0 : *std::max_element(v.begin(), v.end()); };
        std::printf("RG_DIAG level %d measured %zu | all p50 %.3f p99 %.3f max %.3f | no hop n %zu p99 %.3f max %.3f | hop n %zu p99 %.3f max %.3f | "
                    "in 2+ fields n %zu p99 %.3f max %.3f\n",
                    level, e_all.size(), pct(e_all, 0.5), pct(e_all, 0.99), mx(e_all), e_nohop.size(), pct(e_nohop, 0.99), mx(e_nohop), e_hop.size(),
                    pct(e_hop, 0.99), mx(e_hop), e_overlap.size(), pct(e_overlap, 0.99), mx(e_overlap));
        std::printf("RG_DIAG level %d field width >= 4 texels n %zu p50 %.3f p99 %.3f max %.3f | narrower n %zu p50 %.3f p99 %.3f max %.3f\n", level, e_wide.size(), pct(e_wide, 0.5), pct(e_wide, 0.99), mx(e_wide), e_thin.size(), pct(e_thin, 0.5), pct(e_thin, 0.99), mx(e_thin));
        std::printf("RG_DIAG level %d errors above 0.5 m: %d, of them the nearest outline piece differs between pixel and texel centre (normals > 30 deg apart) %d, hop %d\n", level, big, big_turned, big_hop);
        for (std::size_t i = 0; i < std::min<std::size_t>(15, bad.size()); ++i) {
            const Bad& b = bad[i];
            std::printf("RG_DIAG   err %.2f at %.1f %.1f slot %u hop %d got %.2f exact %.2f | a extrap-exact %.2f (a exact %.2f) | b dist %.2f | width %.1f inside %d\n",
                        b.err, b.px, b.py, b.got, b.hop ? 1 : 0, b.sd_got, b.sd_exact, b.a_err, b.a_sd_exact, b.b_dist, b.width, b.inside);
        }
    }
}
