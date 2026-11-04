// tests/unit/test_field_colours.cpp - fields plan F3, the colour tier: rg::apply_field_colours (field colour into the
// terrain chunk's vertex colours), the colour hook with a FieldColourBoard, and rg::FieldStreamer (tiles around the focus,
// the day's rows, publishing). Synthetic tiles built with geo2map's own record helpers, as test_field_looks.cpp.
//
// Recorded sabotages (2026-11-04, release; each fails the named cases, reverted):
//   P1 apply_field_colours skips the alpha check (road vertices take the field colour): "paints natural ground inside".
//   P2 the candidates walked in descending id: "overlap takes the lowest id".
//   P3 the vertex point without mesh.origin (chunk-local metres): "paints natural ground inside", "overlap takes
//      the lowest id" and "the hook paints the current snapshot".
//   P4 the hook ignores the board: "the hook paints the current snapshot and clear restores the terrain bytes".
//   P5 field_colours_may_change ignores painted vertices: "may_change is false only for".
//   P6 the cell grid lists a candidate only in its first cell (a field box spanning cells is missed in the others):
//      "the cell grid paints as field_at".
//   S1 the streamer publishes only when the tile set changed (not on a row change): "a new day recolours".
//   S2 tiles outside the wanted set never leave: "a far move drops the old tiles".
//   S3 the wanted tiles in key order, not nearest first: "nearest tile first".
#include "rg/crop_looks.h"
#include "rg/crops.h"
#include "rg/field_colours.h"
#include "rg/field_index.h"
#include "rg/field_looks.h"
#include "rg/field_streamer.h"
#include "rg/terrain_colours.h"

#include "g2m/layer/field_rules.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using g2m::geom::Ring;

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

std::shared_ptr<const rg::CropConfig> crops() {
    static const auto c = [] {
        std::string err;
        auto v = rg::load_crop_config(std::string(RG_SOURCE_DIR) + "/data/world/crops.json", &err);
        INFO(err);
        REQUIRE(v);
        return std::make_shared<const rg::CropConfig>(std::move(*v));
    }();
    return c;
}

std::shared_ptr<const rg::DefaultFieldLooks> default_source() {
    std::string err;
    auto s = rg::DefaultFieldLooks::create(crops(), looks(), &err);
    INFO(err);
    REQUIRE(s);
    return s;
}

std::shared_ptr<const rg::FieldLookChain> default_chain() {
    auto chain = std::make_shared<rg::FieldLookChain>();
    chain->push_back(default_source());
    return chain;
}

g2m::TileKey key(std::int32_t x, std::int32_t y) {
    g2m::TileKey k;
    k.zone = g2m::geo::UtmZone{32};
    k.level = 2;
    k.x = x;
    k.y = y;
    return k;
}

constexpr std::int64_t kT = 1024 * 1000;
constexpr std::int32_t kX = 453, kY = 5428;

// A rectangle of farmland, west/south corner (w, s) in mm relative to tile (kX, kY), size dx x dy mm.
g2m::FieldRecord field(std::int64_t osm, std::int64_t w, std::int64_t s, std::int64_t dx, std::int64_t dy) {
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

// A concave star of m edges around (cx, cy) in tile kX/kY millimetres, optionally with a square hole: real OSM fields
// carry tens to hundreds of edges, and the paint's banded edge index must answer as field_polygon_contains does.
g2m::FieldRecord star_field(std::int64_t osm, std::int64_t cx, std::int64_t cy, std::int64_t r, int m, bool hole) {
    g2m::FieldRecord rec;
    rec.osm_id = osm;
    rec.id = *g2m::pack_field_id(rec.source, osm, 0);
    cx += kX * kT;
    cy += kY * kT;
    for (int k = 0; k < m; ++k) {
        const double a = 6.283185307179586 * k / m, rr = static_cast<double>(r) * (0.55 + 0.45 * ((k * 7) % 5) / 4.0);
        rec.polygon.outer.push_back({cx + static_cast<std::int64_t>(std::llround(rr * std::cos(a))),
                                     cy + static_cast<std::int64_t>(std::llround(rr * std::sin(a)))});
    }
    g2m::normalise_field_ring(rec.polygon.outer, true);
    if (hole) {
        const std::int64_t h = r * 15 / 100;
        Ring ring{{cx - h, cy - h}, {cx - h, cy + h}, {cx + h, cy + h}, {cx + h, cy - h}};
        g2m::normalise_field_ring(ring, false);
        rec.polygon.holes.push_back(std::move(ring));
    }
    const int code = g2m::builtin_field_rules_de().landuse_code("farmland");
    REQUIRE(code >= 0);
    rec.landuse = static_cast<std::uint8_t>(code);
    g2m::finalize_field_record(rec, g2m::builtin_field_rules_de());
    rec.flags |= g2m::field_flag::Owned;
    return rec;
}

std::shared_ptr<const g2m::FieldTile> tile_of(std::int32_t x, std::int32_t y, std::vector<g2m::FieldRecord> recs) {
    auto t = std::make_shared<g2m::FieldTile>();
    t->key = key(x, y);
    t->fields = std::move(recs);
    std::sort(t->fields.begin(), t->fields.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    return t;
}

// 65 x 65 vertices at 1 m from the chunk origin (the L0 layout), natural ground in one colour.
rg::RenderChunk grid_chunk(double e0, double n0) {
    rg::RenderChunk c;
    c.mesh.origin[0] = e0;
    c.mesh.origin[1] = n0;
    for (int y = 0; y < 65; ++y) {
        for (int x = 0; x < 65; ++x) {
            c.mesh.positions.insert(c.mesh.positions.end(), {static_cast<float>(x), static_cast<float>(y), 120.0f});
            c.mesh.normals.insert(c.mesh.normals.end(), {0.0f, 0.0f, 1.0f});
            c.mesh.land_class.push_back(0);
        }
    }
    c.rgba.assign(65 * 65, 0x336633FFu);
    return c;
}

constexpr double kChunkE = kX * 1024.0 + 0.5, kChunkN = kY * 1024.0 + 0.5;

// The independent answer: FieldIndex::field_at_grid at the vertex, then the snapshot's colour.
std::uint32_t expected_px(const rg::FieldColourSnapshot& snap, const rg::RenderChunk& base, std::size_t i) {
    const std::uint32_t px = base.rgba[i];
    if ((px & 0xFF) != 0xFF) return px;
    const double e = base.mesh.origin[0] + base.mesh.positions[3 * i], n = base.mesh.origin[1] + base.mesh.positions[3 * i + 1];
    const g2m::FieldRecord* f = snap.index->field_at_grid(e, n);
    if (f == nullptr) return px;
    const auto c = snap.colour_of(f->id);
    return c ? ((*c << 8) | rg::kFieldKindAlpha) : px;
}

} // namespace

TEST_CASE("field colours: paints natural ground inside a field, keeps roads and the outside", "[fields][field_colours]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    const auto a = field(10, 10'000, 10'000, 20'000, 10'000); // 10..30 x 10..20 m
    const auto b = field(11, 40'000, 30'000, 15'000, 20'000); // 40..55 x 30..50 m
    idx->put_tile(tile_of(kX, kY, {a, b}));
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    snap.rgb = {{a.id, 0xA0B0C0u}, {b.id, 0x102030u}};

    auto chunk = grid_chunk(kChunkE, kChunkN);
    // A road crossing field a (alpha 0): it stays a road.
    for (int x = 0; x < 65; ++x) chunk.rgba[15 * 65 + x] = 0x4C4C5200u;
    const auto base = chunk;
    const auto count = rg::apply_field_colours(chunk, snap);
    CHECK(count.candidates == 2);

    std::size_t in_a = 0, in_b = 0, road = 0;
    for (std::size_t i = 0; i < chunk.rgba.size(); ++i) {
        INFO(i);
        REQUIRE(chunk.rgba[i] == expected_px(snap, base, i));
        if (chunk.rgba[i] == ((0xA0B0C0u << 8) | rg::kFieldKindAlpha)) ++in_a;
        if (chunk.rgba[i] == ((0x102030u << 8) | rg::kFieldKindAlpha)) ++in_b;
        if (chunk.rgba[i] == 0x4C4C5200u) ++road;
    }
    // Vertices at 0.5 + k m: field a holds x 10.5..29.5 (20) by y 10.5..19.5 (10), less the road row y = 15.5.
    CHECK(in_a == 20 * 9);
    CHECK(in_b == 15 * 20);
    CHECK(road == 65);
    CHECK(count.coloured == in_a + in_b);
}

TEST_CASE("field colours: overlap takes the lowest id, and an uncoloured lowest id keeps the terrain", "[fields][field_colours]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    const auto low = field(20, 10'000, 10'000, 20'000, 20'000);  // 10..30
    const auto high = field(21, 20'000, 20'000, 20'000, 20'000); // 20..40, overlaps low on 20..30
    REQUIRE(low.id < high.id);
    idx->put_tile(tile_of(kX, kY, {low, high}));
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    snap.rgb = {{low.id, 0x111111u}, {high.id, 0x222222u}};
    auto chunk = grid_chunk(kChunkE, kChunkN);
    rg::apply_field_colours(chunk, snap);
    const auto at = [&](int x, int y) { return chunk.rgba[static_cast<std::size_t>(y) * 65 + x] >> 8; };
    CHECK(at(25, 25) == 0x111111u); // 25.5, 25.5: both, the lower id
    CHECK(at(35, 35) == 0x222222u); // only high
    CHECK(at(15, 15) == 0x111111u);

    snap.rgb.erase(low.id); // the lowest id holds the point but has no colour: the terrain shows, as the id raster would
    auto chunk2 = grid_chunk(kChunkE, kChunkN);
    rg::apply_field_colours(chunk2, snap);
    CHECK(chunk2.rgba[25 * 65 + 25] == 0x336633FFu);
    CHECK((chunk2.rgba[35 * 65 + 35] >> 8) == 0x222222u);
}

TEST_CASE("field colours: the hook paints the current snapshot and clear restores the terrain bytes", "[fields][field_colours]") {
    auto board = std::make_shared<rg::FieldColourBoard>();
    REQUIRE(board->current() != nullptr);
    CHECK(board->version() == 0);
    const auto with = rg::chunk_colour_hook({}, board);
    const auto without = rg::chunk_colour_hook({});

    auto plain = grid_chunk(kChunkE, kChunkN);
    without(plain);
    auto c0 = grid_chunk(kChunkE, kChunkN);
    with(c0);
    CHECK(c0.rgba == plain.rgba); // an empty board: the old bytes

    auto idx = std::make_shared<rg::FieldIndex>();
    const auto a = field(30, 0, 0, 64'000, 64'000);
    idx->put_tile(tile_of(kX, kY, {a}));
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    snap.rgb = {{a.id, 0x80C040u}};
    CHECK(board->publish(snap) == 1);
    auto c1 = grid_chunk(kChunkE, kChunkN);
    with(c1);
    CHECK(c1.rgba != plain.rgba);
    CHECK(c1.rgba[32 * 65 + 32] == ((0x80C040u << 8) | rg::kFieldKindAlpha));

    CHECK(board->clear() == 2);
    auto c2 = grid_chunk(kChunkE, kChunkN);
    with(c2);
    CHECK(c2.rgba == plain.rgba);
}

TEST_CASE("field colours: may_change is false only for a chunk with no painted vertex and no field near", "[fields][field_colours]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    const auto a = field(40, 10'000, 10'000, 20'000, 10'000);
    idx->put_tile(tile_of(kX, kY, {a}));
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    snap.rgb = {{a.id, 0x80C040u}};
    const rg::FieldColourSnapshot empty;

    auto near = grid_chunk(kChunkE, kChunkN);
    CHECK(rg::field_colours_may_change(near, snap));   // a field to paint
    CHECK_FALSE(rg::field_colours_may_change(near, empty));
    rg::apply_field_colours(near, snap);
    CHECK(rg::field_colours_may_change(near, empty));  // painted vertices to take back

    auto far = grid_chunk(kChunkE + 512.0, kChunkN + 512.0); // 512..576 m: no field box touches it
    CHECK_FALSE(rg::field_colours_may_change(far, snap));
    // A box that touches the chunk is enough, whether or not a vertex lies inside the polygon.
    auto edge = grid_chunk(kChunkE + 29.0, kChunkN + 19.0);
    CHECK(rg::field_colours_may_change(edge, snap));
}

namespace {

struct FakeFetch {
    std::map<g2m::TileKey, std::shared_ptr<const g2m::FieldTile>> tiles;
    std::vector<g2m::TileKey> order;
    std::map<g2m::TileKey, int> fail_left;
    rg::FieldTileFetch fn() {
        return [this](const g2m::TileKey& k) -> std::shared_ptr<const g2m::FieldTile> {
            order.push_back(k);
            if (auto f = fail_left.find(k); f != fail_left.end() && f->second > 0) {
                --f->second;
                return nullptr;
            }
            const auto it = tiles.find(k);
            return it != tiles.end() ? it->second : std::make_shared<const g2m::FieldTile>(); // absent: empty
        };
    }
};

std::uint32_t row_rgb(const g2m::FieldRecord& r, const rg::CivilDate& day) {
    rg::FieldAppearance a;
    REQUIRE(default_source()->appearance(rg::field_info(r), day, a));
    const auto row = rg::pack_field_row(a, *looks());
    return (static_cast<std::uint32_t>(row[0]) << 16) | (static_cast<std::uint32_t>(row[1]) << 8) | row[2];
}

constexpr double kCentreE = (kX + 0.5) * 1024.0, kCentreN = (kY + 0.5) * 1024.0;

} // namespace

TEST_CASE("field streamer: nearest tile first, publishes the day's colours, a new day recolours", "[fields][field_streamer]") {
    FakeFetch fetch;
    const auto a = field(40, 100'000, 100'000, 200'000, 150'000);
    fetch.tiles[key(kX, kY)] = tile_of(kX, kY, {a});
    auto board = std::make_shared<rg::FieldColourBoard>();
    rg::FieldStreamerConfig cfg;
    cfg.reach_m = 100.0; // the centre tile plus its ring: 9 tiles
    cfg.fetches_per_step = 1;
    rg::FieldStreamer s(cfg, g2m::geo::UtmZone{32}, fetch.fn(), default_chain(), looks(), board);

    CHECK_FALSE(s.step()); // no focus, no day: nothing
    const rg::CivilDate may{2027, 5, 20}, sep{2027, 9, 10};
    s.set_focus(kCentreE, kCentreN);
    s.set_day(may);
    CHECK(s.step()); // the centre tile first, published at once
    REQUIRE(fetch.order.size() == 1);
    CHECK(fetch.order[0] == key(kX, kY));
    auto snap = board->current();
    REQUIRE(snap->index != nullptr);
    REQUIRE(snap->colour_of(a.id));
    CHECK(*snap->colour_of(a.id) == row_rgb(a, may));
    const auto v1 = board->version();

    for (int i = 0; i < 8; ++i) s.step(); // the ring
    CHECK(fetch.order.size() == 9);
    CHECK(s.stats().tiles_resident == 9);
    CHECK(s.stats().tiles_wanted == 9);
    CHECK_FALSE(s.pending());
    const auto vr = board->version();
    CHECK(vr > v1);
    CHECK_FALSE(s.step()); // nothing changed: no publish
    CHECK(board->version() == vr);

    s.set_day(sep);
    CHECK(s.step());
    CHECK(*board->current()->colour_of(a.id) == row_rgb(a, sep));
    CHECK(row_rgb(a, sep) != row_rgb(a, may)); // the test's premise: the field changes between May and September
    CHECK(fetch.order.size() == 9);            // no refetch for a day
}

TEST_CASE("field streamer: a far move drops the old tiles, a failed tile is retried, off clears the board", "[fields][field_streamer]") {
    FakeFetch fetch;
    const auto a = field(50, 100'000, 100'000, 200'000, 150'000);
    fetch.tiles[key(kX, kY)] = tile_of(kX, kY, {a});
    fetch.fail_left[key(kX + 1, kY)] = 1;
    auto board = std::make_shared<rg::FieldColourBoard>();
    rg::FieldStreamerConfig cfg;
    cfg.reach_m = 100.0;
    cfg.fetches_per_step = 16;
    cfg.retry_s = 0.0;
    rg::FieldStreamer s(cfg, g2m::geo::UtmZone{32}, fetch.fn(), default_chain(), looks(), board);
    s.set_focus(kCentreE, kCentreN);
    s.set_day({2027, 6, 1});
    s.step();
    CHECK(s.stats().tiles_resident == 8);
    CHECK(s.stats().tiles_failed == 1);
    s.step(); // retry_s 0: retried at once
    CHECK(s.stats().tiles_resident == 9);
    CHECK(s.stats().tiles_failed == 0);
    REQUIRE(board->current()->colour_of(a.id));

    s.set_focus(kCentreE + 10 * 1024.0, kCentreN); // 10 tiles east
    s.step();
    CHECK(s.stats().tiles_resident == 9);
    CHECK(s.stats().fields == 0);
    CHECK_FALSE(board->current()->colour_of(a.id));

    s.set_enabled(false);
    CHECK(s.step());
    CHECK(board->current()->index == nullptr);
    CHECK(s.stats().tiles_resident == 0);
    CHECK_FALSE(s.step());
    s.set_enabled(true);
    s.set_focus(kCentreE, kCentreN);
    s.step();
    CHECK(board->current()->colour_of(a.id));
}

TEST_CASE("field streamer: the worker thread publishes and stops", "[fields][field_streamer]") {
    FakeFetch fetch;
    const auto a = field(60, 100'000, 100'000, 200'000, 150'000);
    fetch.tiles[key(kX, kY)] = tile_of(kX, kY, {a});
    auto board = std::make_shared<rg::FieldColourBoard>();
    rg::FieldStreamerConfig cfg;
    cfg.reach_m = 100.0;
    rg::FieldStreamer s(cfg, g2m::geo::UtmZone{32}, fetch.fn(), default_chain(), looks(), board);
    s.start();
    s.set_day({2027, 7, 1});
    s.set_focus(kCentreE, kCentreN);
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!board->current()->colour_of(a.id) && std::chrono::steady_clock::now() < until)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK(board->current()->colour_of(a.id));
    s.stop();
    CHECK(s.stats().tiles_resident == 9);
}

namespace {

// A far chunk: 65 x 65 vertices at 64 m (4096 m, four tiles a side) under 1,600 overlapping fields of 20-260 m, every
// seventh vertex road, every ninth field uncoloured. Records go into the tile of their south-west corner.
struct FarScene {
    std::shared_ptr<rg::FieldIndex> index = std::make_shared<rg::FieldIndex>();
    rg::FieldColourSnapshot snap;
    rg::RenderChunk chunk;
};

FarScene far_scene() {
    FarScene s;
    std::map<std::pair<int, int>, std::vector<g2m::FieldRecord>> by_tile;
    std::uint64_t state = 0x9E3779B97F4A7C15ull;
    const auto next = [&](std::int64_t lo, std::int64_t hi) {
        state = state * 6364136223846793005ull + 1442695040888963407ull;
        return lo + static_cast<std::int64_t>((state >> 33) % static_cast<std::uint64_t>(hi - lo));
    };
    for (int i = 0; i < 1600; ++i) {
        const std::int64_t w = next(0, 4 * kT - 300'000), so = next(0, 4 * kT - 300'000);
        const std::int64_t dx = next(20'000, 260'000), dy = next(20'000, 260'000);
        auto r = i % 3 == 0 ? star_field(5000 + i, w + dx / 2, so + dy / 2, std::min(dx, dy) / 2, 40 + i % 81, i % 5 == 0)
                            : field(5000 + i, w, so, dx, dy);
        if (i % 9 != 0) s.snap.rgb[r.id] = 0x404000u + static_cast<std::uint32_t>(i);
        by_tile[{static_cast<int>(w / kT), static_cast<int>(so / kT)}].push_back(std::move(r));
    }
    for (int ty = 0; ty < 4; ++ty)
        for (int tx = 0; tx < 4; ++tx) s.index->put_tile(tile_of(kX + tx, kY + ty, by_tile[{tx, ty}]));
    s.snap.index = s.index;
    s.chunk.mesh.origin[0] = kX * 1024.0 + 0.25;
    s.chunk.mesh.origin[1] = kY * 1024.0 + 0.25;
    for (int y = 0; y < 65; ++y)
        for (int x = 0; x < 65; ++x) {
            s.chunk.mesh.positions.insert(s.chunk.mesh.positions.end(),
                                          {static_cast<float>(x * 63.99), static_cast<float>(y * 63.99), 120.0f});
            s.chunk.mesh.normals.insert(s.chunk.mesh.normals.end(), {0.0f, 0.0f, 1.0f});
            s.chunk.mesh.land_class.push_back(0);
        }
    s.chunk.rgba.assign(65 * 65, 0x336633FFu);
    for (std::size_t i = 0; i < s.chunk.rgba.size(); i += 7) s.chunk.rgba[i] = 0x77777700u;
    return s;
}

} // namespace

TEST_CASE("field colours: the cell grid paints as field_at on a far chunk under many fields", "[fields][field_colours]") {
    FarScene s = far_scene();
    const rg::RenderChunk base = s.chunk;
    const auto count = rg::apply_field_colours(s.chunk, s.snap);
    CHECK(count.candidates > 1000);
    std::size_t coloured = 0, mismatched = 0;
    for (std::size_t i = 0; i < base.rgba.size(); ++i) {
        const std::uint32_t want = expected_px(s.snap, base, i);
        if (s.chunk.rgba[i] != want) ++mismatched;
        if ((want & 0xFFu) == rg::kFieldKindAlpha) ++coloured;
    }
    INFO("coloured " << coloured << " of " << base.rgba.size());
    CHECK(coloured > 1000);
    CHECK(count.coloured == coloured);
    CHECK(mismatched == 0);
}

TEST_CASE("field colours: cost of painting a chunk under many fields", "[.][fields][field_colours][diag]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    std::vector<g2m::FieldRecord> recs;
    rg::FieldColourSnapshot snap;
    for (int i = 0; i < 16; ++i) {
        recs.push_back(field(100 + i, (i % 4) * 16'000, (i / 4) * 16'000, 15'000, 15'000));
        snap.rgb[recs.back().id] = 0x808080u;
    }
    idx->put_tile(tile_of(kX, kY, recs));
    snap.index = idx;
    const auto t0 = std::chrono::steady_clock::now();
    std::size_t coloured = 0;
    for (int r = 0; r < 200; ++r) {
        auto c = grid_chunk(kChunkE, kChunkN);
        coloured += rg::apply_field_colours(c, snap).coloured;
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 200.0;
    std::printf("RG_FIELDS paint 65x65 chunk under 16 fields: %.3f ms (incl. building the chunk), %zu vertices\n", ms, coloured / 200);
    FarScene far = far_scene();
    const auto t1 = std::chrono::steady_clock::now();
    for (int r = 0; r < 50; ++r) {
        rg::RenderChunk c = far.chunk;
        (void)rg::apply_field_colours(c, far.snap);
    }
    const double far_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count() / 50.0;
    std::printf("RG_FIELDS paint 65x65 far chunk (64 m) under 1600 fields: %.3f ms (incl. copying the chunk)\n", far_ms);
}
