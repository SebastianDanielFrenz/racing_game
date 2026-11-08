// tests/unit/test_field_map.cpp - fields plan F6, the map's field layer: rg::build_field_map_tile (field colours as
// RGBA map tiles), the sRGB byte, the tile selection and rg::FieldMapView (the worker). Synthetic tiles built with
// geo2map's own record helpers, as test_field_colours.cpp.
//
// Recorded sabotages (2026-11-08, release; each fails the named cases, reverted):
//   M1 the candidates walked in descending id: "every texel is field_at at its centre" and "overlap".
//   M2 rows south first: "every texel is field_at at its centre".
//   M3 the texel's south-west corner instead of its centre: "every texel is field_at at its centre".
//   M4 the content key without the colours: "the view rebuilds a tile only when its fields or colours change".
//   M5 no complete_at check: "the view leaves out tiles whose field index is not complete".
#include "rg/field_colours.h"
#include "rg/field_index.h"
#include "rg/field_map.h"

#include "g2m/layer/field_rules.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace {

using g2m::geom::Ring;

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

g2m::FieldRecord finish(g2m::FieldRecord r) {
    const int code = g2m::builtin_field_rules_de().landuse_code("farmland");
    REQUIRE(code >= 0);
    r.landuse = static_cast<std::uint8_t>(code);
    g2m::finalize_field_record(r, g2m::builtin_field_rules_de());
    r.flags |= g2m::field_flag::Owned;
    return r;
}

// A rectangle of farmland, west/south corner (w, s) in mm relative to tile (kX, kY), size dx x dy mm.
g2m::FieldRecord field(std::int64_t osm, std::int64_t w, std::int64_t s, std::int64_t dx, std::int64_t dy) {
    g2m::FieldRecord r;
    r.osm_id = osm;
    r.id = *g2m::pack_field_id(r.source, osm, 0);
    w += kX * kT;
    s += kY * kT;
    r.polygon.outer = Ring{{w, s}, {w + dx, s}, {w + dx, s + dy}, {w, s + dy}};
    g2m::normalise_field_ring(r.polygon.outer, true);
    return finish(std::move(r));
}

// A concave star of m edges around (cx, cy) (tile kX/kY millimetres) with a square hole.
g2m::FieldRecord star_field(std::int64_t osm, std::int64_t cx, std::int64_t cy, std::int64_t r, int m) {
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
    const std::int64_t h = r * 15 / 100;
    Ring ring{{cx - h, cy - h}, {cx - h, cy + h}, {cx + h, cy + h}, {cx + h, cy - h}};
    g2m::normalise_field_ring(ring, false);
    rec.polygon.holes.push_back(std::move(ring));
    return finish(std::move(rec));
}

std::shared_ptr<const g2m::FieldTile> tile_of(std::int32_t x, std::int32_t y, std::vector<g2m::FieldRecord> recs) {
    auto t = std::make_shared<g2m::FieldTile>();
    t->key = key(x, y);
    t->fields = std::move(recs);
    std::sort(t->fields.begin(), t->fields.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    return t;
}

// The tile's neighbours resolved empty, so complete_at holds inside it.
void put_ring(rg::FieldIndex& idx, std::int32_t x, std::int32_t y) {
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx)
            if ((dx != 0 || dy != 0) && !idx.resident(key(x + dx, y + dy))) idx.put_empty(key(x + dx, y + dy));
}

// The sRGB byte, written out independently of field_map_srgb's table.
std::uint8_t srgb_ref(std::uint8_t b) {
    const double lin = std::pow(b / 255.0, 2.0);
    const double s = lin <= 0.0031308 ? lin * 12.92 : 1.055 * std::pow(lin, 1.0 / 2.4) - 0.055;
    return static_cast<std::uint8_t>(std::lround(s * 255.0));
}

// The independent answer for texel (col, row) of tile (kX, kY): FieldIndex::field_at_grid at its centre in metres.
std::array<std::uint8_t, 4> expected(const rg::FieldColourSnapshot& snap, int texels, int col, int row) {
    const double t = 1024.0 / texels;
    const double e = kX * 1024.0 + (col + 0.5) * t, n = kY * 1024.0 + (texels - 1 - row + 0.5) * t;
    const g2m::FieldRecord* f = snap.index->field_at_grid(e, n);
    if (f == nullptr) return {0, 0, 0, 0};
    const auto c = snap.colour_of(f->id);
    if (!c) return {0, 0, 0, 0};
    return {srgb_ref(static_cast<std::uint8_t>(*c >> 16)), srgb_ref(static_cast<std::uint8_t>(*c >> 8)),
            srgb_ref(static_cast<std::uint8_t>(*c)), 255};
}

std::array<std::uint8_t, 4> texel(const rg::FieldMapTile& tile, int col, int row) {
    const std::uint8_t* p = tile.rgba->data() + 4 * (static_cast<std::size_t>(row) * tile.texels + col);
    return {p[0], p[1], p[2], p[3]};
}

} // namespace

TEST_CASE("field map: the sRGB byte of a row byte", "[fields][field_map]") {
    CHECK(rg::field_map_srgb(0) == 0);
    CHECK(rg::field_map_srgb(255) == 255);
    CHECK(rg::field_map_srgb(128) == 137); // (128/255)^2 = 0.252 linear -> 0.539 sRGB
    CHECK(rg::field_map_srgb(10) == 5);    // the linear toe: 0.00154 x 12.92
    for (int b = 0; b < 256; ++b) {
        INFO("byte " << b);
        CHECK(rg::field_map_srgb(static_cast<std::uint8_t>(b)) == srgb_ref(static_cast<std::uint8_t>(b)));
        if (b > 0) CHECK(rg::field_map_srgb(static_cast<std::uint8_t>(b)) >= rg::field_map_srgb(static_cast<std::uint8_t>(b - 1)));
    }
}

TEST_CASE("field map: every texel is field_at at its centre", "[fields][field_map]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    std::vector<g2m::FieldRecord> recs{
        field(30, 100'000, 100'000, 300'000, 200'000),
        field(31, 250'000, 200'000, 300'000, 300'000),  // overlaps 30
        star_field(32, 700'000, 600'000, 250'000, 41),  // concave, with a hole
        field(33, 900'000, 900'000, 400'000, 300'000),  // reaches into the next tile east and north
        field(34, -200'000, 500'000, 350'000, 102'003), // starts in the tile to the west; odd size, edges off the texel grid
        field(35, 600'000, 50'000, 6'000, 300'000),     // a strip one and a half texels wide
        field(36, 400'000, 700'000, 100'000, 100'000),  // no colour
    };
    idx->put_tile(tile_of(kX, kY, recs));
    put_ring(*idx, kX, kY);
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    std::uint32_t c = 0x204060u;
    for (const auto& r : recs) {
        if (r.osm_id != 36) snap.rgb[r.id] = c;
        c += 0x1d0b07u;
    }
    for (const int texels : {256, 64}) {
        INFO("texels " << texels);
        const rg::FieldMapTile tile = rg::build_field_map_tile(key(kX, kY), snap, texels);
        REQUIRE(tile.rgba != nullptr);
        REQUIRE(tile.rgba->size() == static_cast<std::size_t>(texels) * texels * 4);
        CHECK(tile.fields == recs.size());
        int wrong = 0;
        std::size_t coloured = 0;
        for (int row = 0; row < texels; ++row)
            for (int col = 0; col < texels; ++col) {
                const auto want = expected(snap, texels, col, row);
                if (texel(tile, col, row) != want) ++wrong;
                if (want[3] == 255) ++coloured;
            }
        CHECK(wrong == 0);
        CHECK(tile.coloured_texels == coloured);
        CHECK(coloured > static_cast<std::size_t>(texels) * texels / 4); // the fields cover a good share of the tile
    }
    // Spot checks in image order: row 0 is the northern edge.
    const rg::FieldMapTile tile = rg::build_field_map_tile(key(kX, kY), snap, 256);
    const auto rgb_of = [&](std::uint64_t id) {
        const std::uint32_t v = snap.rgb.at(id);
        return std::array<std::uint8_t, 4>{rg::field_map_srgb(static_cast<std::uint8_t>(v >> 16)),
                                           rg::field_map_srgb(static_cast<std::uint8_t>(v >> 8)),
                                           rg::field_map_srgb(static_cast<std::uint8_t>(v)), 255};
    };
    CHECK(texel(tile, 255 / 4, 255 - 150 / 4) == rgb_of(recs[0].id)); // (255 m, 150 m): 30 only
    CHECK(texel(tile, 1000 / 4, 255 - 1000 / 4) == rgb_of(recs[3].id));               // (1000 m, 1000 m): 33
    CHECK(texel(tile, 450 / 4, 255 - 750 / 4) == std::array<std::uint8_t, 4>{0, 0, 0, 0}); // 36: no colour, transparent
}

TEST_CASE("field map: overlap takes the lowest id, an uncoloured lowest id stays transparent", "[fields][field_map]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    const auto low = field(20, 100'000, 100'000, 200'000, 200'000);  // 100..300 m
    const auto high = field(21, 200'000, 200'000, 200'000, 200'000); // 200..400 m, overlaps low on 200..300
    REQUIRE(low.id < high.id);
    idx->put_tile(tile_of(kX, kY, {low, high}));
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    snap.rgb = {{low.id, 0x404040u}, {high.id, 0x808080u}};
    const auto at = [&](const rg::FieldMapTile& t, double e_m, double n_m) {
        return texel(t, static_cast<int>(e_m / 4.0), 255 - static_cast<int>(n_m / 4.0));
    };
    const std::uint8_t lo = rg::field_map_srgb(0x40), hi = rg::field_map_srgb(0x80);
    auto tile = rg::build_field_map_tile(key(kX, kY), snap, 256);
    CHECK(at(tile, 250, 250) == std::array<std::uint8_t, 4>{lo, lo, lo, 255}); // both: the lower id
    CHECK(at(tile, 350, 350) == std::array<std::uint8_t, 4>{hi, hi, hi, 255}); // only high
    CHECK(at(tile, 150, 150) == std::array<std::uint8_t, 4>{lo, lo, lo, 255});
    CHECK(at(tile, 50, 50) == std::array<std::uint8_t, 4>{0, 0, 0, 0});        // no field

    snap.rgb.erase(low.id); // the colour tier keeps the terrain there, so the map shows nothing, not the higher id
    tile = rg::build_field_map_tile(key(kX, kY), snap, 256);
    CHECK(at(tile, 250, 250) == std::array<std::uint8_t, 4>{0, 0, 0, 0});
    CHECK(at(tile, 350, 350) == std::array<std::uint8_t, 4>{hi, hi, hi, 255});
}

TEST_CASE("field map: an empty snapshot gives a transparent tile, the content key tells changes apart", "[fields][field_map]") {
    const rg::FieldColourSnapshot empty;
    const auto t = rg::build_field_map_tile(key(kX, kY), empty, 64);
    REQUIRE(t.rgba != nullptr);
    CHECK(t.rgba->size() == 64u * 64u * 4u);
    CHECK(std::all_of(t.rgba->begin(), t.rgba->end(), [](std::uint8_t b) { return b == 0; }));
    CHECK(t.content_key == 0);

    auto idx = std::make_shared<rg::FieldIndex>();
    const auto a = field(40, 100'000, 100'000, 200'000, 200'000);
    const auto far = field(41, 3 * kT + 100'000, 100'000, 200'000, 200'000); // three tiles east
    idx->put_tile(tile_of(kX, kY, {a}));
    idx->put_tile(tile_of(kX + 3, kY, {far}));
    rg::FieldColourSnapshot s1;
    s1.index = idx;
    s1.rgb = {{a.id, 0x102030u}, {far.id, 0x405060u}};
    rg::FieldColourSnapshot s2 = s1;
    s2.rgb[far.id] = 0x111111u; // a field elsewhere changes colour: this tile's key stays
    rg::FieldColourSnapshot s3 = s1;
    s3.rgb[a.id] = 0x102031u;   // this tile's field changes colour
    const std::uint64_t k1 = rg::field_map_content_key(key(kX, kY), s1, 256);
    CHECK(k1 != 0);
    CHECK(rg::field_map_content_key(key(kX, kY), s2, 256) == k1);
    CHECK(rg::field_map_content_key(key(kX, kY), s3, 256) != k1);
    CHECK(rg::field_map_content_key(key(kX, kY), s1, 128) != k1);
    CHECK(rg::field_map_content_key(key(kX + 3, kY), s1, 256) != k1);
    // Same inputs, same bytes.
    CHECK(*rg::build_field_map_tile(key(kX, kY), s1, 256).rgba == *rg::build_field_map_tile(key(kX, kY), s2, 256).rgba);
}

TEST_CASE("field map: the tiles of a view, nearest first", "[fields][field_map]") {
    const g2m::geo::UtmZone zone{32};
    const double e0 = kX * 1024.0, n0 = kY * 1024.0;
    // A small view in the middle of one tile.
    auto keys = rg::field_map_tiles_for(zone, e0, n0, 512.0, 512.0, 100.0);
    REQUIRE(keys.size() == 1);
    CHECK(keys[0] == key(kX, kY));
    // A view near the tile's north-east corner reaches three neighbours; its own tile comes first.
    keys = rg::field_map_tiles_for(zone, e0, n0, 1000.0, 1000.0, 100.0);
    REQUIRE(keys.size() == 4);
    CHECK(keys[0] == key(kX, kY));
    CHECK(keys[3] == key(kX + 1, kY + 1));
    // 800 m around a tile centre: the square of 3 x 3 tiles.
    keys = rg::field_map_tiles_for(zone, e0, n0, 512.0, 512.0, 800.0);
    CHECK(keys.size() == 9);
    CHECK(keys[0] == key(kX, kY));
    CHECK(rg::field_map_tiles_for(zone, e0, n0, std::nan(""), 0.0, 100.0).empty());
}

TEST_CASE("field map: the view leaves out tiles whose field index is not complete", "[fields][field_map]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    const auto a = field(50, 100'000, 100'000, 200'000, 200'000);
    idx->put_tile(tile_of(kX, kY, {a}));
    // Only the centre tile and its ring: the centre is complete, its neighbours are not (their own rings are missing).
    put_ring(*idx, kX, kY);
    auto board = std::make_shared<rg::FieldColourBoard>();
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    snap.rgb = {{a.id, 0x305070u}};
    board->publish(std::move(snap));
    rg::FieldMapView view(board, g2m::geo::UtmZone{32}, kX * 1024.0, kY * 1024.0, rg::FieldMapConfig{64, 16});
    view.request(512.0, 512.0, 800.0);
    rg::FieldMapFrame frame;
    REQUIRE(view.wait(frame));
    REQUIRE(frame.tiles.size() == 1);
    CHECK(frame.tiles[0].key == key(kX, kY));
    CHECK(frame.incomplete_tiles == 8);
    CHECK(frame.tiles[0].coloured_texels > 0);
    CHECK(frame.board_version == board->version());
}

TEST_CASE("field map: the view rebuilds a tile only when its fields or colours change", "[fields][field_map]") {
    auto idx = std::make_shared<rg::FieldIndex>();
    const auto a = field(60, 100'000, 100'000, 200'000, 200'000);
    const auto b = field(61, 600'000, 600'000, 200'000, 200'000);
    idx->put_tile(tile_of(kX, kY, {a, b}));
    put_ring(*idx, kX, kY);
    auto board = std::make_shared<rg::FieldColourBoard>();
    rg::FieldColourSnapshot snap;
    snap.index = idx;
    snap.rgb = {{a.id, 0x305070u}, {b.id, 0x705030u}};
    board->publish(snap);
    rg::FieldMapView view(board, g2m::geo::UtmZone{32}, kX * 1024.0, kY * 1024.0, rg::FieldMapConfig{64, 16});
    view.request(512.0, 512.0, 100.0);
    rg::FieldMapFrame f1;
    REQUIRE(view.wait(f1));
    REQUIRE(f1.tiles.size() == 1);
    CHECK(view.tile_builds() == 1);

    // A new board version with the same content: a new frame, no rebuild, the same bytes.
    board->publish(snap);
    rg::FieldMapFrame f2;
    REQUIRE(view.wait(f2));
    CHECK(f2.revision > f1.revision);
    CHECK(view.tile_builds() == 1);
    REQUIRE(f2.tiles.size() == 1);
    CHECK(f2.tiles[0].rgba == f1.tiles[0].rgba);

    // The view moves within the tile: no rebuild.
    view.request(520.0, 512.0, 100.0);
    rg::FieldMapFrame f3;
    REQUIRE(view.wait(f3));
    CHECK(view.tile_builds() == 1);

    // A field's colour changes: one rebuild, new bytes.
    snap.rgb[b.id] = 0x10ff10u;
    board->publish(snap);
    rg::FieldMapFrame f4;
    REQUIRE(view.wait(f4));
    CHECK(view.tile_builds() == 2);
    REQUIRE(f4.tiles.size() == 1);
    CHECK(*f4.tiles[0].rgba != *f1.tiles[0].rgba);
    CHECK(*f4.tiles[0].rgba == *rg::build_field_map_tile(key(kX, kY), *board->current(), 64).rgba);
}
