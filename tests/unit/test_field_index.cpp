// rg::FieldIndex (fields plan F1, docs/fields_plan.md): resident g2m.fields.geom tiles, one entry per field, point and
// box queries, and the whole-tile gap G-4. Synthetic tiles built with geo2map's own record helpers; the real-store
// check is the hidden [realdata] case at the end.
//
// Recorded sabotages (each made the named case fail, then reverted):
//   S1 rebuild() keeps the first copy instead of preferring the Owned one -> "one entry per field".
//   S2 field_at() looks only at the point's own tile's records -> "whole-tile field".
//   S3 neighbour_radius() = floor(extent / (2 * tile)) (misses the strict inequality) -> "neighbour radius".
//   S4 fields_in() without the final touch test (bounding boxes only) -> "fields_in".
//   S5 field_at() returns the last match instead of the first (ascending id) -> "overlap and holes".
#include "rg/field_index.h"
#include "rg/world_config.h"
#include "rg/world_terrain.h"

#include "g2m/layer/field_rules.h"
#include "g2m/layer/release.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace {

using g2m::geom::BoxMm;
using g2m::geom::PointMm;
using g2m::geom::Ring;

constexpr std::int64_t kT = 1024 * 1000; // tile, mm
constexpr std::int32_t kX = 453, kY = 5428; // the tile under the session origin (464000, 5559000)

g2m::geo::UtmZone zone32() { return g2m::geo::UtmZone{32}; }

g2m::TileKey key(std::int32_t x, std::int32_t y) {
    g2m::TileKey k;
    k.zone = zone32();
    k.level = 2;
    k.x = x;
    k.y = y;
    return k;
}

BoxMm tile_box(std::int32_t x, std::int32_t y) { return BoxMm{x * kT, y * kT, (x + 1) * kT, (y + 1) * kT}; }

g2m::FieldRecord field(std::int64_t osm, std::uint16_t piece, Ring outer, std::vector<Ring> holes = {}) {
    g2m::FieldRecord r;
    r.source = g2m::FieldSource::OsmWay;
    r.osm_id = osm;
    r.piece = piece;
    r.id = *g2m::pack_field_id(r.source, osm, piece);
    r.polygon.outer = std::move(outer);
    g2m::normalise_field_ring(r.polygon.outer, true);
    for (auto& h : holes) {
        g2m::normalise_field_ring(h, false);
        r.polygon.holes.push_back(std::move(h));
    }
    std::sort(r.polygon.holes.begin(), r.polygon.holes.end(),
              [](const Ring& a, const Ring& b) { return a[0].x != b[0].x ? a[0].x < b[0].x : a[0].y < b[0].y; });
    g2m::finalize_field_record(r, g2m::builtin_field_rules_de());
    return r;
}

Ring rect(std::int64_t w, std::int64_t s, std::int64_t e, std::int64_t n) { return Ring{{w, s}, {e, s}, {e, n}, {w, n}}; }

// A tile as the deriver writes it: the given records that touch the tile, Owned where the anchor lies in it, by id.
std::shared_ptr<const g2m::FieldTile> tile(std::int32_t x, std::int32_t y, const std::vector<g2m::FieldRecord>& recs) {
    auto t = std::make_shared<g2m::FieldTile>();
    t->key = key(x, y);
    const BoxMm b = tile_box(x, y);
    for (auto r : recs) {
        if (!g2m::field_polygon_touches_box(r.polygon, b)) continue;
        r.flags &= ~g2m::field_flag::Owned;
        if (r.anchor.x >= b.w && r.anchor.x < b.e && r.anchor.y >= b.s && r.anchor.y < b.n) r.flags |= g2m::field_flag::Owned;
        t->fields.push_back(std::move(r));
    }
    std::sort(t->fields.begin(), t->fields.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    return t;
}

// geo2map's listing rule for a field that is its block's own outline: a tile lists it when the outline touches the
// tile (touching the box, and not holding the whole box inside). Convex test shapes only.
bool listed(const g2m::FieldPolygon& p, std::int32_t x, std::int32_t y) {
    const BoxMm b = tile_box(x, y);
    if (!g2m::field_polygon_touches_box(p, b)) return false;
    const PointMm c[4] = {{b.w, b.s}, {b.e, b.s}, {b.e, b.n}, {b.w, b.n}};
    for (const auto& q : c)
        if (!g2m::field_polygon_contains(p, q)) return true;
    return false; // the whole tile lies inside the field: the G-4 tile
}

std::int32_t tile_of(std::int64_t v) { return static_cast<std::int32_t>(v >= 0 ? v / kT : (v - kT + 1) / kT); }

bool found_within(const g2m::FieldPolygon& p, PointMm q, int radius) {
    const auto x = tile_of(q.x), y = tile_of(q.y);
    for (int dy = -radius; dy <= radius; ++dy)
        for (int dx = -radius; dx <= radius; ++dx)
            if (listed(p, x + dx, y + dy)) return true;
    return false;
}

} // namespace

TEST_CASE("field index: neighbour radius and the keys around a box", "[fields][field_index]") {
    // (2R + 1) tiles must be wider than the widest delivered block: 3000 m -> 1 (3 tiles = 3072 m).
    CHECK(rg::FieldIndex::neighbour_radius() == 1);
    CHECK(rg::FieldIndex::neighbour_radius(1000.0) == 0);   // narrower than one tile: always in its own tile
    CHECK(rg::FieldIndex::neighbour_radius(1024.0) == 1);   // exactly a tile wide: may hold the whole tile
    CHECK(rg::FieldIndex::neighbour_radius(3071.9) == 1);
    CHECK(rg::FieldIndex::neighbour_radius(3072.0) == 2);   // three tiles exactly: the strict inequality (S3)
    CHECK(rg::FieldIndex::neighbour_radius(5119.0) == 2);

    const PointMm p{kX * kT + 5, kY * kT + 5};
    const auto keys = rg::FieldIndex::keys_for(zone32(), BoxMm{p.x, p.y, p.x, p.y}, 1);
    REQUIRE(keys.size() == 9);
    CHECK(keys.front() == key(kX - 1, kY - 1));
    CHECK(keys.back() == key(kX + 1, kY + 1));
    // A box over two tiles, radius 2: (2 + 4) x (1 + 4).
    CHECK(rg::FieldIndex::keys_for(zone32(), BoxMm{kX * kT, kY * kT, (kX + 1) * kT + 1, kY * kT + 1}, 2).size() == 30);
}

TEST_CASE("field index: the ring radius is enough for every block-outline field and no smaller one is", "[fields][field_index]") {
    // Deterministic shapes up to 3000 m wide (rectangles and diamonds), random interior points: a tile within radius
    // 1 always lists the field. Radius 0 misses some (the G-4 tile), and a 3100 m block can hide from radius 1.
    std::uint64_t s = 0x9e3779b97f4a7c15ull;
    auto next = [&](std::int64_t lo, std::int64_t hi) {
        s ^= s << 13; s ^= s >> 7; s ^= s << 17;
        return lo + static_cast<std::int64_t>(s % static_cast<std::uint64_t>(hi - lo + 1));
    };
    int samples = 0, missed_r0 = 0;
    for (int i = 0; i < 400; ++i) {
        const std::int64_t cx = kX * kT + next(0, kT - 1), cy = kY * kT + next(0, kT - 1);
        const std::int64_t a = next(100'000, 1'500'000), b = next(100'000, 1'500'000); // half sizes, <= 1500 m
        const bool diamond = (i % 2) == 1;
        const auto f = diamond ? field(1000 + i, 0, Ring{{cx - a, cy}, {cx, cy - b}, {cx + a, cy}, {cx, cy + b}})
                               : field(1000 + i, 0, rect(cx - a, cy - b, cx + a, cy + b));
        for (int j = 0; j < 8; ++j) {
            PointMm q{cx + next(-a + 1, a - 1), cy + next(-b + 1, b - 1)};
            if (!g2m::field_polygon_contains(f.polygon, q)) continue;
            ++samples;
            INFO("shape " << i << " point " << q.x << "," << q.y);
            CHECK(found_within(f.polygon, q, rg::FieldIndex::neighbour_radius()));
            if (!found_within(f.polygon, q, 0)) ++missed_r0;
        }
    }
    CHECK(samples > 1500);
    CHECK(missed_r0 > 0);
    // Wider than the budget: a 3100 m square centred on a tile holds the whole 3 x 3 ring.
    const std::int64_t c0 = kX * kT + kT / 2, c1 = kY * kT + kT / 2;
    const auto wide = field(77, 0, rect(c0 - 1'550'000, c1 - 1'550'000, c0 + 1'550'000, c1 + 1'550'000));
    CHECK_FALSE(found_within(wide.polygon, PointMm{c0, c1}, 1));
    CHECK(found_within(wide.polygon, PointMm{c0, c1}, 2));
}

TEST_CASE("field index: one entry per field, the owned copy, whatever the arrival order", "[fields][field_index]") {
    // A field across the seam of tiles A (kX) and B (kX + 1); its anchor lies in B.
    const auto f = field(4242, 0, rect(kX * kT + 900'000, kY * kT + 100'000, (kX + 1) * kT + 800'000, kY * kT + 300'000));
    REQUIRE(f.anchor.x >= (kX + 1) * kT);
    const auto a = tile(kX, kY, {f}), b = tile(kX + 1, kY, {f});
    REQUIRE(a->fields.size() == 1);
    REQUIRE(b->fields.size() == 1);
    REQUIRE((b->fields[0].flags & g2m::field_flag::Owned) != 0);
    for (const bool b_first : {false, true}) {
        INFO("b first " << b_first);
        rg::FieldIndex idx;
        if (b_first) { idx.put_tile(b); idx.put_tile(a); } else { idx.put_tile(a); idx.put_tile(b); }
        CHECK(idx.tile_count() == 2);
        CHECK(idx.field_count() == 1);
        CHECK(idx.find(f.id) == &b->fields[0]); // S1: the first copy (tile A's) would be kept
        CHECK(idx.inconsistent_count() == 0);
        std::vector<const g2m::FieldRecord*> got;
        idx.fields_in(BoxMm{kX * kT, kY * kT, (kX + 2) * kT, (kY + 1) * kT}, got);
        CHECK(got.size() == 1);
        // Dropping the owner falls back to the other copy; dropping both empties the index.
        idx.drop_tile(key(kX + 1, kY));
        CHECK(idx.find(f.id) == &a->fields[0]);
        idx.drop_tile(key(kX, kY));
        CHECK(idx.field_count() == 0);
        CHECK(idx.find(f.id) == nullptr);
    }
}

TEST_CASE("field index: a whole-tile field is found from the neighbouring tiles", "[fields][field_index]") {
    // A 2900 m square centred on tile C covers C completely; geo2map lists it in the 8 neighbours, not in C (G-4).
    const std::int64_t c0 = kX * kT + kT / 2, c1 = kY * kT + kT / 2;
    const auto f = field(5150, 0, rect(c0 - 1'450'000, c1 - 1'450'000, c0 + 1'450'000, c1 + 1'450'000));
    rg::FieldIndex idx;
    std::map<g2m::TileKey, std::shared_ptr<const g2m::FieldTile>> tiles;
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            const bool c = dx == 0 && dy == 0;
            auto t = tile(kX + dx, kY + dy, c ? std::vector<g2m::FieldRecord>{} : std::vector<g2m::FieldRecord>{f});
            REQUIRE(t->fields.size() == (c ? 0u : 1u));
            tiles[t->key] = t;
        }
    }
    const PointMm centre{c0, c1};
    idx.put_tile(tiles.at(key(kX, kY)));
    CHECK(idx.field_at(centre) == nullptr);
    CHECK_FALSE(idx.complete_at(centre));
    for (const auto& [k, t] : tiles) idx.put_tile(t);
    CHECK(idx.complete_at(centre));
    const auto* hit = idx.field_at(centre); // S2: C's own list is empty
    REQUIRE(hit != nullptr);
    CHECK(hit->id == f.id);
    CHECK(idx.field_at_grid(c0 / 1000.0, c1 / 1000.0) == hit);
    std::vector<const g2m::FieldRecord*> got;
    idx.fields_in(tile_box(kX, kY), got); // the box lies inside the field: it touches
    REQUIRE(got.size() == 1);
    CHECK(got[0]->id == f.id);
    idx.drop_tile(key(kX + 1, kY + 1));
    CHECK_FALSE(idx.complete_at(centre));
    CHECK(idx.field_at(centre) == hit); // still listed by the other neighbours
}

TEST_CASE("field index: overlap gives the lowest id, holes are outside, boundaries inside", "[fields][field_index]") {
    const std::int64_t x0 = kX * kT, y0 = kY * kT;
    const auto low = field(10, 0, rect(x0 + 100'000, y0 + 100'000, x0 + 300'000, y0 + 300'000),
                           {rect(x0 + 150'000, y0 + 150'000, x0 + 200'000, y0 + 200'000)});
    const auto high = field(20, 0, rect(x0 + 250'000, y0 + 250'000, x0 + 400'000, y0 + 400'000));
    rg::FieldIndex idx;
    idx.put_tile(tile(kX, kY, {high, low}));
    REQUIRE(idx.field_count() == 2);
    CHECK(idx.field_at(PointMm{x0 + 120'000, y0 + 120'000})->id == low.id);
    CHECK(idx.field_at(PointMm{x0 + 275'000, y0 + 275'000})->id == low.id); // both: lowest id (S5)
    CHECK(idx.field_at(PointMm{x0 + 350'000, y0 + 350'000})->id == high.id);
    CHECK(idx.field_at(PointMm{x0 + 175'000, y0 + 175'000}) == nullptr);   // in the hole
    CHECK(idx.field_at(PointMm{x0 + 150'000, y0 + 175'000})->id == low.id); // on the hole's edge
    CHECK(idx.field_at(PointMm{x0 + 100'000, y0 + 200'000})->id == low.id); // on the outer edge
    CHECK(idx.field_at(PointMm{x0 + 500'000, y0 + 500'000}) == nullptr);
}

TEST_CASE("field index: fields_in lists touching fields once, ascending id", "[fields][field_index]") {
    const std::int64_t x0 = kX * kT, y0 = kY * kT;
    // An L-shaped field whose bounding box covers the query box while the field does not touch it.
    const auto ell = field(30, 0, Ring{{x0, y0}, {x0 + 600'000, y0}, {x0 + 600'000, y0 + 100'000}, {x0 + 100'000, y0 + 100'000},
                                       {x0 + 100'000, y0 + 600'000}, {x0, y0 + 600'000}});
    const auto in = field(5, 0, rect(x0 + 300'000, y0 + 300'000, x0 + 350'000, y0 + 350'000));
    const auto across = field(40, 1, rect(x0 + 900'000, y0 + 300'000, x0 + 1'100'000, y0 + 400'000));
    rg::FieldIndex idx;
    idx.put_tile(tile(kX, kY, {ell, in, across}));
    idx.put_tile(tile(kX + 1, kY, {across}));
    std::vector<const g2m::FieldRecord*> got;
    idx.fields_in(BoxMm{x0 + 250'000, y0 + 250'000, x0 + 1'000'000, y0 + 500'000}, got);
    REQUIRE(got.size() == 2); // S4: the L's bounding box overlaps, the L does not
    CHECK(got[0]->id == in.id);
    CHECK(got[1]->id == across.id);
    got.push_back(nullptr);
    idx.fields_in(BoxMm{x0 + 10, y0 + 10, x0 + 20, y0 + 20}, got); // cleared, then the L alone
    REQUIRE(got.size() == 1);
    CHECK(got[0]->id == ell.id);
}

TEST_CASE("field index: tile bookkeeping, mixed releases and refusals", "[fields][field_index]") {
    const std::int64_t x0 = kX * kT, y0 = kY * kT;
    const auto f = field(60, 0, rect(x0 + 900'000, y0 + 100'000, x0 + 1'100'000, y0 + 200'000));
    auto other = f;
    other.crop = "wheat"; // another bake of the same id
    rg::FieldIndex idx;
    const auto r0 = idx.revision();
    idx.put_tile(tile(kX, kY, {f}));
    idx.put_tile(tile(kX + 1, kY, {other}));
    CHECK(idx.revision() == r0 + 2);
    CHECK(idx.field_count() == 1);
    CHECK(idx.inconsistent_count() == 1);
    idx.put_empty(key(kX, kY + 1));
    CHECK(idx.resident(key(kX, kY + 1)));
    CHECK(idx.tile_count() == 3);
    CHECK_THROWS_AS(idx.put_tile(nullptr), std::invalid_argument);
    auto l1 = std::make_shared<g2m::FieldTile>();
    l1->key = key(kX, kY);
    l1->key.level = 1;
    CHECK_THROWS_AS(idx.put_tile(l1), std::invalid_argument);
    auto z33 = std::make_shared<g2m::FieldTile>();
    z33->key = key(kX, kY);
    z33->key.zone = g2m::geo::UtmZone{33};
    CHECK_THROWS_AS(idx.put_tile(z33), std::invalid_argument);
    CHECK(idx.tile_count() == 3); // a refused tile changes nothing
    idx.clear();
    CHECK(idx.tile_count() == 0);
    CHECK(idx.field_count() == 0);
    CHECK_FALSE(idx.complete_at(PointMm{x0, y0}));
    idx.put_tile(z33); // after clear() another zone is fine
    CHECK(idx.tile_count() == 1);
}

TEST_CASE("field index: only the _fields world config opts in, in its own derived folder", "[fields][world_config]") {
    const std::string dir = std::string(RG_SOURCE_DIR) + "/data/world/";
    std::string err;
    for (const char* name : {"world_config.json", "world_config_rhein_main_corridor.json", "world_config_rhein_main_hessen.json",
                             "world_config_rhein_main_hessen_rail.json"}) {
        INFO(name);
        const auto cfg = rg::load_world_config(dir + name, &err);
        REQUIRE(cfg.has_value());
        CHECK_FALSE(cfg->fields_served); // shipped configs keep their release id
    }
    const auto plain = rg::load_world_config(dir + "world_config_rhein_main_hessen.json", &err);
    const auto fields = rg::load_world_config(dir + "world_config_rhein_main_hessen_fields.json", &err);
    INFO(err);
    REQUIRE(fields.has_value());
    CHECK(fields->fields_served);
    CHECK_FALSE(fields->rail_served);
    CHECK(fields->derived_store.dir != plain->derived_store.dir); // never shares tiles.sqlite3 with the plain release
}

// ---- real store (hidden): RG_G2M_CACHE's rhein-main-hessen-r1 source store, a fresh derived folder under out/ ----
//
// Known fields: ids and anchors from the farm bake of the same layer (geo2map_fields out/fields_real/fields.csv,
// FARM-005), anchors rounded to whole metres in easting and 10 m in northing there. Prints the release ids with and
// without the layer and the derive time of each fields tile.
TEST_CASE("field index: the real store answers field_at on known Hessen fields", "[.][realdata][fields]") {
    namespace fs = std::filesystem;
    const std::string dir = std::string(RG_SOURCE_DIR) + "/data/world/";
    const fs::path out = fs::path(RG_SOURCE_DIR) / "out" / "fields_realdata";
    std::error_code ec;
    fs::remove_all(out, ec);
    std::string err;
    auto plain_cfg = rg::load_world_config(dir + "world_config_rhein_main_hessen.json", &err);
    auto fields_cfg = rg::load_world_config(dir + "world_config_rhein_main_hessen_fields.json", &err);
    INFO(err);
    REQUIRE(plain_cfg);
    REQUIRE(fields_cfg);
    plain_cfg->derived_store.dir = (out / "plain").string();
    fields_cfg->derived_store.dir = (out / "fields").string();
    std::string plain_rid;
    {
        auto plain = rg::WorldTerrain::open(*plain_cfg, &err);
        INFO(err);
        REQUIRE(plain);
        CHECK_FALSE(plain->has_fields_layer());
        CHECK(plain->field_tile(key(kX, kY)) == nullptr);
        plain_rid = g2m::to_hex(plain->release_id());
    }
    auto terrain = rg::WorldTerrain::open(*fields_cfg, &err);
    INFO(err);
    REQUIRE(terrain);
    REQUIRE(terrain->has_fields_layer());
    const std::string fields_rid = g2m::to_hex(terrain->release_id());
    std::printf("RG_FIELDS release plain=%s fields=%s\n", plain_rid.c_str(), fields_rid.c_str());
    CHECK(plain_rid != fields_rid);

    struct Known { std::uint64_t id; double e, n, area_m2; const char* what; };
    const Known known[] = {
        {1932531204096ull, 465402, 5557480, 22139.5, "osm 29488086/0 farmland, 3 holes"},
        {1932531204097ull, 465524, 5557670, 44102.0, "osm 29488086/1 farmland, 2 holes"},
        {20947688357888ull, 462832, 5554280, 198752.0, "osm 319636358/0 farmland"},
        {4611686498330411008ull, 461588, 5554560, 161764.0, "relation 7322739/0 farmland"},
        {11310226014208ull, 472535, 5493150, 2134330.0, "osm 172580353/0 farmland, LargeArea"},
        {11310337490944ull, 472289, 5494970, 1775070.0, "osm 172582054/0 farmland, LargeArea"},
        {4611686025612296192ull, 471274, 5485220, 1099160.0, "relation 109633/0 farmland, LargeArea"},
    };
    rg::FieldIndex idx;
    std::set<g2m::TileKey> wanted;
    for (const auto& k : known) {
        const PointMm p{static_cast<std::int64_t>(k.e * 1000), static_cast<std::int64_t>(k.n * 1000)};
        for (const auto& t : rg::FieldIndex::keys_for(zone32(), BoxMm{p.x, p.y, p.x, p.y}, rg::FieldIndex::neighbour_radius()))
            wanted.insert(t);
    }
    std::vector<double> ms;
    for (const auto& k : wanted) {
        const auto t0 = std::chrono::steady_clock::now();
        auto t = terrain->field_tile(k, g2m::world::Priority::Render);
        ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        INFO(g2m::to_string(k));
        REQUIRE(t);
        std::printf("RG_FIELDS tile %s fields=%zu declines=%zu derive_ms=%.1f\n", g2m::to_string(k).c_str(), t->fields.size(),
                    t->declines.size(), ms.back());
        idx.put_tile(t);
    }
    auto sorted = ms;
    std::sort(sorted.begin(), sorted.end());
    double sum = 0;
    for (double v : ms) sum += v;
    std::printf("RG_FIELDS derive tiles=%zu mean_ms=%.1f median_ms=%.1f max_ms=%.1f (cold store, one at a time)\n", ms.size(),
                sum / ms.size(), sorted[sorted.size() / 2], sorted.back());
    CHECK(idx.inconsistent_count() == 0);
    for (const auto& k : known) {
        INFO(k.what);
        const auto* rec = idx.find(k.id);
        REQUIRE(rec != nullptr);
        CHECK(std::abs(rec->anchor.x / 1000.0 - k.e) <= 1.0);
        CHECK(std::abs(rec->anchor.y / 1000.0 - k.n) <= 10.0);
        CHECK(std::abs(rec->area_m2() - k.area_m2) <= k.area_m2 * 1e-5 + 0.1);
        CHECK(idx.complete_at(rec->anchor));
        const auto* hit = idx.field_at(rec->anchor);
        REQUIRE(hit != nullptr);
        CHECK(hit->id == k.id);
        std::printf("RG_FIELDS known %s id=%llu field_at=%llu area_m2=%.1f flags=%u\n", k.what, static_cast<unsigned long long>(k.id),
                    static_cast<unsigned long long>(hit->id), hit->area_m2(), hit->flags);
    }
    // G-4 on real data: tiles a LargeArea field covers completely do not list it, yet field_at finds it there. In this
    // store there are none (the largest field is 2.13 km^2, a tile 1.05 km^2): the count is printed, not required.
    int whole_tiles = 0;
    for (const auto id : {11310226014208ull, 11310337490944ull, 4611686025612296192ull}) {
        const auto* rec = idx.find(id);
        if (!rec) continue;
        const BoxMm b = g2m::ring_bbox(rec->polygon.outer);
        for (auto y = tile_of(b.s); y <= tile_of(b.n); ++y) {
            for (auto x = tile_of(b.w); x <= tile_of(b.e); ++x) {
                const BoxMm tb = tile_box(x, y);
                bool inside = true;
                for (const PointMm q : {PointMm{tb.w, tb.s}, PointMm{tb.e, tb.s}, PointMm{tb.e, tb.n}, PointMm{tb.w, tb.n}})
                    inside = inside && g2m::field_polygon_contains(rec->polygon, q);
                if (!inside) continue;
                ++whole_tiles;
                const PointMm c{tb.w + kT / 2, tb.s + kT / 2};
                const auto* hit = idx.field_at(c);
                CHECK(hit == rec);
                std::printf("RG_FIELDS whole tile %d/%d inside field %llu found=%d\n", x, y, static_cast<unsigned long long>(id), hit == rec);
            }
        }
    }
    std::printf("RG_FIELDS whole_tiles=%d\n", whole_tiles);
}
