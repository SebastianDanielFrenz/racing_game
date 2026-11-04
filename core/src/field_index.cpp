// rg::FieldIndex (fields plan F1): see rg/field_index.h.
#include "rg/field_index.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace rg {
namespace {

constexpr std::int64_t kTileMm = static_cast<std::int64_t>(FieldIndex::kTileM) * 1000;

std::int64_t floor_div(std::int64_t a, std::int64_t b) {
    const std::int64_t q = a / b;
    return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q;
}

bool boxes_overlap(const g2m::geom::BoxMm& a, const g2m::geom::BoxMm& b) {
    return a.w <= b.e && b.w <= a.e && a.s <= b.n && b.s <= a.n;
}

bool box_contains(const g2m::geom::BoxMm& b, g2m::geom::PointMm p) {
    return p.x >= b.w && p.x <= b.e && p.y >= b.s && p.y <= b.n;
}

// The same field as far as a renderer or a save can tell; the Owned flag differs between tiles by design.
bool same_field(const g2m::FieldRecord& a, const g2m::FieldRecord& b) {
    constexpr std::uint32_t kTileFlags = g2m::field_flag::Owned;
    return a.id == b.id && a.landuse == b.landuse && a.crop == b.crop && a.area_mm2 == b.area_mm2 &&
           a.anchor == b.anchor && (a.flags & ~kTileFlags) == (b.flags & ~kTileFlags) && a.polygon == b.polygon;
}

std::int64_t pack_bucket(std::int64_t bx, std::int64_t by) {
    return (bx << 32) ^ static_cast<std::int64_t>(static_cast<std::uint32_t>(by));
}

} // namespace

int FieldIndex::neighbour_radius(double max_extent_m, double tile_m) {
    const auto extent_mm = static_cast<std::int64_t>(std::ceil(max_extent_m * 1000.0));
    const auto tile_mm = static_cast<std::int64_t>(std::llround(tile_m * 1000.0));
    if (extent_mm <= 0 || tile_mm <= 0) return 0;
    // Smallest R with (2R + 1) * tile > extent.
    return static_cast<int>(floor_div(extent_mm - tile_mm, 2 * tile_mm) + 1);
}

std::vector<g2m::TileKey> FieldIndex::keys_for(g2m::geo::UtmZone zone, const g2m::geom::BoxMm& box, int radius) {
    std::vector<g2m::TileKey> out;
    if (!box.valid()) return out;
    const std::int64_t x0 = floor_div(box.w, kTileMm) - radius, x1 = floor_div(box.e, kTileMm) + radius;
    const std::int64_t y0 = floor_div(box.s, kTileMm) - radius, y1 = floor_div(box.n, kTileMm) + radius;
    for (std::int64_t y = y0; y <= y1; ++y) {
        for (std::int64_t x = x0; x <= x1; ++x) {
            g2m::TileKey k;
            k.zone = zone;
            k.level = 2;
            k.x = static_cast<std::int32_t>(x);
            k.y = static_cast<std::int32_t>(y);
            if (k.valid()) out.push_back(k);
        }
    }
    return out;
}

void FieldIndex::check_key(const g2m::TileKey& key) {
    if (key.level != 2) throw std::invalid_argument("FieldIndex: fields tiles are level 2, got level " + std::to_string(key.level));
    if (zone_ && (zone_->zone != key.zone.zone || zone_->hemisphere != key.zone.hemisphere))
        throw std::invalid_argument("FieldIndex: a tile of another zone than the index holds");
    if (!zone_) zone_ = key.zone;
}

void FieldIndex::put_tile(std::shared_ptr<const g2m::FieldTile> tile) {
    if (!tile) throw std::invalid_argument("FieldIndex::put_tile: null tile (use put_empty)");
    check_key(tile->key);
    const g2m::TileKey key = tile->key;
    tiles_[key] = std::move(tile);
    rebuild();
}

void FieldIndex::put_empty(const g2m::TileKey& key) {
    check_key(key);
    tiles_[key] = nullptr;
    rebuild();
}

void FieldIndex::drop_tile(const g2m::TileKey& key) {
    if (tiles_.erase(key) != 0) rebuild();
}

void FieldIndex::clear() {
    tiles_.clear();
    zone_.reset();
    rebuild();
}

std::int64_t FieldIndex::bucket_of(std::int64_t x_mm, std::int64_t y_mm) const {
    return pack_bucket(floor_div(x_mm, kBucketMm), floor_div(y_mm, kBucketMm));
}

void FieldIndex::rebuild() {
    ++revision_;
    fields_.clear();
    buckets_.clear();
    inconsistent_ = 0;
    // Tiles in key order, so the copy kept for an id never depends on the order tiles arrived in.
    for (const auto& [key, tile] : tiles_) {
        if (!tile) continue;
        for (const auto& r : tile->fields) {
            const bool owned = (r.flags & g2m::field_flag::Owned) != 0;
            auto [it, inserted] = fields_.try_emplace(r.id, Entry{&r, owned});
            if (inserted) continue;
            if (!same_field(*it->second.record, r)) ++inconsistent_;
            if (owned && !it->second.owned) it->second = Entry{&r, true};
        }
    }
    // Ascending id, so every bucket lists its fields in id order.
    for (const auto& [id, e] : fields_) {
        const g2m::geom::BoxMm b = g2m::ring_bbox(e.record->polygon.outer);
        if (!b.valid()) continue;
        for (std::int64_t by = floor_div(b.s, kBucketMm); by <= floor_div(b.n, kBucketMm); ++by)
            for (std::int64_t bx = floor_div(b.w, kBucketMm); bx <= floor_div(b.e, kBucketMm); ++bx)
                buckets_[pack_bucket(bx, by)].push_back(Bucketed{b, e.record});
    }
}

const g2m::FieldRecord* FieldIndex::find(std::uint64_t id) const {
    const auto it = fields_.find(id);
    return it == fields_.end() ? nullptr : it->second.record;
}

void FieldIndex::fields_in(const g2m::geom::BoxMm& box, std::vector<const g2m::FieldRecord*>& out) const {
    out.clear();
    if (!box.valid()) return;
    for (std::int64_t by = floor_div(box.s, kBucketMm); by <= floor_div(box.n, kBucketMm); ++by) {
        for (std::int64_t bx = floor_div(box.w, kBucketMm); bx <= floor_div(box.e, kBucketMm); ++bx) {
            const auto it = buckets_.find(pack_bucket(bx, by));
            if (it == buckets_.end()) continue;
            for (const auto& f : it->second)
                if (boxes_overlap(f.bbox, box)) out.push_back(f.record);
        }
    }
    std::sort(out.begin(), out.end(), [](const g2m::FieldRecord* a, const g2m::FieldRecord* b) { return a->id < b->id; });
    out.erase(std::unique(out.begin(), out.end()), out.end());
    std::erase_if(out, [&](const g2m::FieldRecord* r) { return !g2m::field_polygon_touches_box(r->polygon, box); });
}

const g2m::FieldRecord* FieldIndex::field_at(g2m::geom::PointMm p) const {
    const auto it = buckets_.find(bucket_of(p.x, p.y));
    if (it == buckets_.end()) return nullptr;
    for (const auto& f : it->second)
        if (box_contains(f.bbox, p) && g2m::field_polygon_contains(f.record->polygon, p)) return f.record;
    return nullptr;
}

const g2m::FieldRecord* FieldIndex::field_at_grid(double easting_m, double northing_m) const {
    if (!std::isfinite(easting_m) || !std::isfinite(northing_m)) return nullptr;
    return field_at(g2m::geom::PointMm{static_cast<std::int64_t>(std::floor(easting_m * 1000.0)),
                                       static_cast<std::int64_t>(std::floor(northing_m * 1000.0))});
}

bool FieldIndex::complete_at(g2m::geom::PointMm p) const {
    if (!zone_) return false;
    for (const auto& k : keys_for(*zone_, g2m::geom::BoxMm{p.x, p.y, p.x, p.y}, neighbour_radius()))
        if (!tiles_.contains(k)) return false;
    return true;
}

} // namespace rg
