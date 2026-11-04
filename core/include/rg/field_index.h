// rg/field_index.h - the resident g2m.fields.geom tiles around the camera, one entry per field (fields plan F1,
// docs/fields_plan.md 1.2 and 1.3 G-4). Engine-neutral: the look feed and the id raster read it; the renderer never
// decides which field covers a point.
//
// A field lists in every level-2 tile its outline touches, so several tiles hold the same record (geo2map's tile
// invariance makes them equal). The index keeps one per id, preferring the copy whose tile owns the field's anchor.
//
// The whole-tile gap (G-4): geo2map lists a field only in tiles its block's OSM outline reaches (within 128 m), so a
// field covering a whole tile is missing from that tile. field_at() therefore searches every resident field, not only
// the point's own tile. For a field whose outline is its block's (not subdivided) one tile of neighbours is enough:
// if no tile within radius R of the point's tile were touched by the outline, every tile of that (2R + 1)-tile
// square would lie inside the field, and a delivered block is at most `max_extent_m` (3000 m, geo2map's TooLarge
// decline) wide, less than 3 tiles. complete_at() says when that ring is resident. Not recoverable here: a piece of
// a subdivided block that lies only in tiles more than 128 m inside the block is in no tile at all (docs/fields_plan.md
// 1.3 G-4), and blocks geo2map declines.
//
// Coordinates are UTM grid millimetres of the tiles' zone (integer, as the layer stores them). Not thread-safe: the
// owner builds it on one thread and hands out snapshots.
#pragma once

#include "g2m/core/tile_key.h"
#include "g2m/layer/field_tile.h"

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

namespace rg {

class FieldIndex {
public:
    // geo2map's block budget (data/field_rules/de.json "max_extent_m") and the level-2 tile size.
    static constexpr double kMaxFieldExtentM = 3000.0;
    static constexpr double kTileM = 1024.0;
    // Bucket size of the point lookup (fields whose bounding box overlaps a bucket).
    static constexpr std::int64_t kBucketMm = 128 * 1000;

    // How many tiles around a queried tile must be resident so that every field covering the point is seen: the
    // smallest R with (2R + 1) tiles wider than the largest field. 1 for the shipped numbers.
    static int neighbour_radius(double max_extent_m = kMaxFieldExtentM, double tile_m = kTileM);

    // The level-2 keys whose fields field_at() needs for every point of `box`: the box's tiles grown by `radius`.
    static std::vector<g2m::TileKey> keys_for(g2m::geo::UtmZone zone, const g2m::geom::BoxMm& box, int radius);

    // ---- the resident tile set (each call rebuilds the per-field view) ----
    // Puts a decoded tile (its own key); replaces a tile of the same key. Throws std::invalid_argument for a tile of
    // another zone or level than the index holds.
    void put_tile(std::shared_ptr<const g2m::FieldTile> tile);
    // Marks a tile resolved with no fields (outside the data: the service answers Absent).
    void put_empty(const g2m::TileKey& key);
    void drop_tile(const g2m::TileKey& key);
    void clear();
    [[nodiscard]] bool resident(const g2m::TileKey& key) const { return tiles_.contains(key); }
    [[nodiscard]] std::size_t tile_count() const { return tiles_.size(); }
    [[nodiscard]] std::size_t field_count() const { return fields_.size(); }
    // Bumps on every change of the tile set, so a feed can tell whether to re-read.
    [[nodiscard]] std::uint64_t revision() const { return revision_; }
    // Ids that two resident tiles hold with different records (a mixed-release store); 0 in a sound store.
    [[nodiscard]] std::size_t inconsistent_count() const { return inconsistent_; }

    // ---- queries ----
    [[nodiscard]] const g2m::FieldRecord* find(std::uint64_t id) const;
    // Every field touching the closed box (outline crossing it, or the box inside the field), ascending id.
    void fields_in(const g2m::geom::BoxMm& box, std::vector<const g2m::FieldRecord*>& out) const;
    // The field containing `p` (its boundary counts as inside); on overlap the lowest id, as g2m::field_at.
    [[nodiscard]] const g2m::FieldRecord* field_at(g2m::geom::PointMm p) const;
    // Grid metres (easting, northing of the zone), floored to whole millimetres.
    [[nodiscard]] const g2m::FieldRecord* field_at_grid(double easting_m, double northing_m) const;
    // True when every tile within neighbour_radius() of p's tile is resident, so field_at(p) cannot change.
    [[nodiscard]] bool complete_at(g2m::geom::PointMm p) const;

    // Every distinct field, ascending id.
    template <class F> void for_each(F&& f) const {
        for (const auto& [id, e] : fields_) f(*e.record);
    }

private:
    struct Entry {
        const g2m::FieldRecord* record = nullptr; // points into a tile in tiles_
        bool owned = false;
    };
    struct Bucketed {
        g2m::geom::BoxMm bbox;                    // of the outer ring
        const g2m::FieldRecord* record = nullptr;
    };
    void check_key(const g2m::TileKey& key);
    void rebuild();
    std::int64_t bucket_of(std::int64_t x_mm, std::int64_t y_mm) const;

    std::optional<g2m::geo::UtmZone> zone_; // the zone of the first tile; every later tile must match
    std::map<g2m::TileKey, std::shared_ptr<const g2m::FieldTile>> tiles_; // null = resolved, no fields
    std::map<std::uint64_t, Entry> fields_;
    // Lookup only, never iterated: bucket key -> fields whose bounding box overlaps the bucket, ascending id.
    std::unordered_map<std::int64_t, std::vector<Bucketed>> buckets_;
    std::uint64_t revision_ = 0;
    std::size_t inconsistent_ = 0;
};

} // namespace rg
