// rg/field_geometry.h - the resident fields' outlines as the id raster reads them (fields plan F4, docs/fields_plan.md
// 2.2, the geometry half of the farm's RegionFields). An immutable value: the polygon rings of every field that has a
// table slot, back to back, with its bounding box, mean width 2A/P, slot and a 512 m bin index. rg::FieldStreamer
// builds one at publish and carries it in the FieldColourSnapshot; rg::FieldRaster and rg::FieldRasterStreamer read it.
//
// The fields are listed in ascending SLOT, so a row index (the position in fields()) ascends with the slot and the
// raster's "ties go to the lower row" is "ties go to the lower slot". The raster stores slot + 1 in 16 bits, so a field
// whose slot + 1 does not fit is left out with the fields that have no slot (skipped_no_slot()): the index holds more
// fields than the table has slots, or the table was full when the field arrived.
//
// Coordinates are UTM grid millimetres of the tiles' zone (integer, as the layer stores them). Engine-neutral.
#pragma once

#include "rg/field_index.h"
#include "rg/field_table_feed.h"

#include "g2m/layer/field_tile.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

namespace rg {

struct GeomField {
    std::uint64_t id = 0;                 // g2m field id
    std::int32_t slot = -1;               // table slot, the raster stores slot + 1
    std::array<std::int64_t, 4> bbox{};   // of the outer ring: min easting, min northing, max easting, max northing, mm
    std::uint32_t first_point = 0;        // into FieldGeometry::points(): the outer ring, then the holes' rings, back to back
    std::uint32_t point_count = 0;        // of all the rings together
    std::uint32_t first_ring = 0;         // into FieldGeometry::ring_sizes(): the outer ring's vertex count, then each hole's
    std::uint32_t ring_count = 1;
    std::int64_t area_mm2 = 0;            // outer minus the holes
    std::int64_t width_mm = 0;            // mean width 2A/P over all rings: how wide the field is, for the ones thinner than a texel
    std::uint64_t outline_hash = 0;       // FNV-1a over the rings' vertices, so a page signature sees an outline that changed
};

class FieldGeometry {
public:
    // One field to put in: its polygon (outer ring counter-clockwise, holes clockwise, as g2m stores them) and the
    // slot of the table row. A negative slot is a field without one.
    struct Source {
        std::uint64_t id = 0;
        std::int32_t slot = -1;
        g2m::FieldPolygon polygon;
    };

    // Every field of `index` that has a slot in `feed`.
    static std::shared_ptr<const FieldGeometry> build(const FieldIndex& index, const FieldTableFeed& feed);
    // The same from explicit sources (tests, tools). Any order; ascending slot in the result. Two sources with one slot
    // are a programming error (std::invalid_argument).
    static std::shared_ptr<const FieldGeometry> build_from(std::vector<Source> sources);

    [[nodiscard]] std::size_t size() const noexcept { return fields_.size(); }
    [[nodiscard]] const GeomField& field(std::size_t row) const noexcept { return fields_[row]; }
    [[nodiscard]] const std::vector<GeomField>& fields() const noexcept { return fields_; }
    [[nodiscard]] const std::vector<g2m::geom::PointMm>& points() const noexcept { return points_; }
    [[nodiscard]] const std::vector<std::uint32_t>& ring_sizes() const noexcept { return ring_sizes_; }
    // Row of a field id, or -1.
    [[nodiscard]] std::int64_t row_of(std::uint64_t id) const noexcept;
    // Fields offered without a usable slot (none, or one that does not fit the raster's 16 bits), and with fewer than
    // three vertices in the outer ring.
    [[nodiscard]] std::size_t skipped_no_slot() const noexcept { return skipped_no_slot_; }
    [[nodiscard]] std::size_t skipped_degenerate() const noexcept { return skipped_degenerate_; }
    // FNV-1a over every field's (id, slot, outline_hash): equal for two geometries that rasterise the same.
    [[nodiscard]] std::uint64_t content_hash() const noexcept { return content_hash_; }

    // Rows of the fields whose outline box, grown by `margin_mm`, touches the box (w, s, e, n order of `box` is
    // {min easting, min northing, max easting, max northing}). Ascending.
    void candidates(const std::array<std::int64_t, 4>& box, std::int64_t margin_mm, std::vector<std::uint32_t>& out) const;
    // Does the point lie in some field (on an outline counts as in)? The winding number over every ring of the candidate fields,
    // exact on the integer millimetres (outer rings counter-clockwise, holes clockwise). `scratch` holds the candidates.
    [[nodiscard]] bool contains(std::int64_t east_mm, std::int64_t north_mm, std::vector<std::uint32_t>& scratch) const;

private:
    struct Ref {
        std::uint64_t id;
        std::int32_t slot;
        const g2m::FieldPolygon* polygon;
    };
    static std::shared_ptr<const FieldGeometry> assemble(std::vector<Ref> refs);

    std::vector<GeomField> fields_;
    std::vector<g2m::geom::PointMm> points_;
    std::vector<std::uint32_t> ring_sizes_;
    std::vector<std::pair<std::uint64_t, std::uint32_t>> by_id_; // sorted
    std::size_t skipped_no_slot_ = 0, skipped_degenerate_ = 0;
    std::uint64_t content_hash_ = 0;
    // 512 m bins: key -> rows ascending (looked up only, never iterated)
    static constexpr std::int64_t kBinMm = 512000;
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> bins_;
    static std::uint64_t bin_key(std::int64_t bx, std::int64_t by) noexcept {
        return (static_cast<std::uint64_t>(bx & 0xFFFFFFFF) << 32) | static_cast<std::uint64_t>(by & 0xFFFFFFFF);
    }
};

} // namespace rg
