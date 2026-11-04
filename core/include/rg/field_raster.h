// rg/field_raster.h - the field id raster made from a FieldGeometry (fields plan F4, docs/fields_plan.md 2.2): the
// farm's RegionFields (farm/visual/region_fields.h, docs/farm/rendering.md section 6 "Id page") over racing_game's
// resident fields, arithmetic unchanged so the bytes match the farm's for the same polygons. Engine neutral, integer
// inputs (UTM millimetres).
//
// A page of id_texels x id_texels texels of one level holds, per texel,
//     R, G   slot + 1 of the field the texel belongs to or lies next to (0 = none within the stored range), low and
//            high byte; the slot is the field's row in the field table (rg/field_table_feed.h)
//     B      signed distance from the texel centre to that field's outline, positive inside, in steps of range/127
//            around 128, range = sd_range_texels * texel
//     A      the direction in which that distance grows (towards the field's inside), a full turn over 256 steps
// A texel takes the field in which it is deepest, so where two outlines meet the deeper one wins and ties go to the
// lower slot. The shader (and field_lookup_reference, its plain twin) turns the nearest texel and the pixel's offset
// from its centre into a distance for the pixel by a first-order extrapolation, and so draws an outline sharper than the
// texel: a straight edge is exact up to the byte steps. When that says the pixel left the field it also reads the texel
// one texel outward, and a different field there may take the pixel, no deeper than the pixel is outside the first
// (unlike the farm's hop, which on thin neighbours claimed pixels 10-49 m deep - docs/fields_plan.md, F4 census).
//
// A field with holes is its outer ring minus the holes' rings: the signed distance is to the nearest edge of ANY ring,
// positive where the even-odd rule over all the rings says inside.
//
// Pages are pure functions of (geometry, config, page key). A page's signature (page_signature) is a hash of the
// fields it was made from, so a streamer can tell a page that must be made again (a slot changed under it) from one
// that is still right.
#pragma once

#include "rg/field_geometry.h"
#include "rg/field_raster_config.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace rg {

// Where a page of a level lies.
struct FieldPageKey {
    std::int32_t level = 0;
    std::int32_t px = 0, py = 0; // page index: floor(UTM mm / page_mm)
    bool operator==(const FieldPageKey&) const = default;
    bool operator<(const FieldPageKey& o) const noexcept {
        return level != o.level ? level < o.level : (px != o.px ? px < o.px : py < o.py);
    }
};

// The layer of the id array a page lives in (direct mapped on the toroid), and the slot-table texel (RGBA8: px lo/hi,
// py lo/hi).
std::int32_t id_layer_of(const FieldRasterConfig& cfg, const FieldPageKey& key) noexcept;
std::array<std::uint8_t, 4> id_slot_texel(const FieldPageKey& key) noexcept;
inline constexpr std::array<std::uint8_t, 4> kIdSlotEmpty{255, 255, 255, 255};

// The page of a level that holds the point (UTM millimetres).
FieldPageKey page_key_at(const FieldRasterConfig& cfg, int level, std::int64_t east_mm, std::int64_t north_mm) noexcept;

// A full turn over 256 steps, 0 = east, counter-clockwise (north = 64), of a unit direction: the byte the raster stores
// in A. Integer CORDIC (the farm's heading_step, work_grid.cpp), so it is the same on every platform.
std::uint8_t field_angle_step(double nx, double ny) noexcept;

// The one texel of the raster, as the shader reads it.
struct IdTexel {
    std::uint32_t slot_plus1 = 0; // 0 = no field
    double sd_m = 0.0;            // signed distance of the texel centre, metres (positive inside)
    double nx = 0.0, ny = 0.0;    // unit direction in which it grows, east / north
};
IdTexel decode_id_texel(const FieldRasterConfig& cfg, int level, const std::uint8_t* rgba) noexcept;

// What the shader works out for one pixel.
struct IdSample {
    std::uint32_t slot_plus1 = 0;
    double sd_m = -1.0e9; // positive inside the field the sample belongs to
};

// The plain reference of the shader's lookup. `fetch(tx, ty)` returns the 4 bytes of the global texel
// (floor(UTM mm / texel_mm)) of the level, or zeros for a texel that is not resident. east_mm / north_mm: the pixel
// centre.
using IdTexelFetch = std::function<std::array<std::uint8_t, 4>(std::int64_t tx, std::int64_t ty)>;
IdSample field_lookup_reference(const FieldRasterConfig& cfg, int level, const IdTexelFetch& fetch, double east_mm, double north_mm);

class FieldRaster {
public:
    // Null geometry is a programming error (std::invalid_argument).
    explicit FieldRaster(std::shared_ptr<const FieldGeometry> geometry);

    [[nodiscard]] const FieldGeometry& geometry() const noexcept { return *geometry_; }

    // Rows (positions in geometry().fields(), ascending = ascending slot) of the fields whose outline box, grown by
    // `margin_mm`, touches the box.
    void candidates(const std::array<std::int64_t, 4>& box, std::int64_t margin_mm, std::vector<std::uint32_t>& out) const {
        geometry_->candidates(box, margin_mm, out);
    }

    // The id page, id_texels^2 * 4 bytes, row-major from the page's south-west corner (texel (0,0) = south-west, y up).
    struct Scratch {
        std::vector<std::uint32_t> cand;
        std::vector<float> best_sd;
        std::vector<float> best_key; // best_sd plus the thin-field bias: what the ownership contest compares
        std::vector<std::uint32_t> best_slot_plus1;
        std::vector<float> best_nx, best_ny;
    };
    void rasterise(const FieldRasterConfig& cfg, const FieldPageKey& key, std::vector<std::uint8_t>& rgba, Scratch& scratch) const;

    // FNV-1a over the (field id, slot, outline hash) of every field rasterise() would look at for this page (the
    // candidates of the page's box grown by the stored range), ascending id. Equal signatures = equal bytes.
    [[nodiscard]] std::uint64_t page_signature(const FieldRasterConfig& cfg, const FieldPageKey& key, std::vector<std::uint32_t>& cand_scratch) const;

    // Exact signed distance (mm, positive inside) from a point to a field's outline and the unit direction towards its
    // inside: the reference both the raster and the tests use.
    struct Distance {
        double sd_mm = 0.0;
        double nx = 0.0, ny = 0.0;
    };
    [[nodiscard]] Distance exact_distance(std::size_t row, double east_mm, double north_mm) const noexcept;

    // What a field's depth counts extra in the ownership contest of a level whose texel is `texel_mm`: a field of mean
    // width w below one texel gets (texel - w) * permille / 1000, so a strip no texel centre falls into still owns the
    // texels within half a texel of it (stored distances stay true; only the contest is biased). 0 for a field at least
    // one texel wide or with permille 0.
    [[nodiscard]] double ownership_bias_mm(std::size_t row, std::int64_t texel_mm, std::int32_t permille) const noexcept;

private:
    std::shared_ptr<const FieldGeometry> geometry_;
};

} // namespace rg
