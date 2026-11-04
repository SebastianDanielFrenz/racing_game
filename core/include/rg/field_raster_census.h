// rg/field_raster_census.h - two engine-neutral checks of the low field tier (fields plan F4, docs/fields_plan.md 2.2-2.4),
// both pure functions of their inputs so the game, a tool and the unit tests run the same code.
//
//   field_raster_census        the edge census and the near/far agreement of the farm's FR (docs/farm/rendering.md section
//                              12 stage 4: edge p99 0.09 m near, 0.22 m far) on a given geometry. It rasterises the pages
//                              around the camera itself, with FieldRaster, and reads them with the shader's plain twin
//                              (field_lookup_reference): the lookup's distance against the exact polygon distance at points
//                              placed beside field outlines, the wrong-field share, and the share of points in the open
//                              (away from every outline) on which the near and the far level name the same field.
//   field_drive_late_pages     a drive on a virtual clock against the streamer's own plan order: how many pages the shader
//                              would have needed inside the near reach (or the far fade) before the worker had built and the
//                              renderer had installed them. The raster cost of a page and the install budget are inputs.
#pragma once

#include "rg/field_geometry.h"
#include "rg/field_raster_config.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace rg {

struct FieldCensusLevel {
    std::int32_t checked = 0;  // sample points beside an outline (corners and the outline itself left out)
    std::int32_t wrong = 0;    // of them where the lookup names another field than the exact one (0 = none)
    std::int32_t measured = 0; // of them where the lookup names a field and the exact distance to it is below one texel
    double p50 = 0.0, p99 = 0.0, max = 0.0; // |lookup distance - exact distance| over `measured`, metres
    std::int32_t measured_long = 0; // of `measured`: the sample lay beside an edge of at least 8 texels (isolated straight stretches)
    double p99_long = 0.0;          // their p99: the part of the error that is not a short jagged edge
    [[nodiscard]] double wrong_share() const noexcept { return checked > 0 ? static_cast<double>(wrong) / checked : 0.0; }
};

struct FieldCensus {
    FieldCensusLevel near_level; // points within the near reach, read from level 0
    FieldCensusLevel far_level;  // points from the near reach to fade_m[0], read from level 1
    std::int32_t agree_checked = 0, agree_same = 0; // open points within the near reach: near and far name the same field
    std::int32_t agree_near_wrong = 0, agree_far_wrong = 0; // of the same points: each level against the exact owner
    std::int32_t pages_rasterised = 0;
    double raster_ms_mean = 0.0, raster_ms_max = 0.0;
    std::size_t fields_in_range = 0; // fields whose box touches the far band's disc
    [[nodiscard]] double agreement() const noexcept { return agree_checked > 0 ? static_cast<double>(agree_same) / agree_checked : 1.0; }
};

// Absolute UTM metres of the camera. `samples` points per level and as many for the agreement; deterministic in `seed`.
// Points beside outlines are drawn on an outline edge (by length) and moved up to two texels off it; a point within
// `corner_texels` texels of a vertex of its field and a point within 0.025 texel of any outline are left out. The
// exact owner is the raster's own rule: the field the point is deepest in (depth capped at the stored range), the lower
// slot on a tie.
FieldCensus field_raster_census(const FieldRasterConfig& cfg, const std::shared_ptr<const FieldGeometry>& geometry, double east_m,
                                double north_m, std::int32_t samples, std::uint64_t seed = 1, double corner_texels = 1.5);

struct FieldDriveSpec {
    double start_east_m = 0.0, start_north_m = 0.0; // absolute UTM metres
    double heading_deg = 0.0;                        // 0 = east, 90 = north
    double speed_mps = 83.0;
    double seconds = 60.0;
    double raster_ms = 305.0; // what building one page costs the worker (the farm's slowest, a town page)
    double frame_hz = 60.0;
    double near_reach_m = 0.0; // the pages the shader needs: those touching this disc of level 0 (0 = the config's reach)
    double far_reach_m = 0.0;  // ... and of level 1 (0 = fade_m[1])
};

struct FieldDriveResult {
    std::int32_t frames = 0;
    std::int32_t late_near_pages = 0; // distinct near pages that were needed in some frame and not installed
    std::int32_t late_far_pages = 0;
    std::int32_t late_near_frames = 0; // frames with at least one near page missing
    std::int32_t pages_built = 0;
    std::int32_t max_missing_near = 0; // most near pages missing in one frame
};

// The streamer starts warm (its window around the start installed), then the camera drives the straight line.
FieldDriveResult field_drive_late_pages(const FieldRasterConfig& cfg, const FieldDriveSpec& spec);


// Long straight outline edges of the fields around a point, for screenshots and tours that want a field edge in the foreground:
// outer-ring edges whose midpoint lies between min_m and max_m from (east_m, north_m) and which are at least min_length_m long,
// longest first. (in_x, in_y) is the unit direction from the edge into its field. Deterministic.
struct FieldEdgeView {
    std::uint64_t id = 0;
    double mid_east_m = 0.0, mid_north_m = 0.0; // absolute UTM metres
    double in_x = 0.0, in_y = 0.0;
    double length_m = 0.0;
};
std::vector<FieldEdgeView> field_long_edges(const FieldGeometry& geometry, double east_m, double north_m, double min_m, double max_m,
                                            double min_length_m, std::size_t max_count);
} // namespace rg
