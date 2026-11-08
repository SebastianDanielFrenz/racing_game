// rg/field_crops.h - what the medium and high field tiers draw standing on a field (fields plan F5, docs/fields_plan.md 2.2, 2.3
// and 2.6), engine-neutral: the look texture the lid, tufts and billboards read, which 16 m patches of tufts and billboards a camera
// wants, where the tufts and billboard clumps of a patch stand, and the band rule by which a crop cell hands over from its 3D tufts
// to its 2D clump. The shaders in game/shaders/field mirror the band rule (crop_cell_unit, crop_band_swap_m); the tests check the
// rule here.
//
// Ported from the farm (farm/visual/crop_page.h: encode_look_table, pick_tuft_patches, tuft_layout, fit_patch_plane) with the
// farm_ names changed; the farm deletes its copies in M1b. The billboards and the band are new in F5.
//
// The band (plan 2.6, planner 2026-11-04): the ground is cut into crop cells of FieldCropConfig::billboard.cell_m (2 m). A cell
// shows its tufts while the camera is nearer to the cell's centre than its swap distance, and its billboard clump from there on.
// The swap distance is band_start + u * band_m with u a hash of the cell, so every cell swaps as a whole at its own distance inside
// the band; tufts and clump of one cell measure the same distance to the same point, so exactly one of the two shows - never both,
// never neither. Nothing is dithered per screen pixel: a screen-fixed pattern crawls while the camera moves.
#pragma once

#include "rg/crop_looks.h"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace rg {

// ---- the look texture (the farm's farm_looks, here field_looks), kLookTableWidth x kLookTableHeight RGBA8.
// Row r (1..15) of look id r: for each x = BBCH x 2.5, RGB the stage colour (display space), A the tuft layer
// (tuft_set * tuft_stages + stage). Row 16 + r, that look's parameters: x 0 stress colour, A row pitch in 5 mm; x 1 lodged colour,
// A tuft width x 64; x 2 R row snap, G canopy tile, B canopy tile from tuft stage 3 on; x 3 R weed layer, G stubble layer, B straw
// layer; x 4 weed colour, A weed_mix; x 5 R the weed's canopy tile, G stress_gain (x 3 to 5 the same for every look).
inline constexpr int kLookTableWidth = 256;
inline constexpr int kLookTableHeight = 32;
inline constexpr int kLookPitchStepMm = 5;
void encode_look_table(const CropLooks& looks, std::vector<std::uint8_t>& out);

// ---- configuration: field_render.json "crops" (loaded with the rest of the file, rg/field_raster_config.h).
struct FieldCropTier {
    std::string id;                 // a graphics.field_detail value: billboard, medium, high
    double tuft_full_m = 0;         // tufts at full density to here (3D distance)
    double tuft_reach_m = 0;        // the last tuft stands here; 0 = no tufts
    double tuft_width_m = 0.14;     // ribbon width at the base
    bool lid = false;
    bool billboards = false;
    double band_m = 0;              // the tuft -> billboard band: [tuft_reach_m - band_m, tuft_reach_m]
    double billboard_from_m = 0;    // a tier without tufts: billboards from here
};

struct FieldCropConfig {
    std::int32_t patch_mm = 16000;
    std::int32_t tufts_full = 4096;     // tufts in a full patch; the quarter set is a subset
    std::int32_t tufts_quarter = 1024;
    std::int32_t patches_per_frame = 8; // patch instances placed per frame
    double max_patch_fit_m = 0.25;      // a patch plane leaving its corners by more is counted
    double lid_range_m = 300;
    // Billboards: one clump per cell_m[0] square from the band to mid_m, per cell_m[1] square from mid_m (swapping per big cell
    // over mid_band_m, the same rule as the tufts' band) to reach_m; over the last fade_m each clump sinks into the lid.
    double cell_m[2] = {2.0, 4.0};
    double mid_m = 120, mid_band_m = 20, reach_m = 250, fade_m = 40;
    std::vector<FieldCropTier> tiers;   // in graphics.field_detail order
    // The shaders' look tunables (the farm's field_render.json "ground" keys of the lid and tufts): name -> 1 to 4 numbers, set as
    // the global field_<name> (a float or vecN). The names and sizes are fixed: kFieldCropLookKeys.
    std::vector<std::pair<std::string, std::vector<double>>> look;

    [[nodiscard]] const FieldCropTier* tier(const std::string& id) const;
};

struct FieldCropLookKey {
    const char* name;
    int size;
};
// tuft_look 4, tuft_wind 3, tuft_young 4, lid 4, lid_rise 2, lid_depth 4, lid_macro 2, canopy_tile_m 1, view_cover 3,
// weed_tile 4, billboard_look 4 (see data/world/field_render.json "sources" for what each number is).
extern const FieldCropLookKey kFieldCropLookKeys[];
extern const int kFieldCropLookKeyCount;

// ---- the band rule (mirrored in game/shaders/field/field_crop.gdshaderinc)
// A cell's key: floor(world east / cell_m), floor(world north / cell_m). The hash and the unit are exact in float (24 bits), so the
// shader's integer hash gives the same u.
std::uint32_t crop_cell_hash(std::int32_t cx, std::int32_t cy) noexcept;
double crop_cell_unit(std::int32_t cx, std::int32_t cy) noexcept;   // [0, 1), a multiple of 2^-24
// Where the cell swaps: start + u * width.
double crop_band_swap_m(std::int32_t cx, std::int32_t cy, double band_start_m, double band_m) noexcept;
// The band of a tier: [start, end] of the tufts' handover (end = tuft reach); a tier without tufts starts at billboard_from_m with
// no band (start == end).
void crop_band(const FieldCropTier& t, double& start_m, double& end_m) noexcept;

// ---- patches. The patch lattice is world aligned squares of patch_mm; distance is from the camera to the patch's nearest point in
// 3D (height_m over the ground), so a high drone pays for nothing.
struct CropPatch {
    std::int32_t px = 0, py = 0;   // floor(world mm / patch_mm)
    std::uint8_t density = 0;      // tufts: 0 full, 1 quarter; billboards: index into cell_m
    bool operator==(const CropPatch&) const = default;
};
// Tuft patches: full density to r_full_m, quarter to r_quarter_m; nearest first, ties by key (the farm's pick_tuft_patches).
void pick_tuft_patches(std::int64_t camera_east_mm, std::int64_t camera_north_mm, double height_m, double r_full_m, double r_quarter_m, std::int32_t patch_mm,
                       std::vector<CropPatch>& out);
// Billboard patches: every patch some cell of which may show a clump - its farthest point at or past from_m and its nearest point
// before reach_m. density 0 while the nearest point is before mid_m + mid_band_m, else 1 (a patch in the mid band holds both
// cell sizes: it is picked twice, once per density). Nearest first, ties by key then density.
void pick_billboard_patches(std::int64_t camera_east_mm, std::int64_t camera_north_mm, double height_m, double from_m, double mid_m, double mid_band_m,
                            double reach_m, std::int32_t patch_mm, std::vector<CropPatch>& out);

// One tuft of a patch: metres from the patch's north-east corner, x to the south and z to the west (the render frame's axes, so one
// mesh serves every patch), yaw in radians. The quarter set is a subset of the full set: a patch that changes density moves no tuft.
struct TuftPlace {
    float x = 0.0f, z = 0.0f, yaw = 0.0f;
};
void tuft_layout(std::int32_t tufts_full, std::int32_t tufts, double patch_m, std::vector<TuftPlace>& out);
// The clumps of a billboard patch: one at the centre of every cell_m square, same frame as TuftPlace (yaw unused).
void billboard_layout(double patch_m, double cell_m, std::vector<TuftPlace>& out);

// The plane through a patch's four corners by least squares: height = c + a x + b z, in the frame of TuftPlace. misfit_m: how far
// the corners leave it.
struct PatchPlane {
    double a = 0.0, b = 0.0, c = 0.0, misfit_m = 0.0;
};
PatchPlane fit_patch_plane(double h_ne, double h_se, double h_nw, double h_sw, double patch_m) noexcept;
// The plane by least squares through the marked points of an n x n grid of terrain heights over the patch (n >= 2, spacing
// patch_m / (n - 1)): heights[i * n + j] at x = i * step (south) and z = j * step (west), the frame of TuftPlace; a null mark marks
// every point, and so does a mark of fewer than three points that do not lie on one line. misfit_m: the largest distance of a marked
// point from the plane, 0 when none is marked. racing_game's ground is a terrain model, not the farm's smooth fields, so the corners
// alone miss a bump inside the patch; RgFieldCropView marks the points that lie in a field, where the plants stand.
PatchPlane fit_patch_ground(const double* heights, int n, double patch_m, const std::uint8_t* mark) noexcept;

} // namespace rg
