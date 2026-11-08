// rg/crop_art_layers.h - which picture sits in which layer of the three crop art arrays the field shaders read (fields plan F5,
// docs/fields_plan.md 2.2), engine-neutral: the file lists of the ribbon, canopy and impostor arrays in layer order, and the
// frame table of the impostors (field_impostor_frames). tools/cropgen writes the pictures into data/textures/crop_art; the look
// table (rg/field_crops.h encode_look_table) and the shaders index the arrays by layer, so the order is decided here once and the
// loader on the Godot side (game/scripts/field/field_crop_textures.gd) loads exactly these lists.
//
//   ribbons   tuft_set * art.tuft_stages + stage for each set in crop_looks.json "art", then the extra layers (weed, stubble, straw)
//             in their order: ribbon_<set>_<stage>.png, ribbon_<extra>.png
//   canopy    art.canopy_tiles in order: canopy_<tile>.png
//   impostors the entries of impostors.json in file order, one layer each: the "file" key
//
// field_impostor_frames (field_crop.gdshaderinc, crop_billboard.gdshader): kImpostorStages x kImpostorFrameRows texels of four
// floats. Texel (stage, look_id) = (impostor layer, width_m, height_m, foot_offset_m); texel (stage, 16 + look_id) = (h_ref_m, 0, 0,
// 0). A texel with no impostor has R = -1 (and the h_ref row 0).
#pragma once

#include "rg/crop_looks.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rg {

inline constexpr int kImpostorStages = 5;
inline constexpr int kImpostorFrameRows = 32;

// One entry of data/textures/crop_art/impostors.json (rg.crop_impostors/1).
struct CropImpostor {
    std::string look;
    std::int32_t look_id = 0;   // 1 + index in crop_looks.json's sorted looks
    std::int32_t stage = 0;     // tuft stage 0 .. kImpostorStages - 1
    std::string file;           // relative to the sidecar's folder
    double h_ref_m = 0;         // the crop height the picture was baked at
    double width_m = 0, height_m = 0, foot_offset_m = 0;
    bool operator==(const CropImpostor&) const = default;
};

// Strict: format, the keys read here present and typed, ids and stages in range; a key not read here is ignored (coverage, tile,
// atlas...). nullopt with a message in `error`.
std::optional<std::vector<CropImpostor>> load_crop_impostors(const std::string& path, std::string* error);

// The file names of the ribbon and canopy arrays in layer order (see above), relative to data/textures/crop_art.
std::vector<std::string> crop_ribbon_files(const CropArt& art);
std::vector<std::string> crop_canopy_files(const CropArt& art);

// The frame table: kImpostorStages x kImpostorFrameRows x 4 floats, row-major (row = y). Layer i is impostors[i].
void encode_impostor_frames(const std::vector<CropImpostor>& impostors, std::vector<float>& out);

} // namespace rg
