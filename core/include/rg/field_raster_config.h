// rg/field_raster_config.h - data/world/field_render.json (rg.field_render/1): sizes and tunables of the field id raster
// and of what the ground shader does with it (fields plan F4, docs/fields_plan.md 2.2-2.4; the farm's
// data/farm/field_region.json, farm.field_region/1, is the model). Limits are config, not code. Engine-neutral.
//
// The id raster: two levels of toroid x toroid pages, each id_texels x id_texels texels of texel_mm. Level 0 (near) is
// read by the shader up to its reach_m; level 1 (far) takes the rest. The table geometry stays rg::FieldTableConfig.
#pragma once

#include "rg/field_crops.h"

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace rg {

// One level of the id raster.
struct FieldIdLevel {
    std::string id;
    std::int32_t texel_mm = 4000;
    std::int32_t toroid = 6;   // pages per side that stay resident, direct mapped by the page index modulo this
    std::int32_t reach_m = 0;  // the shader reads this level up to this distance from the camera (0 = the rest)
};

// The map's field layer (fields plan F6, rg/field_map.h): "map" in the same file.
struct FieldMapConfig {
    std::int32_t texels = 256;      // per side of a level-2 tile (1024 m), a power of two: 256 = 4 m texels
    std::int32_t cache_tiles = 64;  // built map tiles a FieldMapView keeps; beyond this the farthest from the view go first
};

struct FieldRasterConfig {
    // ---- the id raster
    std::int32_t id_texels = 256;
    std::int32_t sd_range_texels = 2;      // the signed distance in a texel is stored within +-this many texels
    std::int32_t thin_bias_permille = 0;   // a field thinner than a texel wins the texels within half a texel of it when it would
                                           // otherwise own none: its depth counts this share of (texel - width) more in the
                                           // ownership contest (0 = off)
    std::array<FieldIdLevel, 2> levels{};
    std::int32_t id_layers_per_frame = 1;  // id page layers handed to the renderer per frame
    std::int32_t plan_hz = 4;              // how often the worker looks at the camera when it has no page to build
    // ---- the field table upload
    std::int32_t table_layers_per_frame = 2;
    // ---- what the ground shader does with it
    std::array<double, 2> fade_m{2500.0, 3000.0}; // the low tier fades to the terrain's vertex colours between these distances
    double soil_range_m = 250.0;                  // near a field the soil texture modulates the field colour up to here
    // ---- the map's field layer
    FieldMapConfig map{};
    // ---- the medium and high tiers: lid, tufts, billboards (F5)
    FieldCropConfig crops;

    // Metres of one page of a level; mm in the integer form the raster uses.
    [[nodiscard]] std::int64_t page_mm(int level) const noexcept {
        return static_cast<std::int64_t>(levels[static_cast<std::size_t>(level)].texel_mm) * id_texels;
    }
    [[nodiscard]] std::int32_t id_layers_total() const noexcept { return levels[0].toroid * levels[0].toroid + levels[1].toroid * levels[1].toroid; }
    // First layer of a level in the id array (level 0 first).
    [[nodiscard]] std::int32_t level_first_layer(int level) const noexcept { return level == 0 ? 0 : levels[0].toroid * levels[0].toroid; }
};

// Loads and checks the file (every key required, unknown keys rejected, a "sources" entry for each block). nullopt with
// a message "<path>: <block>: <what>" in `error`.
//   Checks beyond the types and ranges: id_texels a power of two; the near level has a reach, within what its toroid
//   keeps resident around the camera ((toroid / 2 - 1) whole pages in every direction); the far page is a whole number
//   of near pages; a page is a whole number of 64 m (the shader's origin tile); fade_m ascending.
std::optional<FieldRasterConfig> load_field_raster_config(const std::string& path, std::string* error);

} // namespace rg
