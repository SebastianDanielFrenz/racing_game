// rg/crops.h - the crop calendar: which crop grows on a field polygon and in which growth stage (BBCH) or ground
// state on a given date (V6a, fields plan F2). Engine-neutral. How a crop looks at a BBCH is the look table
// (rg/crop_looks.h, data/world/crop_looks.json); the default field look source (rg/field_looks.h) joins the two.
// Data: data/world/crops.json (rg.crops/2).
//
// Rule: a farmland field follows a rotation picked by hash(field id, world seed) (weighted); its crop for harvest
// year Y is sequence[(hash2 + Y) mod n]. The field id is geo2map's full id (source, OSM id, piece), so two pieces of
// one cut block are two fields. The harvest year changes on the day the current crop's season ends (harvest and
// cultivation done), so autumn-sown crops show up in autumn of the year before their harvest. A per-field date jitter
// spreads sowing/harvest over days. Meadow, orchard, vineyard etc. follow one fixed calendar each. An OSM crop=* tag
// naming a known crop (or alias) overrides the rotation.
#pragma once

#include "rg/sky.h"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace rg {

struct CropStage {
    std::string id;
    int start_doy = 1;          // day of year this stage starts (non-leap numbering)
    bool has_crop = false;      // a crop stands (or is sown): the stage has a BBCH
    double bbch = 0;            // at the stage's start
    double bbch_to = 0;         // reached when the next stage starts (= bbch: the stage holds its BBCH)
    double rough = 0;           // soil loosening 0..1 (ploughed, cultivated, seedbed)
    double straw = 0;           // residue cover 0..1 (stubble, stover)
};

struct CropDef {
    std::string id, label;
    std::string look;                 // the crop_looks.json look it is drawn with (default: id)
    std::vector<std::string> aliases; // OSM crop=* values
    double row_spacing_m = 0.125;
    int season_end_doy = 240;         // field free for the next crop from this day
    std::vector<CropStage> stages;    // ascending start_doy, wraps over New Year
};

struct Rotation {
    double weight = 1;
    std::vector<std::string> sequence; // crop ids
};

struct CropConfig {
    std::uint64_t world_seed = 0;
    int date_jitter_days = 0;
    std::vector<CropDef> crops;
    std::vector<Rotation> rotations;                              // for landuse=farmland
    std::vector<std::pair<std::string, std::string>> fixed_landuse; // OSM landuse/natural value -> crop id
    const CropDef* find(const std::string& id_or_alias) const;
};
std::optional<CropConfig> load_crop_config(const std::string& path, std::string* error);

struct FieldLook {
    std::string crop_id, crop_label, look, stage_id;
    int harvest_year = 0;
    bool has_crop = false;    // the stage has a BBCH (sown or standing)
    double bbch = 0;          // the day's BBCH: linear from the stage's bbch to its bbch_to
    double rough = 0, straw = 0;
    double row_spacing_m = 0;
};

// The field's crop and stage on a local date. `field_id` is geo2map's field id (g2m::pack_field_id); `landuse` the
// OSM landuse (or natural) value ("farmland", "meadow", ...); `crop_tag` the crop=* value or "". nullopt: no rule for
// that landuse.
std::optional<FieldLook> field_look(const CropConfig& config, std::uint64_t field_id, const std::string& landuse,
                                    const std::string& crop_tag, const CivilDate& date);

// Row direction of a field polygon (session x/y metres): the direction of its
// longest edge, degrees in [0, 180). 0 for fewer than two points.
double field_row_angle_deg(const std::vector<std::array<double, 2>>& polygon);

// The crop a farmland field grows in a given harvest year (no tag override).
const CropDef* rotation_crop(const CropConfig& config, std::uint64_t field_id, int harvest_year);

} // namespace rg
