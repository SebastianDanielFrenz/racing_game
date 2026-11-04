// rg/field_looks.h - the field look seam (fields plan F2, docs/fields_plan.md section 3): who decides what a field
// looks like on a day. A chain of FieldLookSources is asked in order and the first that holds a field answers;
// racing_game's only source is DefaultFieldLooks (the crop calendar of rg/crops.h on the look table of
// rg/crop_looks.h), and the farming game pushes its simulation in front of it. The answer, a FieldAppearance, is packed
// into the 16-byte field table row (pack_field_row) the renderer uploads; rg/field_table_feed.h keeps those rows.
//
// Rules (plan 3.2): one truth per field (a source behind the one that answered is never asked about that field); the
// renderer reads only (sources are held as shared_ptr<const>); the default source is a pure function of (field, world
// seed, date) and in no state hash. Engine-neutral.
//
// Row layout, 4 texels of RGBA8 (the farm's docs/farm/rendering.md section 6, "Field table row"):
//   T0  R G B  far colour (display space, linear = c * c)      A  wetness
//   T1  R      row-normal heading, 256 steps over 180 degrees, 0 = normal pointing grid east
//       G      bits 0-2 PatternKind, 0x10 unsimulated (from a calendar, no model), 0x20 has detail (the farm's "claimed")
//       B      row pitch in 5 mm                                A  crop height in 1.6 cm
//   T2  R      look id (1 + index in crop_looks.json's sorted looks, 0 none)   G  BBCH x 2.5   B  cover   A  stress
//   T3  R      weeds (of crop_looks weed_full_g_m2)   G  lodging   B  rough (soil loosening)   A  straw (residue cover)
#pragma once

#include "rg/crop_looks.h"
#include "rg/crops.h"
#include "rg/field_weather_trend.h"
#include "rg/sky.h"

#include "g2m/layer/field_tile.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rg {

struct FieldKey {
    std::uint64_t g2m_id = 0; // g2m::pack_field_id(source, OSM id, piece)
    friend auto operator<=>(const FieldKey&, const FieldKey&) = default;
};

// What every source is told about a field, from its g2m.fields.geom record.
struct FieldInfo {
    FieldKey key;
    std::string land_use;      // the OSM landuse value (geo2map's field rules name the code), "" for an unknown code
    std::string crop_tag;      // crop=*, "" when absent
    double area_m2 = 0;
    double row_angle_deg = 0;  // direction of the outer ring's longest edge, [0, 180), counter-clockwise from grid east
    g2m::geom::PointMm anchor; // a point inside the field (UTM grid mm)
    std::uint32_t flags = 0;   // g2m::FieldRecord flags
};

// The FieldInfo of a record; the land use string comes from geo2map's built-in German field rules.
FieldInfo field_info(const g2m::FieldRecord& record);

// The table row, unpacked. Scales as GroundState (rg/crop_looks.h).
struct FieldAppearance {
    std::uint16_t look_id = 0;   // 1 + index in crop_looks.json's sorted looks; 0 = no crop standing
    float bbch = 0;              // growth stage; the look table maps it to height, cover, colour and tuft layer
    float cover = 0, height_m = 0; // after vigour; the default source copies the look table's values
    float stand = 1;             // share of the field the crop stands on (colour only, not in the row)
    float stress = 0, weeds_g_m2 = 0, lodging = 0, wetness = 0;
    float rough = 0, straw = 0;  // ground: soil loosening and residue cover
    float soil_tone = 0;         // -1 light .. +1 dark soil (colour only, not in the row)
    float row_heading_deg = 0;   // direction the rows run, [0, 180)
    float row_pitch_m = 0;
    PatternKind pattern = PatternKind::None;
    bool unsimulated = false;    // from a calendar, no model behind it
    bool has_detail = false;     // the source draws this field from its own pages (the farm's claimed fields)
};

GroundState ground_state(const FieldAppearance& a);

inline constexpr int kFieldRowBytes = 16;
using FieldRow = std::array<std::uint8_t, kFieldRowBytes>;
namespace field_row_flag {
inline constexpr std::uint8_t kPatternMask = 0x07;
inline constexpr std::uint8_t kUnsimulated = 0x10;
inline constexpr std::uint8_t kHasDetail = 0x20;
} // namespace field_row_flag

// Packs an appearance; the far colour is computed here from the look table, so every source gets the same colour for
// the same state.
FieldRow pack_field_row(const FieldAppearance& a, const CropLooks& looks);
// The row-normal heading byte of a row direction in hundredths of a degree (g2m row_dir_cdeg); integer only.
std::uint8_t row_normal_heading_byte(std::int64_t row_dir_cdeg);

class FieldLookSource {
public:
    virtual ~FieldLookSource() = default;
    // True when this source holds the field; fills `out` for game day `day`. Called on the feed's thread only.
    virtual bool appearance(const FieldInfo& field, const CivilDate& day, FieldAppearance& out) const = 0;
    // Bumps whenever a held field's appearance changes other than by the day.
    virtual std::uint64_t revision() const = 0;
    // Keys whose appearance changed after revision `since` (not counting day changes); the feed re-asks only those.
    virtual void changed_since(std::uint64_t since, std::vector<FieldKey>& out) const = 0;
};

class FieldLookChain {
public:
    // The farm adds itself here: a source pushed to the front answers before every source already in the chain.
    void push_front(std::shared_ptr<const FieldLookSource> source);
    void push_back(std::shared_ptr<const FieldLookSource> source);
    // Asks the sources in order; the first that holds the field answers. `source_index` = its position, -1 for none.
    bool appearance(const FieldInfo& field, const CivilDate& day, FieldAppearance& out, int* source_index = nullptr) const;
    std::size_t size() const { return sources_.size(); }
    const FieldLookSource& source(std::size_t i) const { return *sources_[i]; }

private:
    std::vector<std::shared_ptr<const FieldLookSource>> sources_;
};

// racing_game's source: rg::field_look's crop and BBCH on the look table. Holds every field whose land use has a
// calendar (farmland, meadow, orchard, vineyard; not farmyard). Never changes except by the day, so revision() is 0.
// With a weather trend (fields plan F3b) the calendar is asked for the trend's stage date (a warm or dry year is ahead)
// and a standing crop gets stress = drought_stress x the look's drought sensitivity x the trend's dryness; still a
// pure function of (field, world seed, climate, trend seed, date).
class DefaultFieldLooks final : public FieldLookSource {
public:
    // nullptr with a message when a crop of the calendar names a look the table does not have.
    static std::shared_ptr<const DefaultFieldLooks> create(std::shared_ptr<const CropConfig> crops, std::shared_ptr<const CropLooks> looks,
                                                           std::string* error,
                                                           std::shared_ptr<const FieldWeatherTrend> trend = nullptr);
    bool appearance(const FieldInfo& field, const CivilDate& day, FieldAppearance& out) const override;
    std::uint64_t revision() const override { return 0; }
    void changed_since(std::uint64_t, std::vector<FieldKey>&) const override {}

    const CropConfig& crops() const { return *crops_; }
    const CropLooks& looks() const { return *looks_; }
    const FieldWeatherTrend* trend() const { return trend_.get(); }

private:
    DefaultFieldLooks(std::shared_ptr<const CropConfig> crops, std::shared_ptr<const CropLooks> looks,
                      std::shared_ptr<const FieldWeatherTrend> trend);
    std::shared_ptr<const CropConfig> crops_;
    std::shared_ptr<const CropLooks> looks_;
    std::shared_ptr<const FieldWeatherTrend> trend_;
    std::vector<std::uint16_t> look_of_crop_; // per CropConfig::crops index
    std::vector<double> drought_of_look_;     // per look id: drought_stress x sensitivity (0 without a trend)
};

} // namespace rg
