// rg/crop_looks.h - data/world/crop_looks.json (rg.crop_looks/1): how a field looks, the one look table racing_game and
// the farming game share (fields plan F2, docs/fields_plan.md 3.3). Per crop look a BBCH-keyed table of height, cover,
// colour and tuft stage; the soil, straw, weed and stress colours; the row pitches; the order of the crop art. Ported
// from the farm's farm/visual/crop_looks.h (rendering.md sections 6 and 10) without its land-use ramps and engine
// palette: racing_game's crop calendar (rg/crops.h) gives every land use a crop, and a field's look id is fixed by the
// table itself.
//
// Colours are in the terrain shader's albedo space, linear = c * c: a table byte is round(255 * c), the shader squares
// it. Mixing is in linear light (square, mix, square root) with + - * / and sqrt only, so a colour is the same on every
// platform. Engine-neutral; the renderer only uploads what field_looks.h packs.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rg {

struct LookRgb {
    double r = 0, g = 0, b = 0;
    friend bool operator==(const LookRgb&, const LookRgb&) = default;
};

// One key of a look's stage table. Height, cover and colour are linear between keys; `tuft` holds from its key on.
struct LookStage {
    double bbch = 0, height_m = 0, cover = 0;
    LookRgb rgb;
    std::int32_t tuft = 0; // stage inside the look's tuft set, 0 .. art.tuft_stages - 1
};

struct CropLook {
    std::string name;
    std::int32_t row_pitch_mm = 125;
    bool row_snap = false;          // tufts stand on the rows
    std::int32_t tuft_set = 0;      // index into art.tuft_sets
    double tuft_width = 1;
    std::int32_t canopy_tile = 0, canopy_tile_late = 0; // index into art.canopy_tiles
    double vigour = 1;              // a of height = stage height x (a + (1 - a) x min(1, cc / stage cover))
    LookRgb stress_rgb, lodged_rgb;
    std::vector<LookStage> stages;  // ascending BBCH
};

// How the weather trend (rg/field_weather_trend.h, fields plan 2.5) moves the default look: crop_looks.json's optional
// "weather_trend" block. A window is four days of the (non-leap) year a, b, c, d: weight 0 before a, ramping to 1 at b,
// 1 to c, back to 0 at d.
struct WeatherTrendDesc {
    double gdd_base_c = 5;            // degree-day base, sum of max(0, Tmean - base) since 1 January
    std::int32_t normal_years = 10;   // synthetic years of the normal
    double max_shift_days = 14;       // cap on the stage date shift
    double water_shift_days = 10;     // stage shift at the 90-day water index -1 (dry: earlier) / +1 (wet: later)
    double water30_scale_sd = 1, water90_scale_sd = 1; // index = tanh(anomaly / (scale x the normal's sd))
    std::array<double, 4> gdd_window{}, water_window{}, stress_window{};
    double drought_stress = 0.8;      // stress at the 30-day water index -1 for a look of sensitivity 1
    std::map<std::string, double> drought_sensitivity; // per look name; a look not listed has 0
    double grass_dryness = 1;         // the terrain grass layer's dryness at the 30-day water index -1
};

// Weight of a day of year in a window (see WeatherTrendDesc).
double trend_window_weight(const std::array<double, 4>& w, double doy);

// The order of the crop art layers (tools/cropgen writes them in this order).
struct CropArt {
    std::vector<std::string> tuft_sets;
    std::int32_t tuft_stages = 0;
    std::vector<std::string> extra_layers; // after the sets: weed, stubble, straw
    std::vector<std::string> canopy_tiles;
    std::int32_t extra_layer(const std::string& name) const; // -1 for none
};

// What a field shows, on the scales the colour needs (field_looks.h FieldAppearance carries the same numbers).
struct GroundState {
    std::uint16_t look_id = 0;   // 1 + index into CropLooks::crops; 0 = no crop standing
    double bbch = 0;
    double cover = 0;            // green canopy share 0..1 (the default source: the stage's cover)
    double stand = 1;            // share of the field the crop stands on
    double stress = 0;           // 0..1
    double weeds_g_m2 = 0;
    double wetness = 0;          // 0 dry .. 1 wet soil
    double rough = 0;            // soil loosening 0..1
    double straw = 0;            // residue cover 0..1
    double soil_tone = 0;        // -1 sandy, poor, light .. +1 clayey, rich, dark
};

// The pattern a row draws (the farm's page_format.h PatternKind, values fixed: they are stored in the table).
enum class PatternKind : std::uint8_t { None = 0, Furrow = 1, DiscGroove = 2, TineLine = 3, DrilledRows = 4, RollStripes = 5, StubbleRows = 6 };

class CropLooks {
public:
    // At most this many looks: the look texture has 15 rows (the farm's encode_look_table).
    static constexpr int kMaxLooks = 15;

    LookRgb soil_dry, soil_wet, straw, weed, stress;
    double senescent_from_bbch = 60, senescent_to_bbch = 75;
    double tilled_dark = 0;      // soil darkening at loosening 1
    double soil_tone_gain = 0;   // bare soil brightness at tone -1 / +1: x (1 - gain * tone)
    double straw_mix = 1;        // share of the straw colour at residue cover 1
    double weed_full_g_m2 = 100; // weed biomass that shows fully
    double weed_mix = 0.5;
    double stress_gain = 0.5;
    std::int32_t furrow_pitch_mm = 350, tine_pitch_mm = 250, stubble_pitch_mm = 180;
    double furrow_loosening = 0.6, tine_loosening = 0.3, stubble_cover = 0.3;
    CropArt art;
    std::vector<CropLook> crops; // ascending name; look id = index + 1
    std::optional<WeatherTrendDesc> weather_trend; // absent: the default look follows the date alone

    // The look id of a name, 0 for none.
    std::uint16_t look_id(const std::string& name) const;
    const CropLook* look(std::uint16_t look_id) const;

    // The stage table at a BBCH: linear between keys, clamped at the ends; the tuft stage of the last key at or below.
    static LookStage stage_at(const CropLook& look, double bbch);
    // The share of the ground the crop hides, given the green canopy cc: cc before senescence, the stage's cover after
    // it (a ripe crop keeps standing while cc falls away), smoothstep between senescent_from_bbch and senescent_to_bbch.
    double standing_cover(const CropLook& look, double bbch, double cc) const;

    // The far colour of a field.
    LookRgb colour_of(const GroundState& s) const;
    // The row pattern and its pitch (mm) for a state: drilled rows under a crop, else furrows, tine lines or stubble
    // rows by loosening and straw, else none.
    PatternKind pattern_of(const GroundState& s, std::int32_t* pitch_mm) const;
};

// Loads and checks the table (format rg.crop_looks/1, every key required, unknown keys rejected, a "sources" entry for
// each block). nullopt with a message in `error`.
std::optional<CropLooks> load_crop_looks(const std::string& path, std::string* error);

// Linear-light mix of two display colours, t clamped to [0, 1].
LookRgb mix_rgb(const LookRgb& a, const LookRgb& b, double t);
// The byte a colour channel is stored as.
std::uint8_t colour_byte(double c);

} // namespace rg
