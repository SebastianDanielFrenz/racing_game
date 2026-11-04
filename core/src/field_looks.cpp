#include "rg/field_looks.h"

#include "g2m/layer/field_rules.h"

#include <algorithm>
#include <cmath>

namespace rg {
namespace {

// The farm's permille scale: its rows are built from integer permille means, so a float goes through the same two
// steps and a farm row and an upstream row of the same state are the same bytes.
std::int64_t permille(double v) { return std::llround(std::clamp(v, 0.0, 1.0) * 1000.0); }
std::uint8_t byte_of_permille(std::int64_t v) { return static_cast<std::uint8_t>(std::clamp<std::int64_t>((v * 255 + 500) / 1000, 0, 255)); }

} // namespace

FieldInfo field_info(const g2m::FieldRecord& r) {
    FieldInfo f;
    f.key.g2m_id = r.id;
    for (const g2m::FieldLanduseRule& rule : g2m::builtin_field_rules_de().landuse)
        if (rule.code == r.landuse) f.land_use = rule.value;
    f.crop_tag = r.crop;
    f.area_m2 = r.area_m2();
    f.row_angle_deg = static_cast<double>(r.row_dir_cdeg) / 100.0;
    f.anchor = r.anchor;
    f.flags = r.flags;
    return f;
}

GroundState ground_state(const FieldAppearance& a) {
    GroundState s;
    s.look_id = a.look_id;
    s.bbch = a.bbch;
    s.cover = a.cover;
    s.stand = a.stand;
    s.stress = a.stress;
    s.weeds_g_m2 = a.weeds_g_m2;
    s.wetness = a.wetness;
    s.rough = a.rough;
    s.straw = a.straw;
    s.soil_tone = a.soil_tone;
    return s;
}

std::uint8_t row_normal_heading_byte(std::int64_t row_dir_cdeg) {
    const std::int64_t normal = ((row_dir_cdeg + 9000) % 18000 + 18000) % 18000;
    return static_cast<std::uint8_t>(((normal * 256 + 9000) / 18000) % 256);
}

FieldRow pack_field_row(const FieldAppearance& a, const CropLooks& looks) {
    FieldRow b{};
    const LookRgb c = looks.colour_of(ground_state(a));
    b[0] = colour_byte(c.r);
    b[1] = colour_byte(c.g);
    b[2] = colour_byte(c.b);
    b[3] = byte_of_permille(permille(a.wetness));
    b[4] = row_normal_heading_byte(std::llround(static_cast<double>(a.row_heading_deg) * 100.0));
    std::uint8_t g = static_cast<std::uint8_t>(static_cast<std::uint8_t>(a.pattern) & field_row_flag::kPatternMask);
    if (a.unsimulated) g |= field_row_flag::kUnsimulated;
    if (a.has_detail) g |= field_row_flag::kHasDetail;
    b[5] = g;
    b[6] = static_cast<std::uint8_t>(std::clamp<std::int64_t>(std::llround(static_cast<double>(a.row_pitch_m) * 1000.0) / 5, 0, 255));
    b[7] = static_cast<std::uint8_t>(std::clamp<std::int64_t>(std::llround(static_cast<double>(a.height_m) / 0.016), 0, 255));
    b[8] = static_cast<std::uint8_t>(std::min<int>(a.look_id, 255));
    b[9] = static_cast<std::uint8_t>(std::clamp<std::int64_t>(std::llround(static_cast<double>(a.bbch) * 10.0) / 4, 0, 255));
    b[10] = byte_of_permille(permille(a.cover));
    b[11] = byte_of_permille(permille(a.stress));
    const std::int64_t weed_full_dg = static_cast<std::int64_t>(looks.weed_full_g_m2 * 10.0);
    b[12] = static_cast<std::uint8_t>(std::clamp<std::int64_t>(std::llround(std::max(0.0f, a.weeds_g_m2) * 10.0) * 255 / std::max<std::int64_t>(1, weed_full_dg), 0, 255));
    b[13] = byte_of_permille(permille(a.lodging));
    b[14] = byte_of_permille(permille(a.rough));
    b[15] = byte_of_permille(permille(a.straw));
    return b;
}

void FieldLookChain::push_front(std::shared_ptr<const FieldLookSource> source) { sources_.insert(sources_.begin(), std::move(source)); }
void FieldLookChain::push_back(std::shared_ptr<const FieldLookSource> source) { sources_.push_back(std::move(source)); }

bool FieldLookChain::appearance(const FieldInfo& field, const CivilDate& day, FieldAppearance& out, int* source_index) const {
    for (std::size_t i = 0; i < sources_.size(); ++i) {
        FieldAppearance a;
        if (sources_[i]->appearance(field, day, a)) {
            out = a;
            if (source_index) *source_index = static_cast<int>(i);
            return true;
        }
    }
    if (source_index) *source_index = -1;
    return false;
}

DefaultFieldLooks::DefaultFieldLooks(std::shared_ptr<const CropConfig> crops, std::shared_ptr<const CropLooks> looks,
                                     std::shared_ptr<const FieldWeatherTrend> trend)
    : crops_(std::move(crops)), looks_(std::move(looks)), trend_(std::move(trend)) {
    for (const CropDef& c : crops_->crops) look_of_crop_.push_back(looks_->look_id(c.look));
    drought_of_look_.assign(looks_->crops.size() + 1, 0.0);
    if (trend_)
        for (const auto& [name, sens] : trend_->desc().drought_sensitivity)
            if (const std::uint16_t id = looks_->look_id(name); id != 0) drought_of_look_[id] = trend_->desc().drought_stress * sens;
}

std::shared_ptr<const DefaultFieldLooks> DefaultFieldLooks::create(std::shared_ptr<const CropConfig> crops, std::shared_ptr<const CropLooks> looks,
                                                                   std::string* error, std::shared_ptr<const FieldWeatherTrend> trend) {
    if (!crops || !looks) {
        if (error) *error = "DefaultFieldLooks: no crop calendar or look table";
        return nullptr;
    }
    for (const CropDef& c : crops->crops)
        if (looks->look_id(c.look) == 0) {
            if (error) *error = "DefaultFieldLooks: crop " + c.id + " names the look \"" + c.look + "\", which crop_looks.json does not have";
            return nullptr;
        }
    return std::shared_ptr<const DefaultFieldLooks>(new DefaultFieldLooks(std::move(crops), std::move(looks), std::move(trend)));
}

bool DefaultFieldLooks::appearance(const FieldInfo& field, const CivilDate& day, FieldAppearance& out) const {
    double dryness = 0;
    CivilDate stage_day = day;
    if (trend_) {
        const WeatherTrendDay t = trend_->day(day);
        stage_day = t.stage_date;
        dryness = t.dryness;
    }
    const auto look = field_look(*crops_, field.key.g2m_id, field.land_use, field.crop_tag, stage_day);
    if (!look) return false;
    const CropDef* crop = crops_->find(look->crop_id);
    const std::uint16_t look_id = crop ? look_of_crop_[static_cast<std::size_t>(crop - crops_->crops.data())] : 0;
    FieldAppearance a;
    a.unsimulated = true;
    a.rough = static_cast<float>(look->rough);
    a.straw = static_cast<float>(look->straw);
    a.row_heading_deg = static_cast<float>(field.row_angle_deg);
    if (look->has_crop && look_id != 0) {
        const LookStage st = CropLooks::stage_at(*looks_->look(look_id), look->bbch);
        a.look_id = look_id;
        a.bbch = static_cast<float>(look->bbch);
        a.cover = static_cast<float>(st.cover);
        a.height_m = static_cast<float>(st.height_m);
        a.stress = static_cast<float>(std::clamp(drought_of_look_[look_id] * dryness, 0.0, 1.0));
    }
    std::int32_t pitch_mm = 0;
    a.pattern = looks_->pattern_of(ground_state(a), &pitch_mm);
    a.row_pitch_m = static_cast<float>(pitch_mm) / 1000.0f;
    out = a;
    return true;
}

} // namespace rg
