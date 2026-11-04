#include "rg/crop_looks.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace rg {
namespace {
using detail::json;

double clamp01(double v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

LookRgb lerp_plain(const LookRgb& a, const LookRgb& b, double t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t}; }

// A strict reader over one JSON object: every key read once, unknown keys rejected by finish(). The first problem
// wins; later reads become no-ops.
class Reader {
public:
    Reader(const json& o, std::string ctx, std::string& err) : o_(o), ctx_(std::move(ctx)), err_(err) {
        if (!o_.is_object()) fail("an object expected");
    }
    bool ok() const { return err_.empty(); }
    void fail(const std::string& what) {
        if (err_.empty()) err_ = ctx_ + ": " + what;
    }
    const json* field(const char* key) {
        seen_.insert(key);
        if (!ok()) return nullptr;
        const auto it = o_.find(key);
        if (it == o_.end()) {
            fail(std::string("missing key \"") + key + "\"");
            return nullptr;
        }
        return &*it;
    }
    void ignore(const char* key) { seen_.insert(key); }
    double number(const char* key, double lo, double hi) {
        const json* v = field(key);
        if (!v) return lo;
        if (!v->is_number()) {
            fail(std::string(key) + ": a number expected");
            return lo;
        }
        const double x = v->get<double>();
        if (!(x >= lo && x <= hi)) fail(std::string(key) + ": out of range");
        return x;
    }
    std::int32_t integer(const char* key, std::int32_t lo, std::int32_t hi) {
        const json* v = field(key);
        if (!v) return lo;
        if (!v->is_number_integer()) {
            fail(std::string(key) + ": an integer expected");
            return lo;
        }
        const std::int64_t x = v->get<std::int64_t>();
        if (x < lo || x > hi) fail(std::string(key) + ": out of range");
        return static_cast<std::int32_t>(x);
    }
    bool boolean(const char* key) {
        const json* v = field(key);
        if (!v) return false;
        if (!v->is_boolean()) fail(std::string(key) + ": true or false expected");
        return v->is_boolean() && v->get<bool>();
    }
    std::string str(const char* key) {
        const json* v = field(key);
        if (!v) return {};
        if (!v->is_string()) fail(std::string(key) + ": a string expected");
        return v->is_string() ? v->get<std::string>() : std::string();
    }
    LookRgb rgb(const char* key) {
        const json* v = field(key);
        LookRgb c;
        if (!v) return c;
        if (!v->is_array() || v->size() != 3) {
            fail(std::string(key) + ": three numbers expected");
            return c;
        }
        double* p[3] = {&c.r, &c.g, &c.b};
        for (std::size_t i = 0; i < 3; ++i) {
            if (!(*v)[i].is_number()) {
                fail(std::string(key) + ": numbers expected");
                return c;
            }
            *p[i] = (*v)[i].get<double>();
            if (!(*p[i] >= 0 && *p[i] <= 1)) fail(std::string(key) + ": a colour channel is in 0..1");
        }
        return c;
    }
    std::vector<std::string> names(const char* key) {
        std::vector<std::string> out;
        const json* v = field(key);
        if (!v) return out;
        if (!v->is_array() || v->empty()) {
            fail(std::string(key) + ": a non-empty array of names expected");
            return out;
        }
        for (const json& e : *v) {
            if (!e.is_string()) {
                fail(std::string(key) + ": names expected");
                return out;
            }
            out.push_back(e.get<std::string>());
        }
        return out;
    }
    void finish() {
        if (!ok()) return;
        for (auto it = o_.begin(); it != o_.end(); ++it)
            if (!seen_.contains(it.key())) {
                fail("unknown key \"" + it.key() + "\"");
                return;
            }
    }
    const std::string& ctx() const { return ctx_; }

private:
    const json& o_;
    std::string ctx_;
    std::string& err_;
    std::set<std::string> seen_;
};

std::int32_t index_of(const std::vector<std::string>& list, const std::string& name) {
    const auto it = std::find(list.begin(), list.end(), name);
    return it == list.end() ? -1 : static_cast<std::int32_t>(it - list.begin());
}

} // namespace

std::int32_t CropArt::extra_layer(const std::string& name) const {
    const std::int32_t i = index_of(extra_layers, name);
    return i < 0 ? -1 : static_cast<std::int32_t>(tuft_sets.size()) * tuft_stages + i;
}

std::uint16_t CropLooks::look_id(const std::string& name) const {
    for (std::size_t i = 0; i < crops.size(); ++i)
        if (crops[i].name == name) return static_cast<std::uint16_t>(i + 1);
    return 0;
}

const CropLook* CropLooks::look(std::uint16_t id) const { return id >= 1 && id <= crops.size() ? &crops[id - 1u] : nullptr; }

LookStage CropLooks::stage_at(const CropLook& look, double bbch) {
    const std::vector<LookStage>& k = look.stages;
    if (k.empty()) return {};
    if (bbch <= k.front().bbch) return k.front();
    for (std::size_t i = 1; i < k.size(); ++i) {
        if (bbch < k[i].bbch) {
            const LookStage& a = k[i - 1];
            const LookStage& b = k[i];
            const double t = (bbch - a.bbch) / (b.bbch - a.bbch);
            LookStage s;
            s.bbch = bbch;
            s.height_m = a.height_m + (b.height_m - a.height_m) * t;
            s.cover = a.cover + (b.cover - a.cover) * t;
            s.rgb = lerp_plain(a.rgb, b.rgb, t);
            s.tuft = a.tuft;
            return s;
        }
    }
    return k.back();
}

double CropLooks::standing_cover(const CropLook& look, double bbch, double cc) const {
    const LookStage st = stage_at(look, bbch);
    const double t = clamp01((bbch - senescent_from_bbch) / (senescent_to_bbch - senescent_from_bbch));
    const double late = t * t * (3 - 2 * t);
    return cc + (std::max(cc, st.cover) - cc) * late;
}

LookRgb mix_rgb(const LookRgb& a, const LookRgb& b, double t) {
    t = clamp01(t);
    const auto ch = [t](double x, double y) {
        const double lx = x * x, ly = y * y;
        return std::sqrt(lx + (ly - lx) * t);
    };
    return {ch(a.r, b.r), ch(a.g, b.g), ch(a.b, b.b)};
}

std::uint8_t colour_byte(double c) { return static_cast<std::uint8_t>(clamp01(c) * 255 + 0.5); }

// The farm's CropLooks::colour_of(FieldSummary) on continuous inputs (its permille means divided by 1000).
LookRgb CropLooks::colour_of(const GroundState& s) const {
    LookRgb soil = mix_rgb(soil_dry, soil_wet, clamp01(s.wetness));
    const double tone = std::clamp(s.soil_tone, -1.0, 1.0);
    const double dark = (1 - tilled_dark * clamp01(s.rough)) * (1 - soil_tone_gain * tone);
    soil = {soil.r * dark, soil.g * dark, soil.b * dark};
    LookRgb col = mix_rgb(soil, straw, clamp01(s.straw) * straw_mix);
    double cover_eff = 0;
    if (const CropLook* l = look(s.look_id)) {
        LookRgb cc = stage_at(*l, s.bbch).rgb;
        cc = mix_rgb(cc, stress, clamp01(s.stress) * stress_gain);
        cover_eff = standing_cover(*l, s.bbch, clamp01(s.cover)) * clamp01(s.stand);
        col = mix_rgb(col, cc, cover_eff);
    }
    const double weeds = clamp01(s.weeds_g_m2 / weed_full_g_m2) * weed_mix * (1 - cover_eff);
    if (weeds > 0) col = mix_rgb(col, weed, weeds);
    return col;
}

double trend_window_weight(const std::array<double, 4>& w, double doy) {
    if (doy <= w[0] || doy >= w[3]) return 0;
    if (doy < w[1]) return (doy - w[0]) / (w[1] - w[0]);
    if (doy <= w[2]) return 1;
    return (w[3] - doy) / (w[3] - w[2]);
}

PatternKind CropLooks::pattern_of(const GroundState& s, std::int32_t* pitch_mm) const {
    PatternKind kind = PatternKind::None;
    std::int32_t pitch = 0;
    if (const CropLook* l = look(s.look_id)) {
        kind = PatternKind::DrilledRows;
        pitch = l->row_pitch_mm;
    } else if (s.rough >= furrow_loosening) {
        kind = PatternKind::Furrow;
        pitch = furrow_pitch_mm;
    } else if (s.rough >= tine_loosening) {
        kind = PatternKind::TineLine;
        pitch = tine_pitch_mm;
    } else if (s.straw >= stubble_cover) {
        kind = PatternKind::StubbleRows;
        pitch = stubble_pitch_mm;
    }
    if (pitch_mm) *pitch_mm = pitch;
    return kind;
}

std::optional<CropLooks> load_crop_looks(const std::string& path, std::string* error) {
    std::string err;
    const auto bad = [&](const std::string& what) {
        if (error) *error = path + ": " + what;
        return std::nullopt;
    };
    const auto text = detail::read_text_file(path);
    if (!text) return bad("cannot read");
    const auto parsed = detail::parse_json(*text);
    if (!parsed) return bad("not JSON");
    const json& j = *parsed;
    CropLooks out;
    Reader r(j, "crop_looks", err);
    r.ignore("note");
    if (const std::string fmt = r.str("format"); r.ok() && fmt != "rg.crop_looks/1") r.fail("format must be \"rg.crop_looks/1\"");
    if (const json* g = r.field("ground")) {
        Reader s(*g, "crop_looks.ground", err);
        out.soil_dry = s.rgb("soil_dry");
        out.soil_wet = s.rgb("soil_wet");
        out.straw = s.rgb("straw");
        out.weed = s.rgb("weed");
        out.stress = s.rgb("stress");
        out.tilled_dark = s.number("tilled_dark", 0, 0.9);
        out.soil_tone_gain = s.number("soil_tone_gain", 0, 0.5);
        out.straw_mix = s.number("straw_mix", 0, 1);
        out.weed_full_g_m2 = s.number("weed_full_g_m2", 1, 100000);
        out.weed_mix = s.number("weed_mix", 0, 1);
        out.stress_gain = s.number("stress_gain", 0, 1);
        out.senescent_from_bbch = s.number("senescent_from_bbch", 0, 99);
        out.senescent_to_bbch = s.number("senescent_to_bbch", out.senescent_from_bbch + 1, 100);
        s.finish();
    }
    if (const json* p = r.field("rows")) {
        Reader s(*p, "crop_looks.rows", err);
        out.furrow_pitch_mm = s.integer("furrow_pitch_mm", 5, 1275);
        out.tine_pitch_mm = s.integer("tine_pitch_mm", 5, 1275);
        out.stubble_pitch_mm = s.integer("stubble_pitch_mm", 5, 1275);
        out.furrow_loosening = s.number("furrow_loosening", 0, 1);
        out.tine_loosening = s.number("tine_loosening", 0, 1);
        out.stubble_cover = s.number("stubble_cover", 0, 1);
        s.finish();
    }
    if (const json* a = r.field("art")) {
        Reader s(*a, "crop_looks.art", err);
        out.art.tuft_sets = s.names("tuft_sets");
        out.art.tuft_stages = s.integer("tuft_stages", 1, 16);
        out.art.extra_layers = s.names("extra_layers");
        out.art.canopy_tiles = s.names("canopy_tiles");
        s.finish();
        for (const char* need : {"weed", "stubble", "straw"})
            if (s.ok() && out.art.extra_layer(need) < 0) s.fail(std::string("extra_layers: no layer called ") + need);
    }
    if (const json* crops = r.field("crops")) {
        if (!crops->is_object() || crops->empty()) r.fail("crops: a non-empty object expected");
        else if (crops->size() > static_cast<std::size_t>(CropLooks::kMaxLooks)) r.fail("crops: at most 15 looks (the look texture has 15 rows)");
        std::map<std::string, CropLook> sorted;
        for (auto it = crops->begin(); r.ok() && it != crops->end(); ++it) {
            Reader c(it.value(), "crop_looks.crops." + it.key(), err);
            CropLook look;
            look.name = it.key();
            look.row_pitch_mm = c.integer("row_pitch_mm", 5, 1275);
            look.row_snap = c.boolean("row_snap");
            const auto art_index = [&](const char* key, const std::vector<std::string>& list) {
                const std::string name = c.str(key);
                const std::int32_t i = index_of(list, name);
                if (c.ok() && i < 0) c.fail(std::string(key) + ": no art called \"" + name + "\"");
                return std::max(0, i);
            };
            look.tuft_set = art_index("tuft_set", out.art.tuft_sets);
            look.tuft_width = c.number("tuft_width", 0.05, 4);
            look.canopy_tile = art_index("canopy_tile", out.art.canopy_tiles);
            look.canopy_tile_late = art_index("canopy_tile_late", out.art.canopy_tiles);
            look.vigour = c.number("vigour", 0, 1);
            look.stress_rgb = c.rgb("stress_rgb");
            look.lodged_rgb = c.rgb("lodged_rgb");
            if (const json* st = c.field("stages")) {
                if (!st->is_array() || st->empty()) c.fail("stages: a non-empty array expected");
                for (std::size_t k = 0; c.ok() && k < st->size(); ++k) {
                    Reader t((*st)[k], c.ctx() + ".stages[" + std::to_string(k) + "]", err);
                    LookStage s;
                    s.bbch = t.number("bbch", 0, 99);
                    s.height_m = t.number("height_m", 0, 4);
                    s.cover = t.number("cover", 0, 1);
                    s.rgb = t.rgb("rgb");
                    s.tuft = t.integer("tuft", 0, std::max(0, out.art.tuft_stages - 1));
                    t.finish();
                    if (t.ok() && !look.stages.empty() && !(s.bbch > look.stages.back().bbch)) t.fail("stages must ascend in bbch");
                    look.stages.push_back(s);
                }
            }
            c.finish();
            sorted[look.name] = std::move(look);
        }
        for (auto& kv : sorted) out.crops.push_back(std::move(kv.second));
    }
    if (j.is_object() && j.contains("weather_trend")) {
        if (const json* w = r.field("weather_trend")) {
            Reader s(*w, "crop_looks.weather_trend", err);
            WeatherTrendDesc d;
            d.gdd_base_c = s.number("gdd_base_c", -10, 20);
            d.normal_years = s.integer("normal_years", 2, 100);
            d.max_shift_days = s.number("max_shift_days", 0, 30);
            d.water_shift_days = s.number("water_shift_days", 0, 30);
            d.water30_scale_sd = s.number("water30_scale_sd", 0.1, 10);
            d.water90_scale_sd = s.number("water90_scale_sd", 0.1, 10);
            const auto window = [&](const char* key, std::array<double, 4>& out) {
                const json* v = s.field(key);
                if (!v) return;
                if (!v->is_array() || v->size() != 4) return s.fail(std::string(key) + ": four days of the year expected");
                for (std::size_t i = 0; i < 4; ++i) {
                    if (!(*v)[i].is_number()) return s.fail(std::string(key) + ": numbers expected");
                    out[i] = (*v)[i].get<double>();
                    if (!(out[i] >= 1 && out[i] <= 365) || (i > 0 && !(out[i] >= out[i - 1])))
                        return s.fail(std::string(key) + ": ascending days in 1..365 expected");
                }
            };
            window("gdd_window_doy", d.gdd_window);
            window("water_window_doy", d.water_window);
            window("stress_window_doy", d.stress_window);
            d.drought_stress = s.number("drought_stress", 0, 1);
            if (const json* m = s.field("drought_sensitivity")) {
                if (!m->is_object()) s.fail("drought_sensitivity: an object of look names expected");
                for (auto it = m->begin(); s.ok() && it != m->end(); ++it) {
                    if (out.look_id(it.key()) == 0) s.fail("drought_sensitivity: no look called \"" + it.key() + "\"");
                    else if (!it.value().is_number() || !(it.value().get<double>() >= 0 && it.value().get<double>() <= 2))
                        s.fail("drought_sensitivity." + it.key() + ": a number in 0..2 expected");
                    else d.drought_sensitivity[it.key()] = it.value().get<double>();
                }
            }
            d.grass_dryness = s.number("grass_dryness", 0, 1);
            s.finish();
            out.weather_trend = d;
        }
    }
    if (const json* src = r.field("sources")) {
        if (!src->is_object()) r.fail("sources: an object expected");
        else {
            for (const char* need : {"ground", "rows", "art", "crops"})
                if (r.ok() && (!src->contains(need) || !(*src)[need].is_string() || (*src)[need].get<std::string>().size() < 4))
                    r.fail(std::string("sources: no source for \"") + need + "\"");
            if (r.ok() && out.weather_trend &&
                (!src->contains("weather_trend") || !(*src)["weather_trend"].is_string() || (*src)["weather_trend"].get<std::string>().size() < 4))
                r.fail("sources: no source for \"weather_trend\"");
        }
    }
    r.finish();
    if (!err.empty()) return bad(err);
    return out;
}

} // namespace rg
