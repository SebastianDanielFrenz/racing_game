#include "rg/snow_look.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace rg {

namespace {
double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double lerp(double a, double b, double t) { return a + (b - a) * t; }
double num(double v) { return std::isfinite(v) ? v : 0.0; }

bool fail(std::string* err, const std::string& msg) {
    if (err) *err = msg;
    return false;
}

bool read_curve(const detail::json& o, const char* key, bool required, std::vector<SnowCurvePoint>& out,
                const std::string& where, std::string* err) {
    const auto it = o.find(key);
    if (it == o.end()) return required ? fail(err, where + ": \"" + key + "\" (curve) is required") : true;
    if (!it->is_array() || (required && it->empty())) return fail(err, where + ": \"" + key + "\" must be a non-empty array of [mm, value]");
    out.clear();
    for (const auto& p : *it) {
        if (!p.is_array() || p.size() != 2 || !p[0].is_number() || !p[1].is_number())
            return fail(err, where + ": \"" + key + "\" entries must be [mm, value]");
        SnowCurvePoint c{p[0].get<double>(), p[1].get<double>()};
        if (!std::isfinite(c.mm) || !std::isfinite(c.value) || c.mm < 0 || c.value < 0 || c.value > 1)
            return fail(err, where + ": \"" + key + "\" needs mm >= 0 and value in 0..1");
        if (!out.empty() && c.mm <= out.back().mm)
            return fail(err, where + ": \"" + key + "\" mm must be strictly ascending");
        out.push_back(c);
    }
    return true;
}

bool read_rgb(const detail::json& o, const char* key, std::array<double, 3>& out, const std::string& where, std::string* err) {
    const auto it = o.find(key);
    if (it == o.end()) return true;
    if (!it->is_array() || it->size() != 3) return fail(err, where + ": \"" + key + "\" must be [r, g, b]");
    for (int i = 0; i < 3; ++i) {
        if (!(*it)[i].is_number()) return fail(err, where + ": \"" + key + "\" must be [r, g, b]");
        out[i] = (*it)[i].get<double>();
        if (!(out[i] >= 0.0 && out[i] <= 1.0)) return fail(err, where + ": \"" + key + "\" values must be in 0..1");
    }
    return true;
}

bool read_unit(const detail::json& o, const char* key, double& out, const std::string& where, std::string* err) {
    if (!o.contains(key)) return true;
    if (!detail::get_number(o, key, out) || !(out >= 0.0 && out <= 1.0))
        return fail(err, where + ": \"" + key + "\" must be a number in 0..1");
    return true;
}

bool read_track(const detail::json& o, SnowTrackConfig& t, const std::string& where, std::string* err) {
    if (!o.is_object()) return fail(err, where + ": \"track\" must be an object");
    static const std::set<std::string> known = {"albedo", "roughness", "edge_m", "wander_m", "break_up", "separation_m", "half_width_m"};
    for (auto it = o.begin(); it != o.end(); ++it)
        if (!known.count(it.key())) return fail(err, where + ": track: unknown key \"" + it.key() + "\"");
    auto pos = [&](const char* key, double& v) {
        if (!o.contains(key)) return true;
        if (!detail::get_number(o, key, v) || !std::isfinite(v) || v < 0.0 || v > 5.0)
            return fail(err, where + ": track: \"" + key + "\" must be a number in 0..5");
        return true;
    };
    return read_rgb(o, "albedo", t.albedo, where + ": track", err) && read_unit(o, "roughness", t.roughness, where + ": track", err) &&
           read_unit(o, "break_up", t.break_up, where + ": track", err) && pos("edge_m", t.edge_m) && pos("wander_m", t.wander_m) &&
           pos("separation_m", t.separation_m) && pos("half_width_m", t.half_width_m);
}

bool read_class(const detail::json& o, SnowClassConfig& c, const std::string& where, std::string* err) {
    if (!o.is_object()) return fail(err, where + ": must be an object");
    static const std::set<std::string> known = {"cover", "deep", "tracks", "albedo", "deep_albedo", "slush_albedo", "roughness",
                                                "slush_roughness", "relief_keep", "deep_relief_keep", "soften_deep", "fine_noise", "track", "_comment"};
    for (auto it = o.begin(); it != o.end(); ++it)
        if (!known.count(it.key())) return fail(err, where + ": unknown key \"" + it.key() + "\"");
    if (o.contains("track") && !read_track(o["track"], c.track, where, err)) return false;
    return read_curve(o, "cover", true, c.cover, where, err) && read_curve(o, "deep", true, c.deep, where, err) &&
           read_curve(o, "tracks", false, c.tracks, where, err) && read_rgb(o, "albedo", c.albedo, where, err) &&
           read_rgb(o, "deep_albedo", c.deep_albedo, where, err) && read_rgb(o, "slush_albedo", c.slush_albedo, where, err) &&
           read_unit(o, "roughness", c.roughness, where, err) && read_unit(o, "slush_roughness", c.slush_roughness, where, err) &&
           read_unit(o, "relief_keep", c.relief_keep, where, err) && read_unit(o, "deep_relief_keep", c.deep_relief_keep, where, err) &&
           read_unit(o, "soften_deep", c.soften_deep, where, err) && read_unit(o, "fine_noise", c.fine_noise, where, err);
}
} // namespace

double snow_curve(const std::vector<SnowCurvePoint>& pts, double mm) {
    if (pts.empty()) return 0.0;
    mm = num(mm);
    if (mm <= pts.front().mm) return pts.front().value;
    if (mm >= pts.back().mm) return pts.back().value;
    for (std::size_t i = 1; i < pts.size(); ++i) {
        if (mm <= pts[i].mm) return lerp(pts[i - 1].value, pts[i].value, (mm - pts[i - 1].mm) / (pts[i].mm - pts[i - 1].mm));
    }
    return pts.back().value;
}

std::optional<SnowLookConfig> load_snow_look_config(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) { fail(err, path + ": cannot read"); return std::nullopt; }
    const auto doc = detail::parse_json(*text);
    if (!doc || !doc->is_object()) { fail(err, path + ": not a JSON object"); return std::nullopt; }
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.snow_look/1") {
        fail(err, path + ": format must be \"rg.snow_look/1\"");
        return std::nullopt;
    }
    static const std::set<std::string> known = {"format", "_comment", "slush_water_mm", "slush_min_air_c", "ground", "road"};
    for (auto it = doc->begin(); it != doc->end(); ++it)
        if (!known.count(it.key())) { fail(err, path + ": unknown key \"" + it.key() + "\""); return std::nullopt; }
    SnowLookConfig c;
    if (doc->contains("slush_water_mm") && (!detail::get_number(*doc, "slush_water_mm", c.slush_water_mm) || !(c.slush_water_mm > 0.0))) {
        fail(err, path + ": slush_water_mm must be a number > 0");
        return std::nullopt;
    }
    if (doc->contains("slush_min_air_c") && (!detail::get_number(*doc, "slush_min_air_c", c.slush_min_air_c) || !std::isfinite(c.slush_min_air_c))) {
        fail(err, path + ": slush_min_air_c must be a number");
        return std::nullopt;
    }
    for (const char* k : {"ground", "road"}) {
        const auto it = doc->find(k);
        if (it == doc->end()) { fail(err, path + ": \"" + k + "\" class is required"); return std::nullopt; }
        if (!read_class(*it, std::string(k) == "ground" ? c.ground : c.road, path + ": " + k, err)) return std::nullopt;
    }
    return c;
}

SnowLook snow_look(const SnowClassConfig& cls, const SnowLookConfig& cfg, double snow_mm, double water_mm, double air_temp_c) {
    SnowLook l;
    const double mm = std::max(num(snow_mm), 0.0);
    l.cover = clamp01(snow_curve(cls.cover, mm));
    l.deep = clamp01(snow_curve(cls.deep, mm));
    l.tracks = clamp01(snow_curve(cls.tracks, mm));
    // Slush: snow lying on a wet surface above freezing; it needs snow to exist and grows with the film.
    const double water = std::max(num(water_mm), 0.0);
    const bool warm = std::isfinite(air_temp_c) && air_temp_c >= cfg.slush_min_air_c;
    l.slush = (warm && l.cover > 0.0) ? clamp01(water / cfg.slush_water_mm) : 0.0;
    const double relief = lerp(1.0, cls.relief_keep, l.cover);
    l.relief_scale = lerp(relief, cls.deep_relief_keep * cls.relief_keep, l.deep);
    l.soften = clamp01(cls.soften_deep * l.deep + 0.5 * l.slush);
    for (int i = 0; i < 3; ++i) {
        const double dry = lerp(cls.albedo[i], cls.deep_albedo[i], l.deep);
        l.albedo[i] = lerp(dry, cls.slush_albedo[i], l.slush);
    }
    l.roughness = lerp(cls.roughness, cls.slush_roughness, l.slush);
    return l;
}

std::array<float, 8> snow_look_pack(const SnowLook& l) {
    return {static_cast<float>(l.cover),     static_cast<float>(l.tracks),     static_cast<float>(l.relief_scale),
            static_cast<float>(l.soften),    static_cast<float>(l.albedo[0]),  static_cast<float>(l.albedo[1]),
            static_cast<float>(l.albedo[2]), static_cast<float>(l.roughness)};
}

std::array<float, 12> snow_look_static(const SnowClassConfig& cls) {
    const SnowTrackConfig& t = cls.track;
    return {static_cast<float>(t.edge_m),     static_cast<float>(t.wander_m),    static_cast<float>(t.break_up),
            static_cast<float>(cls.fine_noise), static_cast<float>(t.albedo[0]),   static_cast<float>(t.albedo[1]),
            static_cast<float>(t.albedo[2]),  static_cast<float>(t.roughness),   static_cast<float>(t.separation_m),
            static_cast<float>(t.half_width_m), 0.0f, 0.0f};
}

} // namespace rg
