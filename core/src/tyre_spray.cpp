// tyre_spray.cpp - rg/tyre_spray.h. No Godot, no physics write; plain arithmetic on the published snapshot.
#include "rg/tyre_spray.h"

#include "json_util.h"
#include "rg/tyre_smoke.h"

#include <algorithm>
#include <cmath>

namespace rg {

namespace {

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }

double ramp(double v, double start, double full) {
    if (!(full > start)) return v >= full ? 1.0 : 0.0;
    return clamp01((v - start) / (full - start));
}

bool fail(std::string* err, const std::string& msg) {
    if (err) *err = msg;
    return false;
}

bool source_tag_ok(const std::string& s) {
    return s.rfind("[C]", 0) == 0 || s.rfind("[D]", 0) == 0 || s.rfind("[AS]", 0) == 0;
}

struct NumField {
    const char* key;
    double* out;
    double lo, hi;
};

// Reads the numbers of `o` named in `fields`; rejects unknown keys (besides `extra`), missing keys and out-of-range values.
bool read_numbers(const detail::json& o, const std::vector<NumField>& fields, const std::vector<std::string>& extra,
                  const std::string& where, std::string& why) {
    for (auto it = o.begin(); it != o.end(); ++it) {
        bool known = std::find(extra.begin(), extra.end(), it.key()) != extra.end();
        for (const NumField& f : fields) known = known || it.key() == f.key;
        if (!known) { why = where + ": unknown key \"" + it.key() + "\""; return false; }
    }
    for (const NumField& f : fields) {
        if (!detail::get_number(o, f.key, *f.out) || !std::isfinite(*f.out)) { why = where + ": \"" + f.key + "\" (number) is required"; return false; }
        if (*f.out < f.lo || *f.out > f.hi) { why = where + ": \"" + f.key + "\" is out of range"; return false; }
    }
    return true;
}

bool read_material(const detail::json& o, SprayMaterialConfig& m, const std::string& name, std::string& why) {
    const std::string where = "materials." + name;
    if (!o.is_object()) { why = where + " must be an object"; return false; }
    const std::vector<NumField> fields = {
        {"rate_max_per_s", &m.rate_max_per_s, 0.0, 1e5},     {"lifetime_s", &m.lifetime_s, 0.05, 60.0},
        {"size_min_m", &m.size_min_m, 0.001, 10.0},           {"size_max_m", &m.size_max_m, 0.001, 10.0},
        {"growth", &m.growth, 0.1, 20.0},                     {"speed_base_mps", &m.speed_base_mps, 0.0, 100.0},
        {"speed_ratio", &m.speed_ratio, 0.0, 2.0},            {"carry", &m.carry, 0.0, 1.0},            {"speed_max_mps", &m.speed_max_mps, 0.0, 200.0},
        {"elevation_deg", &m.elevation_deg, -90.0, 90.0},     {"elevation_speed_deg", &m.elevation_speed_deg, -90.0, 90.0},
        {"spread_deg", &m.spread_deg, 0.0, 90.0},             {"side_gain", &m.side_gain, 0.0, 2.0},
        {"gravity_scale", &m.gravity_scale, -2.0, 4.0},       {"drag_per_s", &m.drag_per_s, 0.0, 50.0},
        {"opacity", &m.opacity, 0.0, 1.0},                    {"depth_start", &m.depth_start, 0.0, 1e4},
        {"depth_full", &m.depth_full, 0.0, 1e4},              {"speed_start_mps", &m.speed_start_mps, 0.0, 200.0},
        {"speed_full_mps", &m.speed_full_mps, 0.0, 200.0},    {"unknown_surface_factor", &m.unknown_surface_factor, 0.0, 1.0},
    };
    if (!read_numbers(o, fields, {"rgb", "surface_factor", "source", "rate_exponent", "opacity_low"}, where, why)) return false;
    if (o.contains("rate_exponent")) {
        if (!detail::get_number(o, "rate_exponent", m.rate_exponent) || !(m.rate_exponent >= 0.1 && m.rate_exponent <= 1.0)) { why = where + ": \"rate_exponent\" must be in [0.1, 1]"; return false; }
    }
    if (o.contains("opacity_low")) {
        if (!detail::get_number(o, "opacity_low", m.opacity_low) || !(m.opacity_low >= 0.0 && m.opacity_low <= 1.0)) { why = where + ": \"opacity_low\" must be in [0, 1]"; return false; }
    }
    std::string tag;
    if (!detail::get_string(o, "source", tag) || !source_tag_ok(tag)) { why = where + ": \"source\" needs a [C]/[D]/[AS] tag"; return false; }
    if (m.size_max_m < m.size_min_m) { why = where + ": size_max_m must be >= size_min_m"; return false; }
    if (!(m.speed_full_mps > m.speed_start_mps)) { why = where + ": speed ramp needs full > start"; return false; }
    if (name != "dust" && !(m.depth_full > m.depth_start)) { why = where + ": depth ramp needs full > start"; return false; }
    const auto rgb = o.find("rgb");
    if (rgb == o.end() || !rgb->is_array() || rgb->size() != 3) { why = where + ": \"rgb\" must be an array of 3 numbers"; return false; }
    for (std::size_t i = 0; i < 3; ++i) {
        if (!(*rgb)[i].is_number()) { why = where + ": \"rgb\" must be an array of 3 numbers"; return false; }
        const double v = (*rgb)[i].get<double>();
        if (!std::isfinite(v) || v < 0.0 || v > 1.0) { why = where + ": \"rgb\" entries must be in 0..1"; return false; }
        m.rgb[i] = v;
    }
    const auto sf = o.find("surface_factor");
    if (sf == o.end() || !sf->is_object() || sf->empty()) { why = where + ": \"surface_factor\" (object) is required"; return false; }
    for (auto it = sf->begin(); it != sf->end(); ++it) {
        if (!it->is_number() || !std::isfinite(it->get<double>()) || it->get<double>() < 0.0 || it->get<double>() > 1.0) {
            why = where + ": surface_factor \"" + it.key() + "\" must be a number in 0..1";
            return false;
        }
        m.surface_factor[it.key()] = it->get<double>();
    }
    return true;
}

double surface_of(const SprayMaterialConfig& m, const std::string& surface) {
    const auto it = m.surface_factor.find(surface);
    return it != m.surface_factor.end() ? it->second : m.unknown_surface_factor;
}

constexpr SprayMaterial kAll[kSprayMaterialCount] = {SprayMaterial::Water, SprayMaterial::Mist, SprayMaterial::Snow, SprayMaterial::Dust};

} // namespace

const char* spray_material_name(SprayMaterial m) {
    switch (m) {
        case SprayMaterial::Water: return "water";
        case SprayMaterial::Mist: return "mist";
        case SprayMaterial::Snow: return "snow";
        case SprayMaterial::Dust: return "dust";
    }
    return "?";
}

std::optional<TyreSprayConfig> parse_tyre_spray_config(const std::string& text, std::string* err) {
    const auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) { fail(err, "tyre_spray: not a JSON object"); return std::nullopt; }
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.tyre_spray/1") {
        fail(err, "tyre_spray: format must be \"rg.tyre_spray/1\"");
        return std::nullopt;
    }
    TyreSprayConfig c;
    const std::vector<NumField> fields = {
        {"min_load_n", &c.min_load_n, 0.0, 1e6},           {"slip_start", &c.slip_start, 0.0, 10.0},
        {"slip_full", &c.slip_full, 0.0, 10.0},            {"slip_rate_gain", &c.slip_rate_gain, 0.0, 20.0},
        {"axle_factor_rear", &c.axle_factor_rear, 0.0, 1.0}, {"axle_factor_front", &c.axle_factor_front, 0.0, 1.0},
        {"snow_suppress_mm", &c.snow_suppress_mm, 0.001, 1e4}, {"dry_film_mm", &c.dry_film_mm, 0.0, 100.0},
        {"dry_snow_mm", &c.dry_snow_mm, 0.0, 1e4},         {"attack_s", &c.attack_s, 0.0, 60.0},
        {"release_s", &c.release_s, 0.0, 60.0},            {"scene_particle_budget", &c.scene_particle_budget, 1.0, 1e6},
    };
    std::string why;
    if (!read_numbers(*doc, fields, {"format", "_comment", "materials"}, "tyre_spray", why)) { fail(err, why); return std::nullopt; }
    if (!(c.slip_full > c.slip_start)) { fail(err, "tyre_spray: slip ramp needs full > start"); return std::nullopt; }
    const auto mats = doc->find("materials");
    if (mats == doc->end() || !mats->is_object()) { fail(err, "tyre_spray: \"materials\" (object) is required"); return std::nullopt; }
    for (auto it = mats->begin(); it != mats->end(); ++it) {
        bool known = false;
        for (SprayMaterial m : kAll) known = known || it.key() == spray_material_name(m);
        if (!known) { fail(err, "tyre_spray: materials: unknown material \"" + it.key() + "\""); return std::nullopt; }
    }
    for (SprayMaterial m : kAll) {
        const auto it = mats->find(spray_material_name(m));
        if (it == mats->end()) { fail(err, std::string("tyre_spray: materials.") + spray_material_name(m) + " is required"); return std::nullopt; }
        if (!read_material(*it, c.materials[static_cast<std::size_t>(m)], spray_material_name(m), why)) { fail(err, "tyre_spray: " + why); return std::nullopt; }
    }
    return c;
}

std::optional<TyreSprayConfig> load_tyre_spray_config(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) { fail(err, path + ": cannot read"); return std::nullopt; }
    auto c = parse_tyre_spray_config(*text, err);
    if (!c && err) *err = path + ": " + *err;
    return c;
}

int tyre_spray_pool(const TyreSprayConfig& cfg, SprayMaterial m) {
    const SprayMaterialConfig& mc = cfg.materials[static_cast<std::size_t>(m)];
    const double boost_max = 1.0 + cfg.slip_rate_gain;
    return std::max(1, static_cast<int>(std::ceil(mc.rate_max_per_s * boost_max * mc.lifetime_s)));
}

double tyre_spray_amount(const TyreSprayInput& in, const TyreSprayConfig& cfg, SprayMaterial m) {
    if (!in.valid || in.load_n < cfg.min_load_n) return 0.0;
    const SprayMaterialConfig& mc = cfg.materials[static_cast<std::size_t>(m)];
    const double speed = ramp(std::abs(in.ground_speed_mps), mc.speed_start_mps, mc.speed_full_mps);
    const double surf = surface_of(mc, in.surface);
    const double snow_cover = ramp(in.snow_depth_mm, 0.0, cfg.snow_suppress_mm);
    double depth = 0.0;
    switch (m) {
        case SprayMaterial::Water:
        case SprayMaterial::Mist:
            depth = ramp(in.water_film_mm, mc.depth_start, mc.depth_full) * (1.0 - snow_cover);
            break;
        case SprayMaterial::Snow:
            depth = ramp(in.snow_depth_mm, mc.depth_start, mc.depth_full);
            break;
        case SprayMaterial::Dust:
            depth = (in.water_film_mm < cfg.dry_film_mm && in.snow_depth_mm < cfg.dry_snow_mm) ? 1.0 : 0.0;
            break;
    }
    return clamp01(depth * speed * surf);
}

TyreSprayOutput tyre_spray_target(const TyreSprayInput& in, const TyreSprayConfig& cfg) {
    TyreSprayOutput out;
    const double slide = ramp(in.slip_fraction, cfg.slip_start, cfg.slip_full);
    const double boost = 1.0 + cfg.slip_rate_gain * slide;
    const double axle = in.rear ? cfg.axle_factor_rear : cfg.axle_factor_front;
    const double speed_abs = std::abs(in.ground_speed_mps);
    const double side_sign = in.slip_angle_rad > 0 ? 1.0 : (in.slip_angle_rad < 0 ? -1.0 : 0.0);
    for (SprayMaterial m : kAll) {
        const SprayMaterialConfig& mc = cfg.materials[static_cast<std::size_t>(m)];
        SprayChannel& ch = out.ch[static_cast<std::size_t>(m)];
        ch.amount = tyre_spray_amount(in, cfg, m);
        ch.rate_per_s = mc.rate_max_per_s * std::pow(ch.amount, mc.rate_exponent) * boost * axle;
        ch.ratio = mc.rate_max_per_s > 0 ? ch.rate_per_s / mc.rate_max_per_s : 0.0;
        const double speed_t = ramp(speed_abs, mc.speed_start_mps, mc.speed_full_mps);
        ch.size_m = mc.size_min_m + (mc.size_max_m - mc.size_min_m) * ch.amount;
        ch.size_end_m = ch.size_m * mc.growth;
        ch.exit_speed_mps = std::min(mc.speed_max_mps, mc.speed_base_mps + mc.speed_ratio * speed_abs);
        ch.carry = mc.carry;
        ch.elevation_deg = mc.elevation_deg + mc.elevation_speed_deg * speed_t;
        ch.spread_deg = mc.spread_deg;
        ch.side = side_sign * mc.side_gain * slide;
        ch.lifetime_s = mc.lifetime_s;
        ch.opacity = mc.opacity * (mc.opacity_low + (1.0 - mc.opacity_low) * ch.amount);
        ch.gravity_scale = mc.gravity_scale;
        ch.drag_per_s = mc.drag_per_s;
        for (int k = 0; k < 3; ++k) ch.rgb[k] = mc.rgb[static_cast<std::size_t>(k)];
    }
    return out;
}

TyreSprayOutput TyreSprayWheel::update(const TyreSprayInput& in, const TyreSprayConfig& cfg, double dt_s) {
    TyreSprayOutput out = tyre_spray_target(in, cfg);
    for (std::size_t i = 0; i < kSprayMaterialCount; ++i) {
        const double target = out.ch[i].rate_per_s;
        const double tau = target > rate_[i] ? cfg.attack_s : cfg.release_s;
        const double k = tau > 1e-9 && dt_s > 0 ? 1.0 - std::exp(-dt_s / tau) : 1.0;
        rate_[i] += (target - rate_[i]) * k;
        if (rate_[i] < 0.05) rate_[i] = 0.0; // under one particle in 20 s: off
        out.ch[i].rate_per_s = rate_[i];
        const double rmax = cfg.materials[i].rate_max_per_s;
        out.ch[i].ratio = rmax > 0 ? rate_[i] / rmax : 0.0;
    }
    return out;
}

void TyreSprayWheel::reset() { rate_.fill(0.0); }

std::vector<bool> tyre_spray_rear_flags(const std::vector<double>& wheel_x) {
    std::vector<bool> out(wheel_x.size(), true);
    if (wheel_x.empty()) return out;
    double mean = 0;
    for (double x : wheel_x) mean += x;
    mean /= static_cast<double>(wheel_x.size());
    for (std::size_t i = 0; i < wheel_x.size(); ++i) out[i] = wheel_x[i] <= mean + 1e-9;
    return out;
}

std::vector<TyreSprayInput> tyre_spray_inputs(const FrameSnapshot& snap, const TelemetryStatic& vehicle, const std::vector<bool>& rear) {
    std::vector<TyreSprayInput> out(snap.wheels.size());
    for (std::size_t i = 0; i < snap.wheels.size(); ++i) {
        TyreSprayInput& in = out[i];
        const WheelSnapshot& w = snap.wheels[i];
        in.valid = true;
        in.rear = i < rear.size() ? rear[i] : true;
        in.ground_speed_mps = w.telemetry.vx_contact;
        in.slip_fraction = tyre_smoke_slip_fraction(w.state.slip_ratio, w.state.slip_angle);
        in.slip_angle_rad = w.state.slip_angle;
        in.load_n = w.state.load;
        if (w.state.surface != ps::kInvalidSurfaceId && static_cast<std::size_t>(w.state.surface) < vehicle.surface_names.size())
            in.surface = vehicle.surface_names[w.state.surface];
        else
            in.valid = false;
        if (i < snap.weather.wheel_conditions.size()) {
            const WheelSurfaceCondition& wc = snap.weather.wheel_conditions[i];
            in.water_film_mm = wc.water_mm;
            in.snow_depth_mm = wc.snow_depth_mm;
            in.ice_mm = wc.ice_mm;
        }
    }
    return out;
}

} // namespace rg
