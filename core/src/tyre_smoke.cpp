// tyre_smoke.cpp - rg/tyre_smoke.h. No Godot, no physics write; plain arithmetic on the published snapshot.
#include "rg/tyre_smoke.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>

namespace rg {

namespace {

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double finite_or(double v, double fallback) { return std::isfinite(v) ? v : fallback; }

// Linear 0..1 ramp between two values (the data guarantees start < full).
double ramp(double v, double start, double full) {
    if (!(full > start)) return v >= full ? 1.0 : 0.0;
    return clamp01((v - start) / (full - start));
}

bool fail(std::string* err, const std::string& msg) {
    if (err) *err = msg;
    return false;
}

struct NumField {
    const char* key;
    double* out;
    double lo, hi; // inclusive range
};

bool source_tag_ok(const std::string& s) {
    return s.rfind("[C]", 0) == 0 || s.rfind("[D]", 0) == 0 || s.rfind("[AS]", 0) == 0;
}

bool read_triple(const detail::json& o, const char* key, std::array<double, 3>& out, double lo, double hi, std::string& why) {
    const auto it = o.find(key);
    if (it == o.end() || !it->is_array() || it->size() != 3) { why = std::string("\"") + key + "\" must be an array of 3 numbers"; return false; }
    for (int i = 0; i < 3; ++i) {
        if (!(*it)[i].is_number()) { why = std::string("\"") + key + "\" must be an array of 3 numbers"; return false; }
        const double v = (*it)[i].get<double>();
        if (!std::isfinite(v) || v < lo || v > hi) { why = std::string("\"") + key + "\" entries must be in [" + std::to_string(lo) + ", " + std::to_string(hi) + "]"; return false; }
        out[static_cast<std::size_t>(i)] = v;
    }
    return true;
}

bool read_cabin(const detail::json& o, TyreSmokeCabin& c, std::string& why) {
    if (!o.is_object()) { why = "a cabin entry must be an object"; return false; }
    struct F { const char* key; double* out; };
    const F fs[] = {{"x_from", &c.x_from}, {"x_to", &c.x_to}, {"y_from", &c.y_from},
                    {"y_to", &c.y_to},     {"z_from", &c.z_from}, {"z_to", &c.z_to}};
    for (auto it = o.begin(); it != o.end(); ++it) {
        bool known = false;
        for (const F& f : fs) known = known || it.key() == f.key;
        if (!known) { why = "cabin: unknown key \"" + it.key() + "\""; return false; }
    }
    for (const F& f : fs) {
        if (!detail::get_number(o, f.key, *f.out) || !std::isfinite(*f.out) || *f.out < 0.0 || *f.out > 1.0) {
            why = std::string("cabin: \"") + f.key + "\" (number in 0..1) is required";
            return false;
        }
    }
    if (!(c.x_to > c.x_from) || !(c.y_to > c.y_from) || !(c.z_to > c.z_from)) {
        why = "cabin: each \"_to\" must be greater than its \"_from\"";
        return false;
    }
    return true;
}

} // namespace

bool TyreSmokeBox::contains(const double p[3]) const {
    for (int i = 0; i < 3; ++i)
        if (std::abs(p[i] - centre[i]) > half[i]) return false;
    return true;
}

std::optional<TyreSmokeConfig> parse_tyre_smoke_config(const std::string& text, std::string* err) {
    const auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) { fail(err, "tyre_smoke: not a JSON object"); return std::nullopt; }
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.tyre_smoke/1") {
        fail(err, "tyre_smoke: format must be \"rg.tyre_smoke/1\"");
        return std::nullopt;
    }
    TyreSmokeConfig c;
    const NumField nums[] = {
        {"slip_power_start_w", &c.slip_power_start_w, 0.0, 1e7},
        {"slip_power_full_w", &c.slip_power_full_w, 0.0, 1e7},
        {"slip_fraction_start", &c.slip_fraction_start, 0.0, 10.0},
        {"slip_fraction_full", &c.slip_fraction_full, 0.0, 10.0},
        {"tread_start_c", &c.tread_start_c, -50.0, 1000.0},
        {"tread_full_c", &c.tread_full_c, -50.0, 1000.0},
        {"flash_c_per_kw", &c.flash_c_per_kw, 0.0, 100.0},
        {"min_load_n", &c.min_load_n, 0.0, 1e6},
        {"wet_start", &c.wet_start, 0.0, 1.0},
        {"wet_full", &c.wet_full, 0.0, 1.0},
        {"attack_s", &c.attack_s, 0.0, 60.0},
        {"release_s", &c.release_s, 0.0, 60.0},
        {"max_rate_per_s", &c.max_rate_per_s, 0.0, 1e5},
        {"lifetime_s", &c.lifetime_s, 0.05, 120.0},
        {"scene_particle_budget", &c.scene_particle_budget, 1.0, 1e6},
        {"far_ref_distance_m", &c.far_ref_distance_m, 0.1, 1e5},
        {"far_size_boost_max", &c.far_size_boost_max, 1.0, 20.0},
        {"opacity_min", &c.opacity_min, 0.0, 1.0},
        {"opacity_max", &c.opacity_max, 0.0, 1.0},
        {"size_start_m", &c.size_start_m, 0.0, 100.0},
        {"size_end_m", &c.size_end_m, 0.0, 100.0},
        {"size_min_scale", &c.size_min_scale, 0.0, 1.0},
        {"tint_start_c", &c.tint_start_c, -50.0, 1000.0},
        {"tint_full_c", &c.tint_full_c, -50.0, 1000.0},
        {"exit_speed_ratio", &c.exit_speed_ratio, 0.0, 2.0},
        {"exit_speed_max_mps", &c.exit_speed_max_mps, 0.0, 500.0},
        {"rise_mps2", &c.rise_mps2, 0.0, 50.0},
        {"drag_per_s", &c.drag_per_s, 0.0, 50.0},
        {"sigma_per_m", &c.sigma_per_m, 0.0, 100.0},
        {"g_forward", &c.g_forward, -0.99, 0.99},
        {"light_gain", &c.light_gain, 0.0, 100.0},
        {"light_ambient_min", &c.light_ambient_min, 0.0, 4.0},
        {"light_sun_iso", &c.light_sun_iso, 0.0, 1.0},
        {"soft_m", &c.soft_m, 0.01, 10.0},
        {"exit_spread_deg", &c.exit_spread_deg, 0.0, 90.0},
        {"fade_in_s", &c.fade_in_s, 0.0, 10.0},
        {"collision_bounce", &c.collision_bounce, 0.0, 1.0},
        {"collision_friction", &c.collision_friction, 0.0, 1.0},
        {"burst_particles", &c.burst_particles, 0.0, 1e4},
        {"burst_size_m", &c.burst_size_m, 0.0, 100.0},
        {"burst_opacity", &c.burst_opacity, 0.0, 1.0},
        {"zone_half_width", &c.zone_half_width, 0.0, 1.0},
        {"unknown_surface_factor", &c.unknown_surface_factor, 0.0, 1.0},
        {"puff_mass_per_opacity", &c.puff_mass_per_opacity, 1e-06, 1000000.0},
        {"buoyancy_decay_s", &c.buoyancy_decay_s, 0.05, 60},
        {"curl_amplitude_mps", &c.curl_amplitude_mps, 0, 50},
        {"curl_scale_m", &c.curl_scale_m, 0.05, 200},
        {"curl_time_s", &c.curl_time_s, 0.05, 120},
        {"curl_base_turbulence", &c.curl_base_turbulence, 0, 1},
        {"fade_out_s", &c.fade_out_s, 0, 60},
        {"collision_radius_fraction", &c.collision_radius_fraction, 0.01, 1},
        {"collision_radius_max_m", &c.collision_radius_max_m, 0.01, 10},
        {"max_puff_speed_mps", &c.max_puff_speed_mps, 1, 500},
        {"cabin_margin_m", &c.cabin_margin_m, 0, 2},
        {"trail_spacing_m", &c.trail_spacing_m, 0.05, 10},
        {"trail_max_samples", &c.trail_max_samples, 8, 4096},
        {"trail_max_cars", &c.trail_max_cars, 1, 256},
        {"collider_max_cars", &c.collider_max_cars, 1, 256},
        {"hull_directions", &c.hull_directions, 12, 512},
        {"sdf_cell_m", &c.sdf_cell_m, 0.05, 10},
        {"sdf_cells_x", &c.sdf_cells_x, 4, 512},
        {"sdf_cells_y", &c.sdf_cells_y, 4, 512},
        {"sdf_cells_z", &c.sdf_cells_z, 4, 512},
        {"sdf_rebuild_interval_s", &c.sdf_rebuild_interval_s, 0.05, 60},
        {"sdf_probe_radius_fraction", &c.sdf_probe_radius_fraction, 0.1, 2},
        {"sdf_max_distance_m", &c.sdf_max_distance_m, 0.1, 100},
        {"sdf_ground_tolerance_m", &c.sdf_ground_tolerance_m, 0.01, 5},
        {"grid_cells_x", &c.grid_cells_x, 4, 256},
        {"grid_cells_y", &c.grid_cells_y, 4, 256},
        {"grid_cells_z", &c.grid_cells_z, 4, 256},
        {"grid_cell_min_m", &c.grid_cell_min_m, 0.02, 5},
        {"grid_cell_max_m", &c.grid_cell_max_m, 0.02, 20},
        {"grid_cell_cap_m", &c.grid_cell_cap_m, 0.02, 20},
        {"grid_lod_distance_m", &c.grid_lod_distance_m, 1, 1000},
        {"grid_max_grids", &c.grid_max_grids, 1, 64},
        {"grid_sigma_fraction", &c.grid_sigma_fraction, 0.05, 2},
        {"grid_density_full", &c.grid_density_full, 1e-09, 1000000000.0},
        {"grid_kernel_max_radius_cells", &c.grid_kernel_max_radius_cells, 1, 6},
        {"grid_edge_fade_cells", &c.grid_edge_fade_cells, 0, 8},
        {"grid_noise_scale", &c.grid_noise_scale, 0.01, 4},
        {"grid_noise_strength", &c.grid_noise_strength, 0, 0.95},
        {"grid_noise_wind", &c.grid_noise_wind, 0, 4},
        {"grid_noise_rise_per_s", &c.grid_noise_rise_per_s, 0, 2},
        {"grid_detail_scale", &c.grid_detail_scale, 0.02, 8},
        {"grid_wisp_strength", &c.grid_wisp_strength, 0, 1},
        {"light_multi_scatter", &c.light_multi_scatter, 0, 1},
        {"sdf_probes_per_step", &c.sdf_probes_per_step, 1, 1e7},
        {"grid_raymarch_steps_near", &c.grid_raymarch_steps_near, 4, 128},
        {"grid_raymarch_steps_far", &c.grid_raymarch_steps_far, 4, 128},
        {"grid_raymarch_far_distance_m", &c.grid_raymarch_far_distance_m, 1, 500},
        {"grid_shadow_steps", &c.grid_shadow_steps, 1, 32},
        {"grid_shadow_distance_m", &c.grid_shadow_distance_m, 0.1, 50},
    };
    static const char* const kOther[] = {"format",   "_comment",  "sources", "base_rgb",  "hot_rgb",
                                         "zone_offset", "surface_factor", "cabin"};
    for (auto it = doc->begin(); it != doc->end(); ++it) {
        bool known = false;
        for (const NumField& f : nums) known = known || it.key() == f.key;
        for (const char* k : kOther) known = known || it.key() == k;
        if (!known) { fail(err, "tyre_smoke: unknown key \"" + it.key() + "\""); return std::nullopt; }
    }
    const auto sources = doc->find("sources");
    if (sources == doc->end() || !sources->is_object()) { fail(err, "tyre_smoke: \"sources\" (object) is required"); return std::nullopt; }
    for (const NumField& f : nums) {
        if (!detail::get_number(*doc, f.key, *f.out) || !std::isfinite(*f.out)) {
            fail(err, std::string("tyre_smoke: \"") + f.key + "\" (number) is required");
            return std::nullopt;
        }
        if (*f.out < f.lo || *f.out > f.hi) {
            fail(err, std::string("tyre_smoke: \"") + f.key + "\" is out of range");
            return std::nullopt;
        }
        std::string tag;
        if (!detail::get_string(*sources, f.key, tag) || !source_tag_ok(tag)) {
            fail(err, std::string("tyre_smoke: \"sources\" needs a [C]/[D]/[AS] entry for \"") + f.key + "\"");
            return std::nullopt;
        }
    }
    for (auto it = sources->begin(); it != sources->end(); ++it) {
        bool known = false;
        for (const NumField& f : nums) known = known || it.key() == f.key;
        if (!known && it.key() != "base_rgb" && it.key() != "hot_rgb" && it.key() != "zone_offset" &&
            it.key() != "surface_factor" && it.key() != "cabin") {
            fail(err, "tyre_smoke: \"sources\" names unknown key \"" + it.key() + "\"");
            return std::nullopt;
        }
    }
    std::string why;
    if (!read_triple(*doc, "base_rgb", c.base_rgb, 0.0, 1.0, why) || !read_triple(*doc, "hot_rgb", c.hot_rgb, 0.0, 1.0, why) ||
        !read_triple(*doc, "zone_offset", c.zone_offset, -1.0, 1.0, why)) {
        fail(err, "tyre_smoke: " + why);
        return std::nullopt;
    }
    if (!(c.slip_power_full_w > c.slip_power_start_w) || !(c.slip_fraction_full > c.slip_fraction_start) || !(c.tread_full_c > c.tread_start_c) ||
        !(c.tint_full_c > c.tint_start_c) || !(c.wet_full > c.wet_start)) {
        fail(err, "tyre_smoke: every ramp needs full > start");
        return std::nullopt;
    }
    if (c.grid_cell_max_m < c.grid_cell_min_m) { fail(err, "tyre_smoke: grid_cell_max_m must be >= grid_cell_min_m"); return std::nullopt; }
    if (c.opacity_max < c.opacity_min) { fail(err, "tyre_smoke: opacity_max must be >= opacity_min"); return std::nullopt; }
    for (const char* k : {"base_rgb", "hot_rgb", "zone_offset", "surface_factor", "cabin"}) {
        std::string tag;
        if (!detail::get_string(*sources, k, tag) || !source_tag_ok(tag)) {
            fail(err, std::string("tyre_smoke: \"sources\" needs a [C]/[D]/[AS] entry for \"") + k + "\"");
            return std::nullopt;
        }
    }
    const auto sf = doc->find("surface_factor");
    if (sf == doc->end() || !sf->is_object() || sf->empty()) { fail(err, "tyre_smoke: \"surface_factor\" (object) is required"); return std::nullopt; }
    for (auto it = sf->begin(); it != sf->end(); ++it) {
        if (!it->is_number() || !std::isfinite(it->get<double>()) || it->get<double>() < 0.0 || it->get<double>() > 1.0) {
            fail(err, "tyre_smoke: surface_factor \"" + it.key() + "\" must be a number in 0..1");
            return std::nullopt;
        }
        c.surface_factor[it.key()] = it->get<double>();
    }
    const auto cab = doc->find("cabin");
    if (cab == doc->end() || !cab->is_object()) { fail(err, "tyre_smoke: \"cabin\" (object) is required"); return std::nullopt; }
    for (auto it = cab->begin(); it != cab->end(); ++it)
        if (it.key() != "default" && it.key() != "models") { fail(err, "tyre_smoke: cabin: unknown key \"" + it.key() + "\""); return std::nullopt; }
    const auto def = cab->find("default");
    if (def == cab->end() || !read_cabin(*def, c.default_cabin, why)) {
        fail(err, "tyre_smoke: " + (def == cab->end() ? std::string("cabin.default is required") : why));
        return std::nullopt;
    }
    const auto models = cab->find("models");
    if (models != cab->end()) {
        if (!models->is_object()) { fail(err, "tyre_smoke: cabin.models must be an object"); return std::nullopt; }
        for (auto it = models->begin(); it != models->end(); ++it) {
            TyreSmokeCabin m;
            if (!read_cabin(*it, m, why)) { fail(err, "tyre_smoke: cabin.models." + it.key() + ": " + why); return std::nullopt; }
            c.cabin_by_model[it.key()] = m;
        }
    }
    return c;
}

std::optional<TyreSmokeConfig> load_tyre_smoke_config(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) { fail(err, path + ": cannot read"); return std::nullopt; }
    auto c = parse_tyre_smoke_config(*text, err);
    if (!c && err) *err = path + ": " + *err;
    return c;
}

int tyre_smoke_pool(const TyreSmokeConfig& cfg) {
    return std::max(1, static_cast<int>(std::ceil(cfg.max_rate_per_s * cfg.lifetime_s)));
}

std::vector<TyreSmokeShare> allocate_tyre_smoke_budget(const TyreSmokeConfig& cfg, const std::vector<TyreSmokeCar>& cars) {
    std::vector<TyreSmokeShare> out(cars.size());
    const double pool = tyre_smoke_pool(cfg);
    double left = cfg.scene_particle_budget;
    auto boost = [&](double r) { return r >= 1.0 ? 1.0 : std::min(cfg.far_size_boost_max, 1.0 / std::sqrt(std::max(r, 1e-6))); };
    // The player first: never thinned by traffic.
    for (std::size_t i = 0; i < cars.size(); ++i) {
        if (!cars[i].player) continue;
        const double full = pool * std::max(cars[i].emitters, 1);
        const double r = std::min(1.0, left / full);
        out[i] = {std::max(r, 0.0), boost(r)};
        left -= out[i].ratio_cap * full;
    }
    left = std::max(left, 0.0);
    // The others: water-filling by weight, each capped at its full pool.
    std::vector<std::size_t> open;
    std::vector<double> w(cars.size(), 0.0);
    for (std::size_t i = 0; i < cars.size(); ++i) {
        if (cars[i].player) continue;
        out[i] = {0.0, boost(0.0)};
        if (!cars[i].visible) continue;
        const double d = cars[i].distance_m / cfg.far_ref_distance_m;
        w[i] = 1.0 / (1.0 + d * d);
        open.push_back(i);
    }
    while (!open.empty() && left > 1e-9) {
        double wsum = 0.0;
        for (const std::size_t i : open) wsum += w[i] * pool * std::max(cars[i].emitters, 1);
        const double unit = left / wsum; // ratio per unit weight
        std::vector<std::size_t> next;
        bool capped = false;
        for (const std::size_t i : open) {
            const double full = pool * std::max(cars[i].emitters, 1);
            const double want = out[i].ratio_cap + unit * w[i];
            if (want >= 1.0) {
                left -= (1.0 - out[i].ratio_cap) * full;
                out[i].ratio_cap = 1.0;
                capped = true;
            } else {
                next.push_back(i);
            }
        }
        if (!capped) {
            for (const std::size_t i : open) {
                const double full = pool * std::max(cars[i].emitters, 1);
                const double add = unit * w[i];
                out[i].ratio_cap += add;
                left -= add * full;
            }
            break;
        }
        open = next;
    }
    for (std::size_t i = 0; i < cars.size(); ++i)
        if (!cars[i].player) out[i].size_boost = boost(out[i].ratio_cap);
    return out;
}

double tyre_smoke_target(const TyreSmokeInput& in, const TyreSmokeConfig& cfg) {
    if (!in.valid || !(in.load_n >= cfg.min_load_n)) return 0.0;
    const double slide = ramp(finite_or(in.slip_fraction, 0.0), cfg.slip_fraction_start, cfg.slip_fraction_full);
    const double sliding = ramp(finite_or(in.slip_power_w, 0.0), cfg.slip_power_start_w, cfg.slip_power_full_w) * slide;
    if (sliding <= 0.0) return 0.0;
    double hot = 0.0;
    const double flash = cfg.flash_c_per_kw * 0.001 * finite_or(in.slip_power_w, 0.0) * slide;
    for (const double t : in.zone_c) hot += ramp(finite_or(t, -1e9) + flash, cfg.tread_start_c, cfg.tread_full_c);
    hot /= 3.0;
    const auto it = cfg.surface_factor.find(in.surface);
    const double surface = it != cfg.surface_factor.end() ? it->second : cfg.unknown_surface_factor;
    const double dry = 1.0 - ramp(clamp01(finite_or(in.wetness, 0.0)), cfg.wet_start, cfg.wet_full);
    return clamp01(sliding * hot * surface * dry);
}

void TyreSmokeWheel::reset() {
    intensity_ = 0.0;
    prev_burst_ = false;
}

TyreSmokeOutput TyreSmokeWheel::update(const TyreSmokeInput& in, const TyreSmokeConfig& cfg, const TyreSmokeShare& share, double dt_s) {
    TyreSmokeOutput o;
    const double target = tyre_smoke_target(in, cfg);
    const double tau = target > intensity_ ? cfg.attack_s : cfg.release_s;
    const double dt = std::isfinite(dt_s) ? std::max(dt_s, 0.0) : 0.0;
    const double k = tau <= 0.0 ? 1.0 : 1.0 - std::exp(-dt / tau);
    intensity_ = clamp01(intensity_ + (target - intensity_) * k);
    if (intensity_ < 1e-4 && target <= 0.0) intensity_ = 0.0;
    o.intensity = intensity_;

    const double cap_rate = static_cast<double>(tyre_smoke_pool(cfg)) / cfg.lifetime_s;
    o.rate_per_s = std::min(cfg.max_rate_per_s * intensity_ * clamp01(share.ratio_cap), cap_rate);
    o.amount_ratio = clamp01(o.rate_per_s / cap_rate);

    double hottest = -1e9, w_sum = 0.0;
    double hot_z[3];
    const double slide = ramp(finite_or(in.slip_fraction, 0.0), cfg.slip_fraction_start, cfg.slip_fraction_full);
    const double flash = cfg.flash_c_per_kw * 0.001 * finite_or(in.slip_power_w, 0.0) * slide;
    for (int z = 0; z < 3; ++z) {
        const double t_eff = finite_or(in.zone_c[z], -1e9) + flash;
        hottest = std::max(hottest, t_eff);
        hot_z[z] = ramp(t_eff, cfg.tread_start_c, cfg.tread_full_c);
        w_sum += hot_z[z];
    }
    o.hottest_c = hottest;
    if (intensity_ > 0.0 && w_sum > 0.0) {
        double centre = 0.0;
        for (int z = 0; z < 3; ++z) {
            o.zone_weight[z] = hot_z[z] / w_sum;
            centre += o.zone_weight[z] * cfg.zone_offset[static_cast<std::size_t>(z)];
        }
        double var = 0.0;
        for (int z = 0; z < 3; ++z) {
            const double d = cfg.zone_offset[static_cast<std::size_t>(z)] - centre;
            var += o.zone_weight[z] * d * d;
        }
        o.lateral_centre = centre;
        o.lateral_half = std::sqrt(var) + cfg.zone_half_width;
    }
    o.opacity = cfg.opacity_min + (cfg.opacity_max - cfg.opacity_min) * intensity_;
    o.size_scale = (cfg.size_min_scale + (1.0 - cfg.size_min_scale) * intensity_) * std::max(share.size_boost, 1.0);
    const double tint = ramp(hottest, cfg.tint_start_c, cfg.tint_full_c);
    for (int i = 0; i < 3; ++i) {
        const auto s = static_cast<std::size_t>(i);
        o.rgb[i] = cfg.base_rgb[s] + (cfg.hot_rgb[s] - cfg.base_rgb[s]) * tint;
    }
    o.exit_speed_mps = std::min(std::abs(finite_or(in.ground_speed_mps, 0.0)) * cfg.exit_speed_ratio, cfg.exit_speed_max_mps);

    if (in.valid && in.burst && !prev_burst_) {
        o.puff = true;
        o.puff_particles = cfg.burst_particles;
        o.puff_size_m = cfg.burst_size_m;
        o.puff_opacity = cfg.burst_opacity;
    }
    prev_burst_ = in.valid && in.burst;
    return o;
}

double tyre_smoke_slip_fraction(double slip_ratio, double slip_angle_rad) {
    const double k = finite_or(slip_ratio, 0.0);
    const double a = std::clamp(finite_or(slip_angle_rad, 0.0), -1.4, 1.4); // tan(1.4) = 5.8: a sideways wheel saturates any ramp
    const double t = std::tan(a);
    return std::sqrt(k * k + t * t);
}

TyreSmokeInput tyre_smoke_input(const TelemetryWheel& w, double wetness) {
    TyreSmokeInput in;
    in.wetness = wetness;
    // The wear model's own sliding power and temperatures; deliberately NOT wear_rate_applied / _visual / the multipliers.
    if (!w.surface_c.present) return in;
    in.valid = true;
    in.slip_power_w = w.slip_power_w.present ? w.slip_power_w.value : 0.0;
    in.slip_fraction = tyre_smoke_slip_fraction(w.slip_ratio.present ? w.slip_ratio.value : 0.0,
                                                (w.slip_angle_deg.present ? w.slip_angle_deg.value : 0.0) * 0.017453292519943295);
    in.ground_speed_mps = w.ground_speed_mps.present ? w.ground_speed_mps.value : 0.0;
    in.load_n = w.load_n.present ? w.load_n.value : 0.0;
    in.burst = w.burst.present && w.burst.value > 0.5;
    in.surface = w.surface;
    in.has_zones = w.surface_zone_c[0].present && w.surface_zone_c[1].present && w.surface_zone_c[2].present;
    for (int z = 0; z < 3; ++z) in.zone_c[z] = in.has_zones ? w.surface_zone_c[z].value : w.surface_c.value;
    return in;
}

std::vector<TyreSmokeInput> tyre_smoke_inputs(const FrameSnapshot& snap, const TelemetryStatic& vehicle, double wetness) {
    std::vector<TyreSmokeInput> out(snap.wheels.size());
    for (std::size_t i = 0; i < snap.wheels.size(); ++i) {
        TyreSmokeInput& in = out[i];
        in.wetness = wetness;
        if (i >= snap.tyres.size() || !snap.tyres[i].valid) continue;
        const ps::vehicle::TyreSnapshot& ty = snap.tyres[i];
        const WheelSnapshot& w = snap.wheels[i];
        in.valid = true;
        in.slip_power_w = ty.slip_power_w;
        in.slip_fraction = tyre_smoke_slip_fraction(w.state.slip_ratio, w.state.slip_angle);
        in.ground_speed_mps = w.telemetry.vx_contact;
        in.load_n = w.state.load;
        in.burst = ty.burst;
        if (w.state.surface != ps::kInvalidSurfaceId && static_cast<std::size_t>(w.state.surface) < vehicle.surface_names.size())
            in.surface = vehicle.surface_names[w.state.surface];
        in.has_zones = ty.surface_zone_count == 3;
        for (int z = 0; z < 3; ++z) in.zone_c[z] = in.has_zones ? ty.surface_zone_c[z] : ty.surface_c;
    }
    return out;
}

const TyreSmokeCabin& tyre_smoke_cabin(const TyreSmokeConfig& cfg, const std::string& model_id) {
    const auto it = cfg.cabin_by_model.find(model_id);
    return it != cfg.cabin_by_model.end() ? it->second : cfg.default_cabin;
}

TyreSmokeBox cabin_volume(const double lo[3], const double hi[3], const TyreSmokeCabin& c) {
    const double from[3] = {c.x_from, c.y_from, c.z_from};
    const double to[3] = {c.x_to, c.y_to, c.z_to};
    TyreSmokeBox b;
    for (int i = 0; i < 3; ++i) {
        const double span = hi[i] - lo[i];
        const double a = lo[i] + span * from[i];
        const double z = lo[i] + span * to[i];
        b.centre[i] = 0.5 * (a + z);
        b.half[i] = 0.5 * std::max(z - a, 0.0);
    }
    return b;
}

} // namespace rg
