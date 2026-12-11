#include "rg/drive_power.h"

#include "json_util.h"

#include <cmath>

namespace rg {

bool load_drive_power_settings(const std::string& path, DrivePowerSettings& out, std::string* error) {
    const auto fail = [&](const std::string& m) {
        if (error) *error = "drive power: " + m;
        return false;
    };
    const auto text = detail::read_text_file(path);
    if (!text) return fail("cannot read " + path);
    const auto doc = detail::parse_json(*text);
    if (!doc || !doc->is_object()) return fail(path + " is not valid JSON");
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.hud_power/1") return fail("format must be rg.hud_power/1");
    const auto it = doc->find("filter_tau_s");
    if (it == doc->end() || !it->is_number()) return fail("filter_tau_s missing");
    const double tau = it->get<double>();
    if (!std::isfinite(tau) || tau < 0.0 || tau > 5.0) return fail("filter_tau_s must be in [0, 5]");
    out.filter_tau_s = tau;
    return true;
}

bool DrivePowerFilter::update(double engine_out_j, double electric_out_j, double sim_time_s) {
    const double e = engine_out_j + electric_out_j;
    if (!have_) {
        have_ = true;
        e_prev_ = e;
        t_prev_ = sim_time_s;
        return false;
    }
    const double dt = sim_time_s - t_prev_;
    if (!(dt > 0.0)) {
        if (dt < 0.0) { e_prev_ = e; t_prev_ = sim_time_s; } // time went back (reset): re-baseline
        return false;
    }
    mean_w_ = (e - e_prev_) / dt;
    const double a = tau_s_ > 0.0 ? 1.0 - std::exp(-dt / tau_s_) : 1.0;
    filtered_w_ += a * (mean_w_ - filtered_w_);
    e_prev_ = e;
    t_prev_ = sim_time_s;
    return true;
}

} // namespace rg
