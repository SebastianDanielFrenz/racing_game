#include "rg/engine_soak.h"

#include "json_util.h"

#include <cmath>

namespace rg {

bool load_engine_soak_settings(const std::string& path, EngineSoakSettings& out, std::string* error) {
    const auto fail = [&](const std::string& m) {
        if (error) *error = "engine soak: " + m;
        return false;
    };
    const auto text = detail::read_text_file(path);
    if (!text) return fail("cannot read " + path);
    const auto doc = detail::parse_json(*text);
    if (!doc || !doc->is_object()) return fail(path + " is not valid JSON");
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.engine_soak/1") return fail("format must be rg.engine_soak/1");
    const auto it = doc->find("cheat_follow_band_k");
    if (it == doc->end() || !it->is_number()) return fail("cheat_follow_band_k missing");
    const double band = it->get<double>();
    if (!std::isfinite(band) || band < 0.0 || band > 50.0) return fail("cheat_follow_band_k must be in [0, 50]");
    out.cheat_follow_band_k = band;
    return true;
}

double follow_air_change(double lump_c, double old_air_c, double new_air_c, double band_k) noexcept {
    if (std::fabs(lump_c - old_air_c) <= band_k) return lump_c + (new_air_c - old_air_c);
    return lump_c;
}

} // namespace rg
