#include "rg/soil_bearing.h"

#include "json_util.h"

#include <algorithm>

namespace rg {

using detail::json;

ps::machine::SoilBearing SoilBearingTable::at(ps::machine::SoilTexture texture, double wetness, double compaction) const noexcept {
    ps::machine::SoilBearing out;
    if (!loaded) return out;
    const auto& pair = sets[static_cast<std::size_t>(texture)];
    const double t = mix_t(wetness);
    auto mix = [&](double a, double b) { return a + (b - a) * t; };
    out.valid = true;
    const double cc = compaction < 0.0 ? 0.0 : (compaction > 1.0 ? 1.0 : compaction);
    const double stiff_firm = 1.0 + compaction_stiffening * cc, stiff_wet = 1.0 + compaction_stiffening_wet * cc;
    out.kc = mix(pair[0].kc * stiff_firm, pair[1].kc * stiff_wet);
    out.kphi = mix(pair[0].kphi * stiff_firm, pair[1].kphi * stiff_wet);
    out.n = mix(pair[0].n, pair[1].n);
    out.cohesion_pa = mix(pair[0].cohesion_pa, pair[1].cohesion_pa);
    out.phi_rad = mix(pair[0].phi_deg, pair[1].phi_deg) * 0.017453292519943295;
    out.shear_k_m = slip_stiffness_k_m;
    return out;
}

namespace {
bool fail(std::string* error, const std::string& m) {
    if (error) *error = m;
    return false;
}
bool num(const json& o, const char* key, double& out) {
    const auto it = o.find(key);
    if (it == o.end() || !it->is_number()) return false;
    out = it->get<double>();
    return true;
}
bool read_set(const json& o, SoilBearingSet& s) {
    return o.is_object() && num(o, "kc", s.kc) && num(o, "kphi", s.kphi) && num(o, "n", s.n) && num(o, "cohesion_pa", s.cohesion_pa) && num(o, "phi_deg", s.phi_deg);
}
} // namespace

bool load_soil_bearing_config(const std::string& path, SoilBearingConfig& out, std::string* error) {
    const auto text = detail::read_text_file(path);
    if (!text) return fail(error, "soil bearing: cannot read " + path);
    const auto doc = detail::parse_json(*text);
    if (!doc || !doc->is_object()) return fail(error, "soil bearing: " + path + " is not valid JSON");
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.soil_bearing/1") return fail(error, "soil bearing: format must be rg.soil_bearing/1");
    SoilBearingConfig c;
    if (!num(*doc, "firm_wetness", c.table.firm_wetness) || !num(*doc, "wet_wetness", c.table.wet_wetness) || !(c.table.wet_wetness > c.table.firm_wetness))
        return fail(error, "soil bearing: firm_wetness/wet_wetness missing or not increasing");
    num(*doc, "slip_stiffness_k_m", c.table.slip_stiffness_k_m);
    if (!num(*doc, "compaction_stiffening", c.table.compaction_stiffening) || c.table.compaction_stiffening < 0.0) return fail(error, "soil bearing: compaction_stiffening missing or negative");
    if (!num(*doc, "compaction_stiffening_wet", c.table.compaction_stiffening_wet) || c.table.compaction_stiffening_wet < 0.0) return fail(error, "soil bearing: compaction_stiffening_wet missing or negative");
    const auto tx = doc->find("textures");
    if (tx == doc->end() || !tx->is_object()) return fail(error, "soil bearing: textures missing");
    const char* names[3] = {"fine", "medium", "coarse"}; // ps::machine::SoilTexture: Fine 0, Medium 1, Coarse 2
    for (int i = 0; i < 3; ++i) {
        const auto g = tx->find(names[i]);
        if (g == tx->end() || !g->is_object() || !g->contains("firm") || !g->contains("wet")) return fail(error, std::string("soil bearing: texture '") + names[i] + "' needs firm and wet");
        if (!read_set((*g)["firm"], c.table.sets[i][0]) || !read_set((*g)["wet"], c.table.sets[i][1]))
            return fail(error, std::string("soil bearing: texture '") + names[i] + "' has a missing or non-numeric parameter");
    }
    const auto sf = doc->find("surfaces");
    if (sf == doc->end() || !sf->is_object()) return fail(error, "soil bearing: surfaces missing");
    for (auto it = sf->begin(); it != sf->end(); ++it) {
        std::string tex;
        double fc = 0.0;
        if (!it->is_object() || !detail::get_string(*it, "texture", tex) || !num(*it, "theta_fc", fc) || !(fc > 0.0))
            return fail(error, "soil bearing: surface '" + it.key() + "' needs texture and theta_fc > 0");
        SoilSurfaceClass cls;
        cls.soft = true;
        cls.theta_fc = fc;
        if (!num(*it, "compaction", cls.compaction) || cls.compaction < 0.0 || cls.compaction > 1.0) return fail(error, "soil bearing: surface '" + it.key() + "' needs compaction in [0, 1]");
        if (tex == "fine") cls.texture = ps::machine::SoilTexture::Fine;
        else if (tex == "medium") cls.texture = ps::machine::SoilTexture::Medium;
        else if (tex == "coarse") cls.texture = ps::machine::SoilTexture::Coarse;
        else return fail(error, "soil bearing: surface '" + it.key() + "' has unknown texture '" + tex + "'");
        c.surfaces.emplace(it.key(), cls);
    }
    c.table.loaded = true;
    out = std::move(c);
    return true;
}

RoadSoilSource::RoadSoilSource(const ps::IRigidBackend& backend, SoilBearingTable table, std::vector<SoilSurfaceClass> by_surface, std::vector<ps::BodyId> excluded)
    : backend_(backend), table_(table), by_surface_(std::move(by_surface)), excluded_(std::move(excluded)),
      moisture_(new std::atomic<double>[std::max<std::size_t>(by_surface_.size(), 1)]) {
    for (std::size_t i = 0; i < by_surface_.size(); ++i) moisture_[i].store(by_surface_[i].theta_fc, std::memory_order_relaxed); // start at field capacity (wetness 1)
}

void RoadSoilSource::set_moisture(ps::SurfaceId id, double theta) noexcept {
    if (static_cast<std::size_t>(id) < by_surface_.size()) moisture_[id].store(theta, std::memory_order_relaxed);
}

ps::machine::SoilBearing RoadSoilSource::bearing_for(ps::SurfaceId id, double wetness) const noexcept {
    if (static_cast<std::size_t>(id) >= by_surface_.size() || !by_surface_[id].soft) return {};
    return table_.at(by_surface_[id].texture, wetness, by_surface_[id].compaction);
}

ps::machine::SoilBearing RoadSoilSource::bearing(ps::real x, ps::real y) const noexcept {
    if (!table_.loaded) return {};
    // The ground under (x, y): a small sphere cast down from just above the player's chassis height, ignoring the chassis and the bodies wheels ignore.
    ps::Pose start;
    start.position = ps::Vec3{x, y, ref_z_.load(std::memory_order_relaxed) + 1.5};
    const ps::ShapeCastHit hit = backend_.shape_cast_excluding(ps::ShapeDesc{ps::SphereShape{0.05}}, start, ps::Vec3{0.0, 0.0, -1.0}, 8.0, excluded_, true);
    if (!hit.hit || hit.surface == ps::kInvalidSurfaceId || static_cast<std::size_t>(hit.surface) >= by_surface_.size()) return {};
    const SoilSurfaceClass& cls = by_surface_[hit.surface];
    if (!cls.soft) return {};
    return table_.at(cls.texture, moisture_[hit.surface].load(std::memory_order_relaxed) / cls.theta_fc, cls.compaction);
}

} // namespace rg
