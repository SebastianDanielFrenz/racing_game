#include "rg/road_tiers.h"

#include "json_util.h"

#include <cmath>
#include <set>
#include <stdexcept>
#include <vector>

namespace rg {

namespace {

bool fail(std::string* err, const std::string& msg) {
    if (err) *err = msg;
    return false;
}

bool only_keys(const detail::json& o, std::initializer_list<const char*> allowed, const std::string& where,
               std::string* err) {
    for (auto it = o.begin(); it != o.end(); ++it) {
        bool known = false;
        for (const char* key : allowed) known = known || it.key() == key;
        if (!known) return fail(err, where + ": unknown key \"" + it.key() + "\"");
    }
    return true;
}

// An integer tier 0 .. kRoadTierCount-1 from a JSON number.
bool get_tier(const detail::json& o, const char* key, const std::string& where, int* out, std::string* err) {
    double v = 0;
    if (!detail::get_number(o, key, v) || !std::isfinite(v) || v != std::floor(v) || v < 0 || v >= kRoadTierCount)
        return fail(err, where + ": \"" + key + "\" must be an integer 0.." + std::to_string(kRoadTierCount - 1));
    *out = static_cast<int>(v);
    return true;
}

} // namespace

std::optional<RoadTiersConfig> load_road_tiers_config(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) { fail(err, path + ": cannot read"); return std::nullopt; }
    const auto doc = detail::parse_json(*text);
    if (!doc || !doc->is_object()) { fail(err, path + ": not a JSON object"); return std::nullopt; }
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.road_tiers/1") {
        fail(err, path + ": format must be \"rg.road_tiers/1\"");
        return std::nullopt;
    }
    if (!only_keys(*doc, {"format", "_comment", "tiers", "rules", "default_tier"}, path, err)) return std::nullopt;

    RoadTiersConfig cfg;

    const auto tiers = doc->find("tiers");
    if (tiers == doc->end() || !tiers->is_array() || tiers->size() != kRoadTierCount) {
        fail(err, path + ": \"tiers\" must be an array of exactly " + std::to_string(kRoadTierCount) + " entries");
        return std::nullopt;
    }
    std::array<bool, kRoadTierCount> seen{};
    std::set<std::string> surfaces;
    for (std::size_t i = 0; i < tiers->size(); ++i) {
        const detail::json& t = (*tiers)[i];
        const std::string where = path + ": tiers[" + std::to_string(i) + "]";
        if (!t.is_object()) { fail(err, where + " is not an object"); return std::nullopt; }
        if (!only_keys(t, {"tier", "physics_surface"}, where, err)) return std::nullopt;
        int tier = 0;
        if (!get_tier(t, "tier", where, &tier, err)) return std::nullopt;
        if (seen[static_cast<std::size_t>(tier)]) { fail(err, where + ": tier " + std::to_string(tier) + " listed twice"); return std::nullopt; }
        seen[static_cast<std::size_t>(tier)] = true;
        std::string name;
        if (!detail::get_string(t, "physics_surface", name) || name.empty()) {
            fail(err, where + ": \"physics_surface\" (non-empty string) is required");
            return std::nullopt;
        }
        if (!surfaces.insert(name).second) { fail(err, where + ": physics_surface \"" + name + "\" used by two tiers"); return std::nullopt; }
        cfg.surface[static_cast<std::size_t>(tier)] = name;
    }

    const auto rules = doc->find("rules");
    if (rules == doc->end() || !rules->is_array()) {
        fail(err, path + ": \"rules\" (array) is required");
        return std::nullopt;
    }
    for (std::size_t i = 0; i < rules->size(); ++i) {
        const detail::json& r = (*rules)[i];
        const std::string where = path + ": rules[" + std::to_string(i) + "]";
        if (!r.is_object()) { fail(err, where + " is not an object"); return std::nullopt; }
        if (!only_keys(r, {"tier", "highways", "require_motorroad_yes", "exclude_motorroad_yes"}, where, err)) return std::nullopt;
        g2m::RoadTierRule rule;
        int tier = 0;
        if (!get_tier(r, "tier", where, &tier, err)) return std::nullopt;
        rule.tier = static_cast<std::uint8_t>(tier);
        const auto hw = r.find("highways");
        if (hw == r.end() || !hw->is_array()) { fail(err, where + ": \"highways\" (array of strings) is required"); return std::nullopt; }
        for (const auto& h : *hw) {
            if (!h.is_string() || h.get<std::string>().empty()) {
                fail(err, where + ": \"highways\" entries must be non-empty strings");
                return std::nullopt;
            }
            rule.highways.push_back(h.get<std::string>());
        }
        for (const char* key : {"require_motorroad_yes", "exclude_motorroad_yes"}) {
            if (!r.contains(key)) continue;
            bool value = false;
            if (!detail::get_bool(r, key, value)) { fail(err, where + ": \"" + key + "\" must be a boolean"); return std::nullopt; }
            (std::string(key) == "require_motorroad_yes" ? rule.require_motorroad_yes : rule.exclude_motorroad_yes) = value;
        }
        if (rule.require_motorroad_yes && rule.exclude_motorroad_yes) {
            fail(err, where + ": require_motorroad_yes and exclude_motorroad_yes together can never match");
            return std::nullopt;
        }
        if (rule.highways.empty() && !rule.require_motorroad_yes) {
            fail(err, where + ": an empty \"highways\" list is only allowed together with require_motorroad_yes");
            return std::nullopt;
        }
        cfg.map.rules.push_back(std::move(rule));
    }

    int default_tier = 0;
    if (!get_tier(*doc, "default_tier", path, &default_tier, err)) return std::nullopt;
    cfg.map.default_tier = static_cast<std::uint8_t>(default_tier);
    return cfg;
}

RoadTierSurfaceIds resolve_road_tier_surfaces(const ps::io::SurfaceTable& table, const RoadTiersConfig& cfg) {
    RoadTierSurfaceIds ids{};
    for (int t = 0; t < kRoadTierCount; ++t) {
        const std::string& name = cfg.surface[static_cast<std::size_t>(t)];
        const ps::SurfaceId id = table.id_for(name);
        if (id == ps::kInvalidSurfaceId)
            throw std::invalid_argument("road tiers: tier T" + std::to_string(t + 1) + " physics_surface '" + name +
                                        "' is not in the surface table");
        if (id >= 255)
            throw std::invalid_argument("road tiers: tier T" + std::to_string(t + 1) + " physics_surface '" + name +
                                        "' has surface id " + std::to_string(id) + " (must be < 255)");
        ids[static_cast<std::size_t>(t)] = id;
    }
    return ids;
}

g2m::RoadValueLut make_road_tier_lut(const RoadTierSurfaceIds& ids, ps::SurfaceId off_road, ps::SurfaceId unpaved) {
    std::array<std::uint16_t, kRoadTierCount> paved{};
    for (std::size_t t = 0; t < paved.size(); ++t) paved[t] = static_cast<std::uint16_t>(ids[t]);
    return g2m::RoadValueLut::by_tier(static_cast<std::uint16_t>(off_road), static_cast<std::uint16_t>(unpaved), paved);
}

void apply_road_tiers_to_class_table(g2m::classes::SurfaceIdTable& table, const RoadTierSurfaceIds& ids) {
    table.tiers = true;
    for (std::size_t t = 0; t < table.by_tier.size(); ++t)
        table.by_tier[t] = static_cast<std::uint16_t>(ids[t < ids.size() ? t : ids.size() - 1]);
}

double surface_snow_mm(const ps::environment::EnvironmentSnapshot* snapshot, ps::SurfaceId id) {
    if (snapshot == nullptr || !snapshot->has_surfaces) return 0.0;
    if (id == ps::kInvalidSurfaceId || static_cast<std::int32_t>(id) >= snapshot->surface_count) return 0.0;
    const double v = snapshot->surfaces[id].snow_mm;
    return std::isfinite(v) ? v : 0.0;
}

double surface_water_mm(const ps::environment::EnvironmentSnapshot* snapshot, ps::SurfaceId id) {
    if (snapshot == nullptr || !snapshot->has_surfaces) return 0.0;
    if (id == ps::kInvalidSurfaceId || static_cast<std::int32_t>(id) >= snapshot->surface_count) return 0.0;
    const double v = snapshot->surfaces[id].water_mm;
    return std::isfinite(v) ? v : 0.0;
}

std::array<double, kRoadTierCount> road_tier_snow_mm(const ps::environment::EnvironmentSnapshot* snapshot,
                                                     const RoadTierSurfaceIds& ids) {
    std::array<double, kRoadTierCount> out{};
    for (std::size_t t = 0; t < out.size(); ++t) out[t] = surface_snow_mm(snapshot, ids[t]);
    return out;
}

std::array<double, kRoadTierCount> road_tier_water_mm(const ps::environment::EnvironmentSnapshot* snapshot,
                                                      const RoadTierSurfaceIds& ids) {
    std::array<double, kRoadTierCount> out{};
    for (std::size_t t = 0; t < out.size(); ++t) out[t] = surface_water_mm(snapshot, ids[t]);
    return out;
}

std::array<double, kRoadTierCount> road_tier_snow_cover(const std::array<double, kRoadTierCount>& snow_mm,
                                                        const WetLookConfig& cfg) {
    std::array<double, kRoadTierCount> out{};
    for (std::size_t t = 0; t < out.size(); ++t) out[t] = snow_cover(snow_mm[t], cfg);
    return out;
}

} // namespace rg
