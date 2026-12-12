// rg/world_config.cpp — see world_config.h for the public contract.
//
// Deliberately exception-free throughout (unlike physics_sim's own io
// loaders, e.g. core/src/io/vehicle_io.cpp's "catch (const
// nlohmann::json::parse_error& e) { ...e.what()... }" pattern): vault
// TOOL-019 documents that under the Windows clang-cl "asan" preset, a
// function that catches an exception by reference/value and then touches it
// (e.g. e.what()) reads garbage off the ASan-instrumented stack and crashes.
// A unit test that deliberately feeds this loader malformed JSON (one of the
// required "each error path" tests) would hit exactly that crash if this
// file used the same catch-and-.what() pattern. Instead: nlohmann::json is
// parsed with allow_exceptions=false + is_discarded(), and every field is
// checked with .contains()/.is_*() before any .get<T>() call - no throw, no
// catch, anywhere in this file.
#include "rg/world_config.h"
#include "rg/world_service_client.h"

#include "g2m/core/geo/utm.h"
#include "g2m/layer/layer_id.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>

namespace rg {

namespace {

namespace fs = std::filesystem;
using json = nlohmann::json;

// RG_G2M_HOME's default, when unset (R2.1 coordinator update, 2026-09-26 -
// supersedes the earlier fixed S:\claude_code\geo2map_cache\home-r1
// default): a repo-relative, gitignored copy of the source store at
// "<repo root>/cache/g2m/home-r1" (the external geo2map_cache directory
// stays untouched and read-only; see .gitignore's "cache/" entry and
// racing_game/CLAUDE.md's layout section for how that copy is populated).
// "Repo root" is the same nearest-ancestor-with-CMakeLists.txt search
// find_repo_root() below already does for surface_map/palette resolution -
// computed once per load_world_config() call and threaded through to
// expand_placeholders(). Only RG_G2M_HOME and RG_G2M_CACHE (below) get a
// default; every other "${NAME}" placeholder is an error if the environment
// variable is not set.
constexpr const char* kDefaultRgG2mHomeRelative = "cache/g2m/home-r1";

// RG_G2M_CACHE's default, when unset: the shared geo2map store folder next to
// the repo, "<repo root>/../geo2map_cache" - the layout every dev machine uses
// (tools/setup_dev_env.ps1 and README.md describe it). The rhein_main world
// configs name their stores as "${RG_G2M_CACHE}/<store>", so no config holds a
// machine-specific absolute path.
constexpr const char* kDefaultRgG2mCacheRelative = "../geo2map_cache";

// RG_G2M_DERIVED (checked directly, not a "${NAME}" placeholder): when set,
// overrides derived_store.dir entirely (used as-is, no further expansion)
// after the normal "${RG_G2M_HOME}/derived" expansion below - a cheap escape
// hatch for a test/CI run wanting the derived store somewhere other than
// alongside RG_G2M_HOME, independent of the default-relocation above.
constexpr const char* kDerivedStoreOverrideEnvVar = "RG_G2M_DERIVED";

bool fail(std::string* err, const std::string& path, const std::string& message) {
    if (err != nullptr) {
        *err = path + ": " + message;
    }
    return false;
}

// Portable environment-variable read. Avoids std::getenv directly: the
// Windows UCRT headers mark it deprecated in favour of _dupenv_s, and
// rg_warnings builds with /WX (-Werror), which turns that deprecation
// warning into a hard build failure under both clang-cl and cl. _dupenv_s
// heap-allocates its own copy, which is freed immediately after copying it
// into the returned std::string.
std::optional<std::string> safe_getenv(const std::string& name) {
#ifdef _WIN32
    char* buf = nullptr;
    std::size_t len = 0;
    if (_dupenv_s(&buf, &len, name.c_str()) != 0 || buf == nullptr) {
        return std::nullopt;
    }
    std::string value(buf);
    std::free(buf);
    return value;
#else
    const char* value = std::getenv(name.c_str());
    return value != nullptr ? std::optional<std::string>(value) : std::nullopt;
#endif
}

// Resolves `path` to an absolute path without throwing (weakly_canonical's
// error_code overload never throws; on any error this just falls back to
// the plain absolute path, uncanonicalised).
fs::path to_absolute(const std::string& path) {
    std::error_code ec;
    fs::path p(path);
    if (!p.is_absolute()) {
        fs::path cwd = fs::current_path(ec);
        if (!ec) {
            p = cwd / p;
        }
    }
    ec.clear();
    fs::path canon = fs::weakly_canonical(p, ec);
    return ec ? p : canon;
}

// Nearest ancestor of `dir` containing a CMakeLists.txt file, or nullopt if
// none is found before reaching the filesystem root (see world_config.h's
// doc comment for why this, and not e.g. ".git", is the chosen marker: a
// config file always lives inside a CMake-based repo checkout on this
// project, and both racing_game and geo2map_engine (and physics_sim) each
// have exactly one top-level CMakeLists.txt).
std::optional<fs::path> find_repo_root(fs::path dir) {
    std::error_code ec;
    while (true) {
        std::error_code exists_ec;
        if (fs::exists(dir / "CMakeLists.txt", exists_ec) && !exists_ec) {
            return dir;
        }
        fs::path parent = dir.parent_path();
        if (parent.empty() || parent == dir) {
            return std::nullopt;
        }
        dir = parent;
    }
}

// Expands every "${NAME}" placeholder in `in`. Returns nullopt (with *err
// set) on an unterminated placeholder, an unknown/unset variable other than
// RG_G2M_HOME/RG_G2M_CACHE, or (those two, env var unset) no repo_root to
// build their default from.
std::optional<std::string> expand_placeholders(const std::string& in, const std::string& path,
                                               const std::optional<fs::path>& repo_root, std::string* err) {
    std::string out;
    out.reserve(in.size());
    std::size_t i = 0;
    while (i < in.size()) {
        if (in[i] == '$' && i + 1 < in.size() && in[i + 1] == '{') {
            const std::size_t close = in.find('}', i + 2);
            if (close == std::string::npos) {
                fail(err, path, "unterminated \"${\" placeholder in \"" + in + "\"");
                return std::nullopt;
            }
            const std::string name = in.substr(i + 2, close - (i + 2));
            if (name.empty()) {
                fail(err, path, "empty \"${}\" placeholder in \"" + in + "\"");
                return std::nullopt;
            }
            std::string value;
            const char* default_relative = name == "RG_G2M_HOME"    ? kDefaultRgG2mHomeRelative
                                           : name == "RG_G2M_CACHE" ? kDefaultRgG2mCacheRelative
                                                                    : nullptr;
            if (default_relative != nullptr) {
                std::optional<std::string> env = safe_getenv(name);
                if (env.has_value()) {
                    value = *env;
                } else if (repo_root.has_value()) {
                    value = (*repo_root / fs::path(default_relative)).lexically_normal().string();
                } else {
                    fail(err, path,
                         name + " is not set and no repo root (nearest ancestor with a CMakeLists.txt) "
                                "was found to build its default (\"" +
                             std::string(default_relative) + "\") from");
                    return std::nullopt;
                }
            } else {
                std::optional<std::string> env = safe_getenv(name);
                if (!env.has_value()) {
                    fail(err, path, "unknown placeholder \"${" + name + "}\" (environment variable not set)");
                    return std::nullopt;
                }
                value = *env;
            }
            out += value;
            i = close + 1;
        } else {
            out += in[i];
            ++i;
        }
    }
    return out;
}

// --- Small typed-field helpers. Every one fails (returns false, sets *err)
// rather than throwing if the key is missing or the wrong JSON type.

bool require_object(const json& j, const std::string& path, const std::string& what, std::string* err) {
    if (!j.is_object()) {
        fail(err, path, what + " must be a JSON object");
        return false;
    }
    return true;
}

bool get_string(const json& obj, const char* key, const std::string& path, const std::string& what,
                std::string* out, std::string* err) {
    if (!obj.contains(key)) {
        fail(err, path, what + ": missing required field \"" + key + "\"");
        return false;
    }
    const json& v = obj.at(key);
    if (!v.is_string()) {
        fail(err, path, what + ": field \"" + key + "\" must be a string");
        return false;
    }
    *out = v.get<std::string>();
    return true;
}

bool get_bool(const json& obj, const char* key, const std::string& path, const std::string& what,
              bool* out, std::string* err) {
    if (!obj.contains(key)) {
        fail(err, path, what + ": missing required field \"" + key + "\"");
        return false;
    }
    const json& v = obj.at(key);
    if (!v.is_boolean()) {
        fail(err, path, what + ": field \"" + key + "\" must be a bool");
        return false;
    }
    *out = v.get<bool>();
    return true;
}

bool get_number(const json& obj, const char* key, const std::string& path, const std::string& what,
                double* out, std::string* err) {
    if (!obj.contains(key)) {
        fail(err, path, what + ": missing required field \"" + key + "\"");
        return false;
    }
    const json& v = obj.at(key);
    if (!v.is_number()) {
        fail(err, path, what + ": field \"" + key + "\" must be a number");
        return false;
    }
    *out = v.get<double>();
    return true;
}

bool get_int(const json& obj, const char* key, const std::string& path, const std::string& what,
             int* out, std::string* err) {
    if (!obj.contains(key)) {
        fail(err, path, what + ": missing required field \"" + key + "\"");
        return false;
    }
    const json& v = obj.at(key);
    if (!v.is_number_integer()) {
        fail(err, path, what + ": field \"" + key + "\" must be an integer");
        return false;
    }
    *out = v.get<int>();
    return true;
}

// Like get_int, but rejects a negative value (nlohmann::json's own
// is_number_unsigned() would reject a literal "1" typed as a signed integer
// in some builds, so this checks the signed value's sign instead - same
// pattern this file already uses elsewhere for range checks after parsing).
bool get_uint32(const json& obj, const char* key, const std::string& path, const std::string& what,
                 std::uint32_t* out, std::string* err) {
    int signed_value = 0;
    if (!get_int(obj, key, path, what, &signed_value, err)) {
        return false;
    }
    if (signed_value < 0) {
        fail(err, path, what + ": field \"" + key + "\" must not be negative (got " +
                            std::to_string(signed_value) + ")");
        return false;
    }
    *out = static_cast<std::uint32_t>(signed_value);
    return true;
}

} // namespace

std::optional<WorldConfig> load_world_config(const std::string& path, std::string* err) {
    if (err != nullptr) {
        err->clear();
    }

    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) {
        fail(err, path, "cannot open file");
        return std::nullopt;
    }
    std::ostringstream contents_stream;
    contents_stream << file.rdbuf();
    const std::string text = contents_stream.str();

    json root = json::parse(text, /*cb=*/nullptr, /*allow_exceptions=*/false);
    if (root.is_discarded()) {
        fail(err, path, "malformed JSON");
        return std::nullopt;
    }
    if (!require_object(root, path, "top level", err)) {
        return std::nullopt;
    }

    std::string format;
    if (!get_string(root, "format", path, "top level", &format, err)) {
        return std::nullopt;
    }
    if (format != "rg.world/1") {
        fail(err, path, "unsupported \"format\" (expected \"rg.world/1\", got \"" + format + "\")");
        return std::nullopt;
    }

    WorldConfig cfg;
    cfg.format = format;

    // Repo root (nearest ancestor of the CONFIG FILE with a CMakeLists.txt):
    // computed once, used both for RG_G2M_HOME's default (below) and for
    // surface_map/palette resolution (bottom of this function). A config
    // file with no repo root above it can still load successfully as long as
    // it never actually needs one - RG_G2M_HOME set explicitly and both
    // surface_map/palette already absolute - so this is looked up eagerly
    // but only turned into an error at the point something actually needs it
    // (expand_placeholders / the surface_map+palette block).
    const fs::path config_file_abs = to_absolute(path);
    const std::optional<fs::path> repo_root = find_repo_root(config_file_abs.parent_path());

    if (!get_string(root, "region", path, "top level", &cfg.region, err)) {
        return std::nullopt;
    }
    if (cfg.region.empty()) {
        fail(err, path, "\"region\" must not be empty");
        return std::nullopt;
    }

    // --- session_origin_utm ---
    if (!root.contains("session_origin_utm")) {
        fail(err, path, "missing required field \"session_origin_utm\"");
        return std::nullopt;
    }
    const json& origin = root.at("session_origin_utm");
    if (!require_object(origin, path, "\"session_origin_utm\"", err)) {
        return std::nullopt;
    }
    if (!get_int(origin, "zone", path, "\"session_origin_utm\"", &cfg.session_origin_utm.zone, err)) {
        return std::nullopt;
    }
    // Real use of geo2map_engine, not just a link-smoke reference: the same
    // 1..60 range g2m::geo::UtmZone::valid() enforces (hemisphere is not
    // part of this schema - session_origin_utm is always northern-hemisphere
    // on this project's home region, PLAN.md 15.1).
    if (!g2m::geo::UtmZone{cfg.session_origin_utm.zone}.valid()) {
        fail(err, path, "\"session_origin_utm.zone\" out of range (must be 1..60, got " +
                            std::to_string(cfg.session_origin_utm.zone) + ")");
        return std::nullopt;
    }
    if (!get_number(origin, "e0", path, "\"session_origin_utm\"", &cfg.session_origin_utm.e0, err)) {
        return std::nullopt;
    }
    if (!get_number(origin, "n0", path, "\"session_origin_utm\"", &cfg.session_origin_utm.n0, err)) {
        return std::nullopt;
    }

    // --- source_store ---
    if (!root.contains("source_store")) {
        fail(err, path, "missing required field \"source_store\"");
        return std::nullopt;
    }
    const json& source_store = root.at("source_store");
    if (!require_object(source_store, path, "\"source_store\"", err)) {
        return std::nullopt;
    }
    std::string source_dir_raw;
    if (!get_string(source_store, "dir", path, "\"source_store\"", &source_dir_raw, err)) {
        return std::nullopt;
    }
    auto source_dir_expanded = expand_placeholders(source_dir_raw, path, repo_root, err);
    if (!source_dir_expanded.has_value()) {
        return std::nullopt;
    }
    cfg.source_store.dir = *source_dir_expanded;
    if (!get_string(source_store, "scope", path, "\"source_store\"", &cfg.source_store.scope, err)) {
        return std::nullopt;
    }
    if (!get_bool(source_store, "read_only", path, "\"source_store\"", &cfg.source_store.read_only, err)) {
        return std::nullopt;
    }

    if (source_store.contains("elevation_layer")) {
        if (!get_string(source_store, "elevation_layer", path, "source_store", &cfg.source_store.elevation_layer, err))
            return std::nullopt;
        const auto& layer = cfg.source_store.elevation_layer;
        if (!layer.starts_with(g2m::kSrcElevPrefix) || !g2m::is_valid_layer_name(layer) ||
            layer.substr(g2m::kSrcElevPrefix.size()).find('.') != std::string::npos) {
            fail(err, path, "source_store.elevation_layer must name g2m.src.elev.<source>");
            return std::nullopt;
        }
    }

    // --- derived_store ---
    if (!root.contains("derived_store")) {
        fail(err, path, "missing required field \"derived_store\"");
        return std::nullopt;
    }
    const json& derived_store = root.at("derived_store");
    if (!require_object(derived_store, path, "\"derived_store\"", err)) {
        return std::nullopt;
    }
    std::string derived_dir_raw;
    if (!get_string(derived_store, "dir", path, "\"derived_store\"", &derived_dir_raw, err)) {
        return std::nullopt;
    }
    auto derived_dir_expanded = expand_placeholders(derived_dir_raw, path, repo_root, err);
    if (!derived_dir_expanded.has_value()) {
        return std::nullopt;
    }
    cfg.derived_store.dir = *derived_dir_expanded;
    // RG_G2M_DERIVED: a cheap, direct (non-"${NAME}") override of the whole
    // derived_store.dir value, used as-is (no further expansion) - see
    // kDerivedStoreOverrideEnvVar's doc comment above.
    if (std::optional<std::string> derived_override = safe_getenv(kDerivedStoreOverrideEnvVar);
        derived_override.has_value() && !derived_override->empty()) {
        cfg.derived_store.dir = *derived_override;
    }
    if (!get_string(derived_store, "name", path, "\"derived_store\"", &cfg.derived_store.name, err)) {
        return std::nullopt;
    }
    if (derived_store.contains("min_start_coverage")) {
        if (!get_number(derived_store, "min_start_coverage", path, "\"derived_store\"", &cfg.derived_store.min_start_coverage, err))
            return std::nullopt;
        if (!(cfg.derived_store.min_start_coverage >= 0.0 && cfg.derived_store.min_start_coverage <= 1.0)) {
            fail(err, path, "derived_store.min_start_coverage must be in [0, 1]");
            return std::nullopt;
        }
    }

    // --- spawn ---
    if (!root.contains("spawn")) {
        fail(err, path, "missing required field \"spawn\"");
        return std::nullopt;
    }
    const json& spawn = root.at("spawn");
    if (!require_object(spawn, path, "\"spawn\"", err)) {
        return std::nullopt;
    }
    if (spawn.contains("latitude") || spawn.contains("longitude")) {
        double latitude=0,longitude=0;
        if (spawn.contains("e") || spawn.contains("n")) {
            fail(err,path,"spawn must use latitude/longitude or e/n, not both");return std::nullopt;
        }
        if (!get_number(spawn,"latitude",path,"\"spawn\"",&latitude,err) ||
            !get_number(spawn,"longitude",path,"\"spawn\"",&longitude,err)) return std::nullopt;
        if(latitude<0 || latitude>=84 || longitude< -180 || longitude>180) {
            fail(err,path,"spawn latitude must be in [0,84), longitude in [-180,180] for this northern UTM world");return std::nullopt;
        }
        const auto position=g2m::geo::Utm{}.forward({cfg.session_origin_utm.zone},latitude,longitude);
        cfg.spawn.e=position.easting;cfg.spawn.n=position.northing;
    } else {
        if (!get_number(spawn,"e",path,"\"spawn\"",&cfg.spawn.e,err) ||
            !get_number(spawn,"n",path,"\"spawn\"",&cfg.spawn.n,err)) return std::nullopt;
    }
    if (!get_number(spawn, "yaw_deg", path, "\"spawn\"", &cfg.spawn.yaw_deg, err)) {
        return std::nullopt;
    }

    // --- lod (optional; absent -> WorldConfig::Lod's own default) ---
    if (root.contains("lod")) {
        const json& lod = root.at("lod");
        if (!require_object(lod, path, "\"lod\"", err)) {
            return std::nullopt;
        }
        if (lod.contains("max_distance_m")) {
            if (!get_number(lod, "max_distance_m", path, "\"lod\"", &cfg.lod.max_distance_m, err)) {
                return std::nullopt;
            }
            if (cfg.lod.max_distance_m <= 0.0) {
                fail(err, path, "\"lod.max_distance_m\" must be > 0 (got " +
                                    std::to_string(cfg.lod.max_distance_m) + ")");
                return std::nullopt;
            }
        }
    }

    // --- view_stream (optional; absent -> WorldConfig::ViewStream's own defaults) ---
    if (root.contains("view_stream")) {
        const json& vs = root.at("view_stream");
        if (!require_object(vs, path, "\"view_stream\"", err)) return std::nullopt;
        if (vs.contains("build_threads")) {
            if (!get_uint32(vs, "build_threads", path, "\"view_stream\"", &cfg.view_stream.build_threads, err)) {
                return std::nullopt;
            }
            if (cfg.view_stream.build_threads < 1 || cfg.view_stream.build_threads > 64) {
                fail(err, path, "\"view_stream.build_threads\" must be 1..64 (got " +
                                    std::to_string(cfg.view_stream.build_threads) + ")");
                return std::nullopt;
            }
        }
        if (vs.contains("road_threads")) {
            if (!get_uint32(vs, "road_threads", path, "\"view_stream\"", &cfg.view_stream.road_threads, err)) {
                return std::nullopt;
            }
            if (cfg.view_stream.road_threads < 1 || cfg.view_stream.road_threads > 8) {
                fail(err, path, "\"view_stream.road_threads\" must be 1..8 (got " +
                                    std::to_string(cfg.view_stream.road_threads) + ")");
                return std::nullopt;
            }
        }
        if (vs.contains("drone_lead") &&
            !get_bool(vs, "drone_lead", path, "\"view_stream\"", &cfg.view_stream.drone_lead, err)) {
            return std::nullopt;
        }
        if (vs.contains("road_lod")) {
            const json& rl = vs.at("road_lod");
            const std::string what = "\"view_stream.road_lod\"";
            if (!require_object(rl, path, what, err)) return std::nullopt;
            for (auto it = rl.begin(); it != rl.end(); ++it) {
                if (it.key() != "file" && it.key() != "step_distance_m" && it.key() != "hysteresis_m") {
                    fail(err, path, what + ": unknown key \"" + it.key() + "\"");
                    return std::nullopt;
                }
            }
            std::string file_raw;
            if (!get_string(rl, "file", path, what, &file_raw, err)) return std::nullopt;
            if (file_raw.empty()) {
                fail(err, path, what + ": \"file\" must not be empty");
                return std::nullopt;
            }
            fs::path file_path(file_raw);
            if (!file_path.is_absolute()) {
                if (!repo_root.has_value()) {
                    fail(err, path, "cannot resolve repo-root-relative " + what + ".file: no CMakeLists.txt found in any ancestor of \"" +
                                        config_file_abs.parent_path().string() + "\"");
                    return std::nullopt;
                }
                file_path = *repo_root / file_path;
            }
            cfg.view_stream.road_lod_file = file_path.lexically_normal().string();
            if (!rl.contains("step_distance_m") || !rl.at("step_distance_m").is_array() || rl.at("step_distance_m").empty()) {
                fail(err, path, what + ": \"step_distance_m\" must be a non-empty array of numbers");
                return std::nullopt;
            }
            double previous = 0.0;
            for (const json& d : rl.at("step_distance_m")) {
                if (!d.is_number() || !std::isfinite(d.get<double>()) || d.get<double>() <= previous) {
                    fail(err, path, what + ": \"step_distance_m\" must be finite, > 0 and strictly ascending");
                    return std::nullopt;
                }
                previous = d.get<double>();
                cfg.view_stream.road_lod_step_distance_m.push_back(previous);
            }
            if (rl.contains("hysteresis_m")) {
                if (!get_number(rl, "hysteresis_m", path, what, &cfg.view_stream.road_lod_hysteresis_m, err)) return std::nullopt;
                if (!std::isfinite(cfg.view_stream.road_lod_hysteresis_m) || cfg.view_stream.road_lod_hysteresis_m < 0.0 ||
                    cfg.view_stream.road_lod_hysteresis_m > 2000.0) {
                    fail(err, path, what + ": \"hysteresis_m\" must be 0..2000");
                    return std::nullopt;
                }
            }
        }
    }

    // --- render_classes (optional; "osm" default, "served" or "none") ---
    if (root.contains("render_classes")) {
        std::string mode;
        if (!get_string(root, "render_classes", path, "top level", &mode, err)) {
            return std::nullopt;
        }
        if (mode == "served") {
            cfg.render_classes_served = true;
        } else if (mode == "none") {
            cfg.render_classes_none = true;
        } else if (mode != "osm") {
            fail(err, path, "\"render_classes\" must be \"osm\", \"served\" or \"none\" (got \"" + mode + "\")");
            return std::nullopt;
        }
    }

    // --- fields (optional boolean): g2m.fields.geom in the release (fields plan F1) ---
    if (root.contains("fields") && !get_bool(root, "fields", path, "top level", &cfg.fields_served, err)) {
        return std::nullopt;
    }

    // --- rail (optional boolean) ---
    if (root.contains("rail") && !get_bool(root, "rail", path, "top level", &cfg.rail_served, err)) {
        return std::nullopt;
    }
    if (cfg.rail_served) {
        // The look and collision numbers (rg.rail/1): "rail_config" relative to this file, default rail.json beside it.
        std::string rail_file = "rail.json";
        if (root.contains("rail_config")) {
            if (!root.at("rail_config").is_string()) {
                fail(err, path, "\"rail_config\" must be a string");
                return std::nullopt;
            }
            rail_file = root.at("rail_config").get<std::string>();
        }
        const fs::path rail_path = fs::path(rail_file).is_absolute() ? fs::path(rail_file) : to_absolute(path).parent_path() / rail_file;
        cfg.rail_config_path = rail_path.lexically_normal().string();
    }

    if(root.contains("road_visuals")) {
        const auto& visual=root.at("road_visuals");
        if(!require_object(visual,path,"road_visuals",err))return std::nullopt;
        if(visual.contains("verge_drop_m")&&!get_number(visual,"verge_drop_m",path,"road_visuals",&cfg.road_verge_drop_m,err))return std::nullopt;
        if(cfg.road_verge_drop_m<0||cfg.road_verge_drop_m>.15){fail(err,path,"road_visuals.verge_drop_m must be in [0,0.15]");return std::nullopt;}
    }

    if(root.contains("road_carving")) {
        const auto& carving=root.at("road_carving");
        if(!require_object(carving,path,"road_carving",err))return std::nullopt;
        if(carving.contains("unpaved")&&!get_bool(carving,"unpaved",path,"road_carving",&cfg.road_carve_unpaved,err))return std::nullopt;
    }

    if(root.contains("deck_end_fill")) {
        const auto& de=root.at("deck_end_fill");
        if(!require_object(de,path,"deck_end_fill",err))return std::nullopt;
        if(de.contains("enabled")&&!get_bool(de,"enabled",path,"deck_end_fill",&cfg.deck_end_fill_enabled,err))return std::nullopt;
        if(de.contains("fill_start_m")&&!get_number(de,"fill_start_m",path,"deck_end_fill",&cfg.deck_end_fill_start_m,err))return std::nullopt;
        if(de.contains("fill_fade_m")&&!get_number(de,"fill_fade_m",path,"deck_end_fill",&cfg.deck_end_fill_fade_m,err))return std::nullopt;
        if(de.contains("reach_m")&&!get_number(de,"reach_m",path,"deck_end_fill",&cfg.deck_end_fill_reach_m,err))return std::nullopt;
        if(de.contains("forward_cos")&&!get_number(de,"forward_cos",path,"deck_end_fill",&cfg.deck_end_fill_forward_cos,err))return std::nullopt;
        if(de.contains("strip_enabled")&&!get_bool(de,"strip_enabled",path,"deck_end_fill",&cfg.deck_strip_fill_enabled,err))return std::nullopt;
        if(de.contains("strip_margin_m")&&!get_number(de,"strip_margin_m",path,"deck_end_fill",&cfg.deck_strip_margin_m,err))return std::nullopt;
        if(de.contains("clearance_m")&&!get_number(de,"clearance_m",path,"deck_end_fill",&cfg.deck_strip_clearance_m,err))return std::nullopt;
        if(de.contains("shoulder_m")&&!get_number(de,"shoulder_m",path,"deck_end_fill",&cfg.deck_strip_shoulder_m,err))return std::nullopt;
        if(!(cfg.deck_strip_margin_m>=0&&cfg.deck_strip_margin_m<=10)){fail(err,path,"deck_end_fill.strip_margin_m must be in [0,10]");return std::nullopt;}
        if(!(cfg.deck_strip_clearance_m>=0&&cfg.deck_strip_clearance_m<=20)){fail(err,path,"deck_end_fill.clearance_m must be in [0,20]");return std::nullopt;}
        if(!(cfg.deck_strip_shoulder_m>=0&&cfg.deck_strip_shoulder_m<=10)){fail(err,path,"deck_end_fill.shoulder_m must be in [0,10]");return std::nullopt;}
        if(!(cfg.deck_end_fill_start_m>=0&&cfg.deck_end_fill_start_m<=10)){fail(err,path,"deck_end_fill.fill_start_m must be in [0,10]");return std::nullopt;}
        if(!(cfg.deck_end_fill_fade_m>=.1&&cfg.deck_end_fill_fade_m<=10)){fail(err,path,"deck_end_fill.fill_fade_m must be in [0.1,10]");return std::nullopt;}
        if(!(cfg.deck_end_fill_reach_m>=0&&cfg.deck_end_fill_reach_m<=200)){fail(err,path,"deck_end_fill.reach_m must be in [0,200]");return std::nullopt;}
        if(!(cfg.deck_end_fill_forward_cos>=-1&&cfg.deck_end_fill_forward_cos<=1)){fail(err,path,"deck_end_fill.forward_cos must be in [-1,1]");return std::nullopt;}
    }
    if(root.contains("road_separation")) {
        const auto& sep=root.at("road_separation");
        if(!require_object(sep,path,"road_separation",err))return std::nullopt;
        if(sep.contains("clearance_m")&&!get_number(sep,"clearance_m",path,"road_separation",&cfg.road_separation_clearance_m,err))return std::nullopt;
        if(sep.contains("margin_m")&&!get_number(sep,"margin_m",path,"road_separation",&cfg.road_separation_margin_m,err))return std::nullopt;
        if(sep.contains("approach_reach_m")&&!get_number(sep,"approach_reach_m",path,"road_separation",&cfg.road_separation_approach_reach_m,err))return std::nullopt;
        if(!(cfg.road_separation_clearance_m>=.5&&cfg.road_separation_clearance_m<=10)){fail(err,path,"road_separation.clearance_m must be in [0.5,10]");return std::nullopt;}
        if(!(cfg.road_separation_margin_m>=0&&cfg.road_separation_margin_m<=10)){fail(err,path,"road_separation.margin_m must be in [0,10]");return std::nullopt;}
        if(!(cfg.road_separation_approach_reach_m>=0&&cfg.road_separation_approach_reach_m<=500)){fail(err,path,"road_separation.approach_reach_m must be in [0,500]");return std::nullopt;}
    }

    // Optional terrain smoothing is validated before any tile work begins.
    if(root.contains("terrain")) {
        const auto& terrain=root.at("terrain");
        if(!require_object(terrain,path,"\"terrain\"",err)) return std::nullopt;
        if(terrain.contains("source")) {
            std::string source;
            if(!get_string(terrain,"source",path,"\"terrain\"",&source,err)) return std::nullopt;
            if(source=="carved") cfg.terrain_source_carved=true;
            else if(source=="game_carve") cfg.terrain_source_carved=false;
            else {fail(err,path,"\"terrain\".\"source\" must be \"game_carve\" or \"carved\" (got \""+source+"\")");return std::nullopt;}
        }
    }
    if(root.contains("terrain_smoothing")) {
        const auto& smoothing=root.at("terrain_smoothing");
        if(!require_object(smoothing,path,"\"terrain_smoothing\"",err)) return std::nullopt;
        if(smoothing.contains("enabled")&&!get_bool(smoothing,"enabled",path,"\"terrain_smoothing\"",&cfg.terrain_smoothing.enabled,err)) return std::nullopt;
        if(smoothing.contains("radius_m")&&!get_number(smoothing,"radius_m",path,"\"terrain_smoothing\"",&cfg.terrain_smoothing.radius_m,err)) return std::nullopt;
        if(smoothing.contains("strength")&&!get_number(smoothing,"strength",path,"\"terrain_smoothing\"",&cfg.terrain_smoothing.strength,err)) return std::nullopt;
        double passes=cfg.terrain_smoothing.passes;
        if(smoothing.contains("passes")&&!get_number(smoothing,"passes",path,"\"terrain_smoothing\"",&passes,err)) return std::nullopt;
        if(cfg.terrain_smoothing.radius_m<0||cfg.terrain_smoothing.radius_m>8||cfg.terrain_smoothing.strength<0||cfg.terrain_smoothing.strength>1||passes<1||passes>4||passes!=std::floor(passes)) {
            fail(err,path,"terrain_smoothing requires radius_m in [0,8], strength in [0,1], integer passes in [1,4]");return std::nullopt;
        }
        cfg.terrain_smoothing.passes=static_cast<int>(passes);
    }

    // --- physics (optional; absent -> WorldConfig::PhysicsTerrainConfig's
    // own defaults) ---
    if (root.contains("physics")) {
        const json& physics = root.at("physics");
        if (!require_object(physics, path, "\"physics\"", err)) {
            return std::nullopt;
        }
        if (physics.contains("rolling_resistance_model")) {
            if (!get_string(physics, "rolling_resistance_model", path, "\"physics\"", &cfg.physics.rolling_resistance_model, err)) return std::nullopt;
            if (cfg.physics.rolling_resistance_model != "quadratic" && cfg.physics.rolling_resistance_model != "fourth_power") {
                fail(err, path, "physics.rolling_resistance_model must be quadratic or fourth_power");
                return std::nullopt;
            }
        }
        if (physics.contains("engine_map_cache_enabled") &&
            !get_bool(physics, "engine_map_cache_enabled", path, "\"physics\"", &cfg.physics.engine_map_cache_enabled, err)) {
            return std::nullopt;
        }
        if (physics.contains("radius_m")) {
            if (!get_number(physics, "radius_m", path, "\"physics\"", &cfg.physics.radius_m, err)) {
                return std::nullopt;
            }
            if (cfg.physics.radius_m <= 0.0) {
                fail(err, path,
                     "\"physics.radius_m\" must be > 0 (got " + std::to_string(cfg.physics.radius_m) + ")");
                return std::nullopt;
            }
        }
        if (physics.contains("terrain_surface")) {
            if (!get_string(physics, "terrain_surface", path, "\"physics\"", &cfg.physics.terrain_surface, err)) {
                return std::nullopt;
            }
            if (cfg.physics.terrain_surface.empty()) {
                fail(err, path, "\"physics.terrain_surface\" must not be empty");
                return std::nullopt;
            }
        }
        if (physics.contains("max_tile_fills_per_tick")) {
            if (!get_uint32(physics, "max_tile_fills_per_tick", path, "\"physics\"",
                             &cfg.physics.max_tile_fills_per_tick, err)) {
                return std::nullopt;
            }
            if (cfg.physics.max_tile_fills_per_tick < 1) {
                fail(err, path, "\"physics.max_tile_fills_per_tick\" must be >= 1 (got " +
                                    std::to_string(cfg.physics.max_tile_fills_per_tick) + ")");
                return std::nullopt;
            }
        }
        for (const char* field : {"prefetch_margin_tiles", "prefetch_max_tiles"}) {
            auto* value = std::string(field) == "prefetch_margin_tiles"
                ? &cfg.physics.prefetch_margin_tiles : &cfg.physics.prefetch_max_tiles;
            if (physics.contains(field) && !get_uint32(physics, field, path, "physics", value, err))
                return std::nullopt;
        }
        if (cfg.physics.prefetch_margin_tiles > 1 || cfg.physics.prefetch_max_tiles > 1024 ||
            ((cfg.physics.prefetch_margin_tiles == 0) != (cfg.physics.prefetch_max_tiles == 0))) {
            fail(err, path, "physics prefetch requires margin 0/cap 0 (off), or margin 1/cap 1..1024");
            return std::nullopt;
        }
        if (physics.contains("loader_workers")) {
            if (!get_int(physics, "loader_workers", path, "\"physics\"", &cfg.physics.loader_workers, err)) {
                return std::nullopt;
            }
            if (cfg.physics.loader_workers < 1) {
                fail(err, path, "\"physics.loader_workers\" must be >= 1 (got " +
                                    std::to_string(cfg.physics.loader_workers) + ")");
                return std::nullopt;
            }
        }
        for (const char* field : {"lookahead_s", "lookahead_cap_m"}) {
            double* value = std::string(field) == "lookahead_s" ? &cfg.physics.lookahead_s : &cfg.physics.lookahead_cap_m;
            if (physics.contains(field)) {
                if (!get_number(physics, field, path, "\"physics\"", value, err)) return std::nullopt;
                if (!(*value >= 0.0) || *value > 120.0 * (std::string(field) == "lookahead_s" ? 1.0 : 100.0)) {
                    fail(err, path, std::string("\"physics.") + field + "\" must be in [0, " +
                                        (std::string(field) == "lookahead_s" ? "120" : "12000") + "] (got " +
                                        std::to_string(*value) + ")");
                    return std::nullopt;
                }
            }
        }
        // Relocation gate (RACE-3): seconds of travel the gate covers ahead of a relocation that leaves at speed, and
        // how long that speed hint steers the streaming afterwards.
        for (const char* field : {"relocation_gate_s", "relocation_hint_hold_s"}) {
            double* value = std::string(field) == "relocation_gate_s" ? &cfg.physics.relocation_gate_s
                                                                      : &cfg.physics.relocation_hint_hold_s;
            if (physics.contains(field)) {
                if (!get_number(physics, field, path, "\"physics\"", value, err)) return std::nullopt;
                if (!(*value >= 0.0) || *value > 120.0) {
                    fail(err, path, std::string("\"physics.") + field + "\" must be in [0, 120] (got " +
                                        std::to_string(*value) + ")");
                    return std::nullopt;
                }
            }
        }
        if (physics.contains("rank_by_time_to_reach") &&
            !get_bool(physics, "rank_by_time_to_reach", path, "\"physics\"", &cfg.physics.rank_by_time_to_reach,
                      err)) {
            return std::nullopt;
        }
        if (physics.contains("floor_catch")) {
            const json& fc = physics["floor_catch"];
            if (!fc.is_object()) {
                fail(err, path, "\"physics.floor_catch\" must be an object");
                return std::nullopt;
            }
            for (auto it = fc.begin(); it != fc.end(); ++it) {
                const std::string& k = it.key();
                if (k != "enabled" && k != "drop_m" && k != "no_contact_s" && k != "rewind_s" &&
                    k != "stuck_no_contact_s" && k != "stuck_speed_mps") {
                    fail(err, path, "unknown key \"physics.floor_catch." + k + "\"");
                    return std::nullopt;
                }
            }
            if (fc.contains("enabled") && !get_bool(fc, "enabled", path, "\"physics.floor_catch\"", &cfg.physics.floor_catch.enabled, err))
                return std::nullopt;
            struct F { const char* name; double* v; double lo, hi; };
            for (const F& f : {F{"drop_m", &cfg.physics.floor_catch.drop_m, 1.0, 100000.0},
                               F{"no_contact_s", &cfg.physics.floor_catch.no_contact_s, 0.0, 120.0},
                               F{"rewind_s", &cfg.physics.floor_catch.rewind_s, 0.0, 15.0},
                               F{"stuck_no_contact_s", &cfg.physics.floor_catch.stuck_no_contact_s, 0.0, 600.0},
                               F{"stuck_speed_mps", &cfg.physics.floor_catch.stuck_speed_mps, 0.0, 50.0}}) {
                if (!fc.contains(f.name)) continue;
                if (!get_number(fc, f.name, path, "\"physics.floor_catch\"", f.v, err)) return std::nullopt;
                if (!(*f.v >= f.lo) || *f.v > f.hi) {
                    fail(err, path, std::string("\"physics.floor_catch.") + f.name + "\" must be in [" + std::to_string(f.lo) + ", " +
                                        std::to_string(f.hi) + "] (got " + std::to_string(*f.v) + ")");
                    return std::nullopt;
                }
            }
        }
        if (physics.contains("spawn_clearance_m")) {
            if (!get_number(physics, "spawn_clearance_m", path, "\"physics\"", &cfg.physics.spawn_clearance_m,
                            err)) {
                return std::nullopt;
            }
            if (cfg.physics.spawn_clearance_m < 0.0) {
                fail(err, path, "\"physics.spawn_clearance_m\" must be >= 0 (got " +
                                    std::to_string(cfg.physics.spawn_clearance_m) + ")");
                return std::nullopt;
            }
        }
        if (physics.contains("startup_timeout_s")) {
            if (!get_number(physics, "startup_timeout_s", path, "\"physics\"", &cfg.physics.startup_timeout_s,
                            err)) {
                return std::nullopt;
            }
            if (cfg.physics.startup_timeout_s <= 0.0) {
                fail(err, path, "\"physics.startup_timeout_s\" must be > 0 (got " +
                                    std::to_string(cfg.physics.startup_timeout_s) + ")");
                return std::nullopt;
            }
        }
        if (physics.contains("startup_max_s")) {
            if (!get_number(physics, "startup_max_s", path, "\"physics\"", &cfg.physics.startup_max_s, err)) {
                return std::nullopt;
            }
            if (cfg.physics.startup_max_s < 0.0) {
                fail(err, path, "\"physics.startup_max_s\" must be >= 0 (got " +
                                    std::to_string(cfg.physics.startup_max_s) + ")");
                return std::nullopt;
            }
        }
        if (physics.contains("road_surfaces")) {
            const json& road_surfaces = physics.at("road_surfaces");
            if (!require_object(road_surfaces, path, "\"physics.road_surfaces\"", err)) {
                return std::nullopt;
            }
            if (road_surfaces.contains("enabled")) {
                if (!get_bool(road_surfaces, "enabled", path, "\"physics.road_surfaces\"",
                              &cfg.physics.road_surfaces.enabled, err)) {
                    return std::nullopt;
                }
            }
            if (road_surfaces.contains("paved")) {
                if (!get_string(road_surfaces, "paved", path, "\"physics.road_surfaces\"",
                                &cfg.physics.road_surfaces.paved, err)) {
                    return std::nullopt;
                }
                if (cfg.physics.road_surfaces.paved.empty()) {
                    fail(err, path, "\"physics.road_surfaces.paved\" must not be empty");
                    return std::nullopt;
                }
            }
            if (road_surfaces.contains("unpaved")) {
                if (!get_string(road_surfaces, "unpaved", path, "\"physics.road_surfaces\"",
                                &cfg.physics.road_surfaces.unpaved, err)) {
                    return std::nullopt;
                }
                if (cfg.physics.road_surfaces.unpaved.empty()) {
                    fail(err, path, "\"physics.road_surfaces.unpaved\" must not be empty");
                    return std::nullopt;
                }
            }
            if (road_surfaces.contains("off_road")) {
                if (!get_string(road_surfaces, "off_road", path, "\"physics.road_surfaces\"",
                                &cfg.physics.road_surfaces.off_road, err)) {
                    return std::nullopt;
                }
                if (cfg.physics.road_surfaces.off_road.empty()) {
                    fail(err, path, "\"physics.road_surfaces.off_road\" must not be empty");
                    return std::nullopt;
                }
            }
            // Optional road clearing tiers (rg/road_tiers.h): a repo-root-relative rg.road_tiers/1 file. Physics grip with
            // tiers exists in road mode (render_classes "osm") and in the route-stamped class mode ("none", the shipped
            // path: the stamped physics class tile carries the ribbon's tier). "served" class cells come from the server's
            // carve ownership and have no tier channel, so that combination is refused here rather than silently
            // showing tiers the wheels do not feel.
            if (road_surfaces.contains("tiers")) {
                std::string tiers_raw;
                if (!get_string(road_surfaces, "tiers", path, "\"physics.road_surfaces\"", &tiers_raw, err)) {
                    return std::nullopt;
                }
                if (tiers_raw.empty()) {
                    fail(err, path, "\"physics.road_surfaces.tiers\" must not be empty");
                    return std::nullopt;
                }
                if (cfg.render_classes_served && !cfg.render_classes_none) {
                    fail(err, path, "\"physics.road_surfaces.tiers\" needs \"render_classes\": \"osm\" or \"none\" (served class cells have no tier channel)");
                    return std::nullopt;
                }
                if (!cfg.physics.road_surfaces.enabled) {
                    fail(err, path, "\"physics.road_surfaces.tiers\" needs \"physics.road_surfaces.enabled\": true");
                    return std::nullopt;
                }
                fs::path tiers_path(tiers_raw);
                if (!tiers_path.is_absolute()) {
                    if (!repo_root.has_value()) {
                        fail(err, path, "cannot resolve repo-root-relative \"physics.road_surfaces.tiers\": no CMakeLists.txt found in any ancestor of \"" +
                                            config_file_abs.parent_path().string() + "\"");
                        return std::nullopt;
                    }
                    tiers_path = *repo_root / tiers_path;
                }
                cfg.physics.road_surfaces.tiers = tiers_path.lexically_normal().string();
            }
        }
    }

    // --- surface_map / palette: repo-root-relative (see world_config.h) ---
    std::string surface_map_raw;
    if (!get_string(root, "surface_map", path, "top level", &surface_map_raw, err)) {
        return std::nullopt;
    }
    std::string palette_raw;
    if (!get_string(root, "palette", path, "top level", &palette_raw, err)) {
        return std::nullopt;
    }

    fs::path resolved_surface_map(surface_map_raw);
    fs::path resolved_palette(palette_raw);
    if (!resolved_surface_map.is_absolute() || !resolved_palette.is_absolute()) {
        if (!repo_root.has_value()) {
            fail(err, path,
                 "cannot resolve repo-root-relative paths (\"surface_map\"/\"palette\"): "
                 "no CMakeLists.txt found in any ancestor of \"" +
                     config_file_abs.parent_path().string() + "\"");
            return std::nullopt;
        }
        if (!resolved_surface_map.is_absolute()) {
            resolved_surface_map = *repo_root / resolved_surface_map;
        }
        if (!resolved_palette.is_absolute()) {
            resolved_palette = *repo_root / resolved_palette;
        }
    }
    cfg.surface_map = resolved_surface_map.lexically_normal().string();
    cfg.palette = resolved_palette.lexically_normal().string();

    cfg.server_url = world_server_url();
    return cfg;
}


void apply_store_dir_override(WorldConfig& config, const std::string& dir) {
    if (dir.empty()) return;
    config.source_store.dir = dir;
    const std::optional<std::string> derived_env = safe_getenv(kDerivedStoreOverrideEnvVar);
    if (!derived_env.has_value() || derived_env->empty()) {
        std::string d = dir;
        while (d.size() > 1 && (d.back() == '/' || d.back() == 0x5c)) d.pop_back();
        config.derived_store.dir = d + "/baked";
    }
}

} // namespace rg
