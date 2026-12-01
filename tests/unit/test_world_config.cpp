// test_world_config.cpp — rg::load_world_config coverage (PLAN.md R2.0):
// happy path, ${VAR} expansion, the RG_G2M_HOME default-when-unset case, and
// every documented validation error path. Builds fixture JSON with
// nlohmann::json directly (same precedent as physics_sim's own
// test_terrain_golden.cpp, which links nlohmann_json into ps_unit_tests for
// exactly this reason - see tests/unit/CMakeLists.txt) rather than
// hand-editing raw JSON strings, so each error case only touches the one
// field it means to break.
//
// TOOL-019 note (vault, physics_sim): none of these cases use
// `catch (const X&) { ...e.what()... }` - load_world_config itself never
// throws (see world_config.cpp's own top comment), and every assertion below
// checks CHECK(!result.has_value()) plus the returned error STRING, never a
// caught exception's .what().

#include "rg/world_config.h"

#include <nlohmann/json.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

namespace fs = std::filesystem;
using json = nlohmann::json;

// Sets (or, one-argument form, ensures unset) an environment variable for
// the lifetime of this object, restoring whatever was there before on
// destruction - so one test's environment tampering never leaks into
// another. Portable: _putenv_s on Windows (an empty value string removes
// the variable, per its own documented contract), setenv/unsetenv on POSIX.
class ScopedEnvVar {
public:
    ScopedEnvVar(const char* name, const char* value) : name_(name) {
        capture_previous();
        set(value);
    }
    explicit ScopedEnvVar(const char* name) : name_(name) {
        capture_previous();
        clear();
    }
    ScopedEnvVar(const ScopedEnvVar&) = delete;
    ScopedEnvVar& operator=(const ScopedEnvVar&) = delete;
    ~ScopedEnvVar() {
        if (had_prev_) {
            set(prev_value_.c_str());
        } else {
            clear();
        }
    }

private:
    // Portable environment-variable read - see rg::world_config.cpp's own
    // safe_getenv comment: std::getenv is deprecated by the Windows UCRT
    // headers, and rg_warnings builds with /WX, which turns that
    // deprecation warning into a hard build failure under both clang-cl and
    // cl. _dupenv_s heap-allocates its own copy, freed immediately.
    static std::optional<std::string> safe_getenv(const std::string& name) {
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

    void capture_previous() {
        std::optional<std::string> prev = safe_getenv(name_);
        had_prev_ = prev.has_value();
        if (had_prev_) prev_value_ = *prev;
    }
    void set(const char* value) {
#ifdef _WIN32
        _putenv_s(name_.c_str(), value);
#else
        setenv(name_.c_str(), value, 1);
#endif
    }
    void clear() {
#ifdef _WIN32
        _putenv_s(name_.c_str(), "");
#else
        unsetenv(name_.c_str());
#endif
    }
    std::string name_;
    std::string prev_value_;
    bool had_prev_ = false;
};

// Writes text to a fresh temp file and returns its path; the file is
// removed when the returned guard is destroyed. Two distinctly-named
// constructing free functions (not two overloaded constructors) so an
// nlohmann::json argument can never accidentally resolve against a
// std::string parameter (or vice versa) via json's own implicit
// conversions.
class TempFile {
public:
    static TempFile from_json(const json& j) { return TempFile(j.dump(2)); }
    static TempFile from_raw_text(const std::string& raw_text) { return TempFile(raw_text); }

    ~TempFile() {
        std::error_code ec;
        fs::remove(path_, ec);
    }
    TempFile(const TempFile&) = delete;
    TempFile& operator=(const TempFile&) = delete;
    TempFile(TempFile&&) = default;

    [[nodiscard]] std::string path() const { return path_.string(); }

private:
    explicit TempFile(const std::string& text) {
        // Deliberately NOT the OS temp directory (std::filesystem::
        // temp_directory_path()): load_world_config resolves "surface_map"/
        // "palette" against the nearest ancestor CMakeLists.txt
        // (find_repo_root(), world_config.cpp) whenever they are relative,
        // which every fixture built by valid_world_config_json() is - a
        // fixture written outside any repo checkout (the OS temp dir) can
        // therefore never load successfully, no matter what it tests,
        // exactly the bug that made "${RG_G2M_HOME} is expanded"/"defaults
        // when unset" fail with cfg.has_value() == false even once the
        // separate cross-process filename collision below was fixed. Using
        // "<repo root>/out/test_tmp" instead (out/ is .gitignore'd, never
        // committed) means find_repo_root() succeeds immediately at
        // RG_SOURCE_DIR itself, matching how the real committed
        // data/world/world_config.json resolves.
        //
        // ctest_discover_tests registers each TEST_CASE as its own ctest
        // test, invoked as a fresh "rg_unit_tests.exe <test name>" PROCESS -
        // so a per-process atomic counter alone is not unique under
        // `ctest --parallel`: two test processes both starting their own
        // counter at 0 raced on the identical filename
        // "rg_world_config_test_0.json", corrupting each other's JSON
        // mid-read (found via 4 tests flaking under --parallel 8 - only the
        // ones asserting exact parse success/content, not just "failed with
        // a non-empty error string", exposed it). The process id makes the
        // path unique across processes; the counter still disambiguates
        // multiple TempFiles within one process/test.
        static std::atomic<int> counter{0};
#ifdef _WIN32
        const unsigned long pid = ::GetCurrentProcessId();
#else
        const long pid = static_cast<long>(::getpid());
#endif
        const fs::path dir = fs::path(RG_SOURCE_DIR) / "out" / "test_tmp";
        std::error_code mkdir_ec;
        fs::create_directories(dir, mkdir_ec);
        path_ = dir /
                ("rg_world_config_test_" + std::to_string(pid) + "_" +
                 std::to_string(counter.fetch_add(1)) + ".json");
        std::ofstream f(path_, std::ios::binary);
        f << text;
    }
    fs::path path_;
};

// The exact shape of data/world/world_config.json (kept in sync by hand -
// small enough that a drift would be caught by the happy-path test below
// failing against the real committed file).
json valid_world_config_json() {
    json j;
    j["format"] = "rg.world/1";
    j["region"] = "home";
    j["session_origin_utm"] = {{"zone", 32}, {"e0", 464000}, {"n0", 5559000}};
    j["source_store"] = {{"dir", "${RG_G2M_HOME}"}, {"scope", "home-2026-09r1"}, {"read_only", true}};
    j["derived_store"] = {{"dir", "${RG_G2M_HOME}/baked"}, {"name", "tiles"}};
    j["spawn"] = {{"e", 462500.0}, {"n", 5559500.0}, {"yaw_deg", 0}};
    j["surface_map"] = "data/world/landclass_surfaces.json";
    j["palette"] = "data/world/landclass_palette.json";
    return j;
}

} // namespace

TEST_CASE("load_world_config: the real committed data/world/world_config.json parses", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    const std::string path = std::string(RG_SOURCE_DIR) + "/data/world/world_config.json";
    std::string err;
    auto cfg = rg::load_world_config(path, &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->format == "rg.world/1");
    CHECK(cfg->region == "home");
    CHECK(cfg->session_origin_utm.zone == 32);
    CHECK(cfg->session_origin_utm.e0 == 464000.0);
    CHECK(cfg->session_origin_utm.n0 == 5559000.0);
    CHECK(cfg->source_store.scope == "home-2026-09r1");
    CHECK(cfg->source_store.read_only == true);
    // g2m_tiler bake output (always <dir>/tiles.sqlite3).
    CHECK(cfg->derived_store.name == "tiles");
    // Spawn = the b8_trunk preset's point, given as latitude/longitude
    // 50.12359409 / 8.51546541 and converted to UTM 32N by the loader;
    // facing yaw 161.9 deg.
    CHECK(cfg->spawn.e == Catch::Approx(465363.99968).margin(1e-3));
    CHECK(cfg->spawn.n == Catch::Approx(5552485.00039).margin(1e-3));
    CHECK(cfg->spawn.yaw_deg == 161.9);
    // R2.1 LOD-distance measurement sweep's chosen default (see repo
    // CLAUDE.md's measurement table) - the goal's own "visible terrain to
    // 16-20 km" is best met by 20000, and the measured warm build time at
    // that distance (~33 ms) is barely worse than at 6000 (~23 ms).
    CHECK(cfg->lod.max_distance_m == 20000.0);
    CHECK(cfg->derived_store.min_start_coverage == 0.9);
}

TEST_CASE("load_world_config: derived_store.min_start_coverage is optional, read and range-checked", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    std::string err;
    {
        TempFile file = TempFile::from_json(valid_world_config_json());
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->derived_store.min_start_coverage == 0.9);  // default when the key is absent
    }
    {
        json j = valid_world_config_json();
        j["derived_store"]["min_start_coverage"] = 0.5;
        TempFile file = TempFile::from_json(j);
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->derived_store.min_start_coverage == 0.5);
    }
    for (double bad : {-0.1, 1.5}) {
        json j = valid_world_config_json();
        j["derived_store"]["min_start_coverage"] = bad;
        TempFile file = TempFile::from_json(j);
        err.clear();
        CHECK_FALSE(rg::load_world_config(file.path(), &err).has_value());
        CHECK(err.find("min_start_coverage") != std::string::npos);
    }
}

TEST_CASE("load_world_config: ${RG_G2M_HOME} is expanded in dir fields", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    TempFile file = TempFile::from_json(valid_world_config_json());
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(cfg->source_store.dir == "S:/some/test/g2m/home");
    CHECK(cfg->derived_store.dir == "S:/some/test/g2m/home/baked");
}

TEST_CASE("load_world_config: RG_G2M_HOME defaults to <repo root>/cache/g2m/home-r1 when unset", "[world_config]") {
    // R2.1 coordinator update (2026-09-26): the default moved from a fixed
    // S:\claude_code\geo2map_cache\home-r1 path to a repo-relative,
    // gitignored copy. TempFile writes under "<RG_SOURCE_DIR>/out/test_tmp",
    // so find_repo_root() resolves to RG_SOURCE_DIR itself here.
    ScopedEnvVar env("RG_G2M_HOME"); // ensure unset for this test
    ScopedEnvVar derived_env("RG_G2M_DERIVED"); // ensure unset: isolate this test from the override below
    TempFile file = TempFile::from_json(valid_world_config_json());
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    const fs::path expected = (fs::path(std::string(RG_SOURCE_DIR)) / "cache" / "g2m" / "home-r1").lexically_normal();
    CHECK(fs::path(cfg->source_store.dir).lexically_normal() == expected);
    CHECK(fs::path(cfg->derived_store.dir).lexically_normal() == (expected / "baked").lexically_normal());
}

TEST_CASE("load_world_config: RG_G2M_CACHE defaults to <repo root>/../geo2map_cache, env overrides", "[world_config]") {
    ScopedEnvVar derived_env("RG_G2M_DERIVED");
    json j = valid_world_config_json();
    j["source_store"]["dir"] = "${RG_G2M_CACHE}/store-a";
    j["derived_store"]["dir"] = "${RG_G2M_CACHE}/store-a/baked";
    TempFile file = TempFile::from_json(j);
    std::string err;
    {
        ScopedEnvVar env("RG_G2M_CACHE"); // unset
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        const fs::path expected =
            (fs::path(std::string(RG_SOURCE_DIR)) / ".." / "geo2map_cache" / "store-a").lexically_normal();
        CHECK(fs::path(cfg->source_store.dir).lexically_normal() == expected);
        CHECK(fs::path(cfg->derived_store.dir).lexically_normal() == (expected / "baked").lexically_normal());
    }
    {
        ScopedEnvVar env("RG_G2M_CACHE", "D:/data/g2m");
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->source_store.dir == "D:/data/g2m/store-a");
    }
}

TEST_CASE("load_world_config: RG_G2M_DERIVED overrides derived_store.dir entirely", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    ScopedEnvVar derived_env("RG_G2M_DERIVED", "S:/some/other/scratch/derived");
    TempFile file = TempFile::from_json(valid_world_config_json());
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(cfg->source_store.dir == "S:/some/test/g2m/home"); // unaffected
    CHECK(cfg->derived_store.dir == "S:/some/other/scratch/derived");
}

TEST_CASE("load_world_config: empty RG_G2M_DERIVED does not override", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    ScopedEnvVar derived_env("RG_G2M_DERIVED", ""); // set but empty
    TempFile file = TempFile::from_json(valid_world_config_json());
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(cfg->derived_store.dir == "S:/some/test/g2m/home/baked"); // the normal ${RG_G2M_HOME} expansion stands
}

TEST_CASE("load_world_config: surface_map/palette resolve against the config file's own repo root", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "irrelevant-for-this-test");
    const std::string path = std::string(RG_SOURCE_DIR) + "/data/world/world_config.json";
    std::string err;
    auto cfg = rg::load_world_config(path, &err);
    REQUIRE(cfg.has_value());

    const fs::path expected_surface_map =
        fs::path(std::string(RG_SOURCE_DIR)) / "data" / "world" / "landclass_surfaces.json";
    const fs::path expected_palette =
        fs::path(std::string(RG_SOURCE_DIR)) / "data" / "world" / "landclass_palette.json";
    CHECK(fs::path(cfg->surface_map).lexically_normal() == expected_surface_map.lexically_normal());
    CHECK(fs::path(cfg->palette).lexically_normal() == expected_palette.lexically_normal());
    CHECK(fs::path(cfg->surface_map).is_absolute());
}

TEST_CASE("load_world_config: file not found", "[world_config]") {
    std::string err;
    auto cfg = rg::load_world_config(std::string(RG_SOURCE_DIR) + "/data/world/does_not_exist.json", &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: malformed JSON", "[world_config]") {
    TempFile file = TempFile::from_raw_text(std::string("{ this is not valid json"));
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: top level is not an object", "[world_config]") {
    TempFile file = TempFile::from_json(json::array({1, 2, 3}));
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing format", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("format");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: wrong format value", "[world_config]") {
    json j = valid_world_config_json();
    j["format"] = "rg.world/2";
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK(err.find("format") != std::string::npos);
}

TEST_CASE("load_world_config: missing region", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("region");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: empty region", "[world_config]") {
    json j = valid_world_config_json();
    j["region"] = "";
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing session_origin_utm", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("session_origin_utm");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: session_origin_utm is not an object", "[world_config]") {
    json j = valid_world_config_json();
    j["session_origin_utm"] = 32;
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: zone out of range (too high)", "[world_config]") {
    json j = valid_world_config_json();
    j["session_origin_utm"]["zone"] = 61;
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK(err.find("zone") != std::string::npos);
}

TEST_CASE("load_world_config: zone out of range (zero)", "[world_config]") {
    json j = valid_world_config_json();
    j["session_origin_utm"]["zone"] = 0;
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK(err.find("zone") != std::string::npos);
}

TEST_CASE("load_world_config: zone wrong type", "[world_config]") {
    json j = valid_world_config_json();
    j["session_origin_utm"]["zone"] = "32";
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing e0", "[world_config]") {
    json j = valid_world_config_json();
    j["session_origin_utm"].erase("e0");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing source_store", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("source_store");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: source_store missing dir", "[world_config]") {
    json j = valid_world_config_json();
    j["source_store"].erase("dir");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: source_store.read_only wrong type", "[world_config]") {
    json j = valid_world_config_json();
    j["source_store"]["read_only"] = "yes";
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing derived_store", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("derived_store");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing spawn", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("spawn");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: spawn.e wrong type", "[world_config]") {
    json j = valid_world_config_json();
    j["spawn"]["e"] = "not a number";
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing surface_map", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("surface_map");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: missing palette", "[world_config]") {
    json j = valid_world_config_json();
    j.erase("palette");
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: unknown placeholder is an error", "[world_config]") {
    json j = valid_world_config_json();
    j["source_store"]["dir"] = "${RG_DEFINITELY_NOT_A_REAL_ENV_VAR_XYZ}";
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK(err.find("RG_DEFINITELY_NOT_A_REAL_ENV_VAR_XYZ") != std::string::npos);
}

TEST_CASE("load_world_config: unterminated placeholder is an error", "[world_config]") {
    json j = valid_world_config_json();
    j["source_store"]["dir"] = "${RG_G2M_HOME";
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

// --- "view_stream" (RACE-3 lever (a): render build threads and drone lead are config values) ---

TEST_CASE("load_world_config: view_stream absent keeps 4 threads and the drone lead", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    REQUIRE_FALSE(j.contains("view_stream"));
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(cfg->view_stream.build_threads == 4u);
    CHECK(cfg->view_stream.drone_lead);
}

TEST_CASE("load_world_config: view_stream values override the defaults", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["view_stream"] = {{"build_threads", 2}, {"drone_lead", false}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->view_stream.build_threads == 2u);
    CHECK_FALSE(cfg->view_stream.drone_lead);
}

TEST_CASE("load_world_config: view_stream rejects 0 threads, a wrong type and a non-object", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    for (const json& bad : {json{{"build_threads", 0}}, json{{"drone_lead", "yes"}}, json(4)}) {
        json j = valid_world_config_json();
        j["view_stream"] = bad;
        TempFile file = TempFile::from_json(j);
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        CHECK_FALSE(cfg.has_value());
        CHECK_FALSE(err.empty());
    }
}

TEST_CASE("load_world_config: physics relocation gate keys default, override and reject", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    {
        TempFile file = TempFile::from_json(valid_world_config_json());
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->physics.relocation_gate_s == 6.0);
        CHECK(cfg->physics.relocation_hint_hold_s == 20.0);
        CHECK(cfg->physics.rank_by_time_to_reach);
    }
    {
        json j = valid_world_config_json();
        j["physics"]["relocation_gate_s"] = 3.5;
        j["physics"]["relocation_hint_hold_s"] = 0.0;
        j["physics"]["rank_by_time_to_reach"] = false;
        TempFile file = TempFile::from_json(j);
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->physics.relocation_gate_s == 3.5);
        CHECK(cfg->physics.relocation_hint_hold_s == 0.0);
        CHECK_FALSE(cfg->physics.rank_by_time_to_reach);
    }
    for (const auto& [key, value] : {std::pair<const char*, json>{"relocation_gate_s", -1.0},
                                     std::pair<const char*, json>{"relocation_hint_hold_s", 500.0},
                                     std::pair<const char*, json>{"rank_by_time_to_reach", "yes"}}) {
        json j = valid_world_config_json();
        j["physics"][key] = value;
        TempFile file = TempFile::from_json(j);
        std::string err;
        CHECK_FALSE(rg::load_world_config(file.path(), &err).has_value());
        CHECK_FALSE(err.empty());
    }
}

TEST_CASE("load_world_config: view_stream.road_lod is off by default, parses and rejects", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    {
        TempFile file = TempFile::from_json(valid_world_config_json());
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->view_stream.road_lod_file.empty());
        CHECK(cfg->view_stream.road_lod_step_distance_m.empty());
    }
    {
        json j = valid_world_config_json();
        j["view_stream"]["road_lod"] = {{"file", "S:/abs/ribbon_lod.json"}, {"step_distance_m", {600.0, 1200.0}}, {"hysteresis_m", 100.0}};
        TempFile file = TempFile::from_json(j);
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->view_stream.road_lod_file.find("ribbon_lod.json") != std::string::npos);
        REQUIRE(cfg->view_stream.road_lod_step_distance_m.size() == 2);
        CHECK(cfg->view_stream.road_lod_step_distance_m[1] == 1200.0);
        CHECK(cfg->view_stream.road_lod_hysteresis_m == 100.0);
    }
    const json bad[] = {
        {{"step_distance_m", {600.0}}},                                                  // no file
        {{"file", ""}, {"step_distance_m", {600.0}}},                                    // empty file
        {{"file", "S:/a.json"}},                                                         // no distances
        {{"file", "S:/a.json"}, {"step_distance_m", json::array()}},                     // empty distances
        {{"file", "S:/a.json"}, {"step_distance_m", {1200.0, 600.0}}},                   // not ascending
        {{"file", "S:/a.json"}, {"step_distance_m", {600.0}}, {"hysteresis_m", -1.0}},   // negative hysteresis
        {{"file", "S:/a.json"}, {"step_distance_m", {600.0}}, {"steps", 2}},             // unknown key
    };
    for (const json& road_lod : bad) {
        json j = valid_world_config_json();
        j["view_stream"]["road_lod"] = road_lod;
        TempFile file = TempFile::from_json(j);
        std::string err;
        CHECK_FALSE(rg::load_world_config(file.path(), &err).has_value());
        CHECK_FALSE(err.empty());
    }
}

TEST_CASE("load_world_config: view_stream.road_threads defaults to 1, parses 1..8 and rejects the rest", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    {
        TempFile file = TempFile::from_json(valid_world_config_json());
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->view_stream.road_threads == 1);
    }
    for (const int ok : {1, 3, 8}) {
        json j = valid_world_config_json();
        j["view_stream"]["road_threads"] = ok;
        TempFile file = TempFile::from_json(j);
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->view_stream.road_threads == static_cast<std::uint32_t>(ok));
    }
    const json bad[] = {0, 9, -1, 2.5, "2", true};
    for (const json& value : bad) {
        json j = valid_world_config_json();
        j["view_stream"]["road_threads"] = value;
        TempFile file = TempFile::from_json(j);
        std::string err;
        CHECK_FALSE(rg::load_world_config(file.path(), &err).has_value());
        CHECK_FALSE(err.empty());
    }
}

// --- "lod" (PLAN.md R2.1: max_distance_m is a config value, not a hard-coded
// constant) ---

TEST_CASE("load_world_config: lod absent defaults to 6000.0", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    REQUIRE_FALSE(j.contains("lod"));
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->lod.max_distance_m == 6000.0);
}

TEST_CASE("load_world_config: lod.max_distance_m overrides the default", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["lod"] = {{"max_distance_m", 12000.0}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->lod.max_distance_m == 12000.0);
}

TEST_CASE("load_world_config: lod.max_distance_m must be > 0", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["lod"] = {{"max_distance_m", 0.0}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: lod.max_distance_m wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["lod"] = {{"max_distance_m", "far"}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: lod is not an object", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["lod"] = 6000.0;
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

// --- "fields": the farm field polygons in the release (fields plan F1) ---

TEST_CASE("load_world_config: fields is off by default, a bool when given", "[world_config][fields]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    auto load = [](const json& j, std::string* err) {
        TempFile file = TempFile::from_json(j);
        return rg::load_world_config(file.path(), err);
    };
    std::string err;
    json j = valid_world_config_json();
    REQUIRE_FALSE(j.contains("fields"));
    auto cfg = load(j, &err);
    REQUIRE(cfg.has_value());
    CHECK_FALSE(cfg->fields_served); // absent = off: the release id stays as it was

    j["fields"] = true;
    cfg = load(j, &err);
    INFO(err);
    REQUIRE(cfg.has_value());
    CHECK(cfg->fields_served);

    j["fields"] = false;
    cfg = load(j, &err);
    REQUIRE(cfg.has_value());
    CHECK_FALSE(cfg->fields_served);

    j["fields"] = "yes";
    err.clear();
    CHECK_FALSE(load(j, &err).has_value());
    CHECK(err.find("fields") != std::string::npos);
}

// --- "render_classes": raw OSM, served classes or no terrain route paint ---

TEST_CASE("load_world_config: render_classes defaults to osm, accepts served/none, rejects others", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    auto load = [](const json& j, std::string* err) {
        TempFile file = TempFile::from_json(j);
        return rg::load_world_config(file.path(), err);
    };
    std::string err;
    json j = valid_world_config_json();
    REQUIRE_FALSE(j.contains("render_classes"));
    auto cfg = load(j, &err);
    REQUIRE(cfg.has_value());
    CHECK_FALSE(cfg->render_classes_served);

    j["render_classes"] = "osm";
    cfg = load(j, &err);
    REQUIRE(cfg.has_value());
    CHECK_FALSE(cfg->render_classes_served);

    j["render_classes"] = "served";
    cfg = load(j, &err);
    REQUIRE(cfg.has_value());
    CHECK(cfg->render_classes_served);

    j["render_classes"] = "none";
    cfg = load(j, &err);
    REQUIRE(cfg.has_value());
    CHECK_FALSE(cfg->render_classes_served);
    CHECK(cfg->render_classes_none);

    j["render_classes"] = "both";
    err.clear();
    CHECK_FALSE(load(j, &err).has_value());
    CHECK(err.find("render_classes") != std::string::npos);

    j["render_classes"] = true;
    err.clear();
    CHECK_FALSE(load(j, &err).has_value());
    CHECK(err.find("render_classes") != std::string::npos);
}

// --- "physics" (R2.2 plan section 3: PhysicsTerrainConfig, the terrain
// streaming gate's tuning knobs - not yet consumed by anything, R3 is
// config-only) ---

TEST_CASE("load_world_config: physics absent defaults to radius_m 400", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    REQUIRE_FALSE(j.contains("physics"));
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->physics.radius_m == 400.0);
    CHECK(cfg->physics.terrain_surface == "asphalt");
    CHECK(cfg->physics.max_tile_fills_per_tick == 1);
    CHECK(cfg->physics.loader_workers == 2);
    CHECK(cfg->physics.lookahead_s == 6.0);
    CHECK(cfg->physics.lookahead_cap_m == 1020.0);
    CHECK(cfg->physics.spawn_clearance_m == 0.10);
    CHECK(cfg->physics.startup_timeout_s == 60.0);
    CHECK(cfg->physics.startup_max_s == 900.0);
}

TEST_CASE("load_world_config: physics fields override every default", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"radius_m", 750.0},
                     {"terrain_surface", "dirt"},
                     {"max_tile_fills_per_tick", 4},
                     {"loader_workers", 6},
                     {"lookahead_s", 5.0},
                     {"lookahead_cap_m", 800.0},
                     {"spawn_clearance_m", 0.25},
                     {"startup_timeout_s", 12.5}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->physics.radius_m == 750.0);
    CHECK(cfg->physics.terrain_surface == "dirt");
    CHECK(cfg->physics.max_tile_fills_per_tick == 4);
    CHECK(cfg->physics.loader_workers == 6);
    CHECK(cfg->physics.lookahead_s == 5.0);
    CHECK(cfg->physics.lookahead_cap_m == 800.0);
    CHECK(cfg->physics.spawn_clearance_m == 0.25);
    CHECK(cfg->physics.startup_timeout_s == 12.5);
}

TEST_CASE("load_world_config: physics is not an object", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = 400.0;
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.radius_m must be > 0", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"radius_m", 0.0}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.radius_m wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"radius_m", "far"}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.terrain_surface must not be empty", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"terrain_surface", ""}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.terrain_surface wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"terrain_surface", 42}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.max_tile_fills_per_tick must be >= 1", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"max_tile_fills_per_tick", 0}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.max_tile_fills_per_tick rejects a negative value", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"max_tile_fills_per_tick", -1}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.max_tile_fills_per_tick wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"max_tile_fills_per_tick", "one"}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.loader_workers must be >= 1", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"loader_workers", 0}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.lookahead_s out of range", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"lookahead_s", 500.0}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK(err.find("lookahead_s") != std::string::npos);
}

TEST_CASE("load_world_config: physics.loader_workers wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"loader_workers", "two"}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.spawn_clearance_m must be >= 0", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"spawn_clearance_m", -0.01}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.spawn_clearance_m wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"spawn_clearance_m", "none"}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.startup_timeout_s must be > 0", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"startup_timeout_s", 0.0}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.startup_timeout_s wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"startup_timeout_s", "forever"}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

// --- "physics.road_surfaces" (G2.5a-grip R-b, roads_plan.md section 7):
// RoadSurfaceMap's own config source - see world_config.h's RoadSurfaces
// comment for why `enabled` defaults to false and physics wiring is not this
// commit. ---

TEST_CASE("load_world_config: road_surfaces absent defaults to disabled asphalt/dirt/grass",
          "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    REQUIRE_FALSE(j.contains("physics"));
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK_FALSE(cfg->physics.road_surfaces.enabled);
    CHECK(cfg->physics.road_surfaces.paved == "asphalt");
    CHECK(cfg->physics.road_surfaces.unpaved == "dirt");
    CHECK(cfg->physics.road_surfaces.off_road == "grass");
}

TEST_CASE("load_world_config: road_surfaces fields override every default", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces",
                     {{"enabled", true}, {"paved", "concrete"}, {"unpaved", "gravel"}, {"off_road", "sand"}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->physics.road_surfaces.enabled);
    CHECK(cfg->physics.road_surfaces.paved == "concrete");
    CHECK(cfg->physics.road_surfaces.unpaved == "gravel");
    CHECK(cfg->physics.road_surfaces.off_road == "sand");
}

TEST_CASE("load_world_config: road_surfaces enabled alone leaves paved/unpaved/off_road at their defaults",
          "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"enabled", true}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->physics.road_surfaces.enabled);
    CHECK(cfg->physics.road_surfaces.paved == "asphalt");
    CHECK(cfg->physics.road_surfaces.unpaved == "dirt");
    CHECK(cfg->physics.road_surfaces.off_road == "grass");
}

// --- "physics.road_surfaces.tiers" (road clearing tiers, rg/road_tiers.h) ---

TEST_CASE("load_world_config: road_surfaces.tiers is resolved, absent means no tiers", "[world_config][road_tiers]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"enabled", true}}}};
    {
        TempFile file = TempFile::from_json(j);
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        REQUIRE(cfg.has_value());
        CHECK(cfg->physics.road_surfaces.tiers.empty());
    }
    const std::string abs = (fs::temp_directory_path() / "road_tiers_test.json").string();
    j["physics"]["road_surfaces"]["tiers"] = abs;
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(fs::path(cfg->physics.road_surfaces.tiers) == fs::path(abs).lexically_normal());
}

TEST_CASE("load_world_config: road_surfaces.tiers needs osm or none (not served) and enabled road surfaces", "[world_config][road_tiers]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    const std::string abs = (fs::temp_directory_path() / "road_tiers_test.json").string();
    // "osm" (road mode) and "none" (route-stamped class tiles, the shipped mode) carry a tier channel, "served" does not.
    for (const char* mode : {"osm", "none"}) {
        json j = valid_world_config_json();
        j["render_classes"] = mode;
        j["physics"] = {{"road_surfaces", {{"enabled", true}, {"tiers", abs}}}};
        TempFile file = TempFile::from_json(j);
        std::string err;
        auto cfg = rg::load_world_config(file.path(), &err);
        INFO(mode << ": " << err);
        REQUIRE(cfg.has_value());
        CHECK(fs::path(cfg->physics.road_surfaces.tiers) == fs::path(abs).lexically_normal());
    }
    {
        json j = valid_world_config_json();
        j["render_classes"] = "served";
        j["physics"] = {{"road_surfaces", {{"enabled", true}, {"tiers", abs}}}};
        TempFile file = TempFile::from_json(j);
        std::string err;
        CHECK_FALSE(rg::load_world_config(file.path(), &err).has_value());
        CHECK(err.find("tier") != std::string::npos);
        CHECK(err.find("served") != std::string::npos);
    }
    {
        json j = valid_world_config_json();
        j["physics"] = {{"road_surfaces", {{"enabled", false}, {"tiers", abs}}}};
        TempFile file = TempFile::from_json(j);
        std::string err;
        CHECK_FALSE(rg::load_world_config(file.path(), &err).has_value());
        CHECK(err.find("enabled") != std::string::npos);
    }
    {
        json j = valid_world_config_json();
        j["physics"] = {{"road_surfaces", {{"enabled", true}, {"tiers", ""}}}};
        TempFile file = TempFile::from_json(j);
        std::string err;
        CHECK_FALSE(rg::load_world_config(file.path(), &err).has_value());
    }
}

TEST_CASE("load_world_config: physics.road_surfaces is not an object", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", true}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces.enabled wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"enabled", "yes"}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces.paved must not be empty", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"paved", ""}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces.paved wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"paved", 7}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces.unpaved must not be empty", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"unpaved", ""}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces.unpaved wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"unpaved", 7}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces.off_road must not be empty", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"off_road", ""}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces.off_road wrong type", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"off_road", 7}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    CHECK_FALSE(cfg.has_value());
    CHECK_FALSE(err.empty());
}

TEST_CASE("load_world_config: physics.road_surfaces ignores an unknown key", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    json j = valid_world_config_json();
    j["physics"] = {{"road_surfaces", {{"enabled", true}, {"some_future_field", 123}}}};
    TempFile file = TempFile::from_json(j);
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->physics.road_surfaces.enabled);
    CHECK(cfg->physics.road_surfaces.paved == "asphalt");
}

TEST_CASE("load_world_config: the real committed data/world/world_config.json still loads with physics defaults",
          "[world_config]") {
    // RG_SOURCE_DIR is compiled in by tests/unit/CMakeLists.txt
    // (target_compile_definitions) - same fixture the pre-existing "the real
    // committed data/world/world_config.json parses" test above already
    // uses. G2.5a-grip R-c: the real file now carries a "physics" key with
    // road_surfaces enabled (asphalt/dirt/grass) so grip on the shipped
    // release comes from OSM road classes; every other PhysicsTerrainConfig
    // field the file leaves unset still resolves to its default.
    const fs::path real_config = fs::path(RG_SOURCE_DIR) / "data" / "world" / "world_config.json";
    std::ifstream in(real_config, std::ios::binary);
    REQUIRE(in.is_open());
    json real_json = json::parse(in, /*cb=*/nullptr, /*allow_exceptions=*/false);
    REQUIRE_FALSE(real_json.is_discarded());
    REQUIRE(real_json.contains("physics"));
    REQUIRE(real_json["physics"].contains("road_surfaces"));

    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    std::string err;
    auto cfg = rg::load_world_config(real_config.string(), &err);
    REQUIRE(cfg.has_value());
    CHECK(err.empty());
    CHECK(cfg->physics.radius_m == 400.0);
    CHECK(cfg->physics.terrain_surface == "asphalt");
    CHECK(cfg->physics.max_tile_fills_per_tick == 1);
    CHECK(cfg->physics.loader_workers == 16);
    CHECK(cfg->physics.spawn_clearance_m == 0.10);
    CHECK(cfg->physics.startup_timeout_s == 60.0);
    CHECK(cfg->physics.startup_max_s == 900.0);
    CHECK(cfg->physics.road_surfaces.enabled);
    CHECK(cfg->physics.road_surfaces.paved == "asphalt");
    CHECK(cfg->physics.road_surfaces.unpaved == "dirt");
    CHECK(cfg->physics.road_surfaces.off_road == "grass");
}


TEST_CASE("World config validates terrain prefetch margin and ticket cap", "[world_config][prefetch]") {
    auto j = valid_world_config_json();
    j["physics"]["prefetch_margin_tiles"] = 1;
    j["physics"]["prefetch_max_tiles"] = 24;
    std::string err;
    auto file = TempFile::from_json(j);
    const auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg);
    CHECK(cfg->physics.prefetch_margin_tiles == 1);
    CHECK(cfg->physics.prefetch_max_tiles == 24);
    for (const auto& bad : {json(-1), json(2), json(1.5), json("1")}) {
        j["physics"]["prefetch_margin_tiles"] = bad;
        auto invalid = TempFile::from_json(j);
        CHECK_FALSE(rg::load_world_config(invalid.path(), &err));
    }
    j["physics"]["prefetch_margin_tiles"] = 1;
    j["physics"]["prefetch_max_tiles"] = 0;
    auto missing_cap = TempFile::from_json(j);
    CHECK_FALSE(rg::load_world_config(missing_cap.path(), &err));
}

TEST_CASE("load_world_config: configurable terrain smoothing and bounds", "[world_config][terrain_smoothing]") {
    auto config=valid_world_config_json();
    config["terrain_smoothing"]={{"enabled",true},{"radius_m",3.5},{"strength",.6},{"passes",2}};
    auto file=TempFile::from_json(config);std::string error;auto loaded=rg::load_world_config(file.path(),&error);
    REQUIRE(loaded);CHECK(loaded->terrain_smoothing.enabled);CHECK(loaded->terrain_smoothing.radius_m==3.5);
    CHECK(loaded->terrain_smoothing.strength==.6);CHECK(loaded->terrain_smoothing.passes==2);
    for(auto invalid:{json{{"radius_m",-1}},json{{"radius_m",9}},json{{"strength",1.1}},json{{"passes",0}},json{{"passes",2.5}},json{{"passes",5}},json{{"enabled","yes"}}}) {
        config["terrain_smoothing"]=invalid;auto bad=TempFile::from_json(config);
        CHECK_FALSE(rg::load_world_config(bad.path(),&error));CHECK_FALSE(error.empty());
    }
}

TEST_CASE("apply_store_dir_override: points the source store at the folder and the derived store at <dir>/baked", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    ScopedEnvVar derived_env("RG_G2M_DERIVED", "");
    TempFile file = TempFile::from_json(valid_world_config_json());
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    const std::string scope = cfg->source_store.scope;

    rg::apply_store_dir_override(*cfg, "D:/maps/home");
    CHECK(cfg->source_store.dir == "D:/maps/home");
    CHECK(cfg->derived_store.dir == "D:/maps/home/baked");
    CHECK(cfg->source_store.scope == scope); // nothing else changes

    // A trailing slash does not double up.
    rg::apply_store_dir_override(*cfg, "D:/maps/other/");
    CHECK(cfg->source_store.dir == "D:/maps/other/");
    CHECK(cfg->derived_store.dir == "D:/maps/other/baked");

    // Empty = no change.
    rg::apply_store_dir_override(*cfg, "");
    CHECK(cfg->source_store.dir == "D:/maps/other/");
}

TEST_CASE("apply_store_dir_override: RG_G2M_DERIVED keeps winning for the derived store", "[world_config]") {
    ScopedEnvVar env("RG_G2M_HOME", "S:/some/test/g2m/home");
    ScopedEnvVar derived_env("RG_G2M_DERIVED", "S:/scratch/derived");
    TempFile file = TempFile::from_json(valid_world_config_json());
    std::string err;
    auto cfg = rg::load_world_config(file.path(), &err);
    REQUIRE(cfg.has_value());
    rg::apply_store_dir_override(*cfg, "D:/maps/home");
    CHECK(cfg->source_store.dir == "D:/maps/home");
    CHECK(cfg->derived_store.dir == "S:/scratch/derived");
}

TEST_CASE("rolling resistance selection defaults, accepts both laws and rejects invalid values", "[world_config][rolling_resistance]") {
    for (const auto* model : {"quadratic", "fourth_power", "invalid", ""}) {
        auto j=valid_world_config_json();
        j["physics"]["rolling_resistance_model"]=model;
        auto file=TempFile::from_json(j);
        std::string err;
        auto cfg=rg::load_world_config(file.path(), &err);
        if (std::string(model)=="quadratic" || std::string(model)=="fourth_power") {
            REQUIRE(cfg);
            CHECK(cfg->physics.rolling_resistance_model==model);
        } else {
            CHECK_FALSE(cfg);
            CHECK(err.find("rolling_resistance_model")!=std::string::npos);
        }
    }
    auto file=TempFile::from_json(valid_world_config_json());
    std::string err;
    auto cfg=rg::load_world_config(file.path(), &err);
    REQUIRE(cfg);
    CHECK(cfg->physics.rolling_resistance_model=="quadratic");
    auto j=valid_world_config_json();
    j["physics"]["rolling_resistance_model"]=2;
    auto bad=TempFile::from_json(j);
    CHECK_FALSE(rg::load_world_config(bad.path(), &err));
}

TEST_CASE("world config selects an imported elevation source explicitly", "[world_config][geographic_source]") {
    auto j=valid_world_config_json();
    auto original=TempFile::from_json(j);std::string err;
    auto old=rg::load_world_config(original.path(),&err);REQUIRE(old);
    CHECK(old->source_store.elevation_layer=="g2m.src.elev.dgm1");
    for(const auto* layer:{"g2m.src.elev.glo30","g2m.src.elev.mapterhorn","g2m.src.osm","g2m.src.elev.","g2m.src.elev.a.b"}) {
        j["source_store"]["elevation_layer"]=layer;auto file=TempFile::from_json(j);
        auto cfg=rg::load_world_config(file.path(),&err);
        if(std::string(layer)=="g2m.src.elev.glo30" || std::string(layer)=="g2m.src.elev.mapterhorn") {
            REQUIRE(cfg);CHECK(cfg->source_store.elevation_layer==layer);
        } else {CHECK_FALSE(cfg);CHECK(err.find("elevation_layer")!=std::string::npos);}
    }
    j["source_store"]["elevation_layer"]=5;auto file=TempFile::from_json(j);
    CHECK_FALSE(rg::load_world_config(file.path(),&err));
}
