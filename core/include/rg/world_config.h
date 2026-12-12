// rg/world_config.h — rg::WorldConfig: strict loader for a "rg.world/1"
// world-config JSON file (data/world/world_config.json, PLAN.md R2.0). Names
// the region, the session's UTM origin, the geo2map_engine source/derived
// stores and the spawn point a real-terrain session (R2+) is built from.
// Engine-neutral (no Godot type), same rule as session.h.
#pragma once
#include "rg/floor_catch.h"
#include "rg/terrain_smoothing.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rg {

struct WorldConfig {
    std::string server_url; // optional HTTP world service; empty = local stores
    struct UtmOrigin {
        int zone = 0;    // 1..60 (g2m::geo::UtmZone's own range)
        double e0 = 0.0; // metres
        double n0 = 0.0; // metres
    };

    struct SourceStore {
        std::string dir; // ${VAR}-expanded; NOT resolved against the repo root (an external cache/store path)
        std::string scope;
        std::string elevation_layer = "g2m.src.elev.dgm1"; // optional imported source
        bool read_only = false;
    };

    struct DerivedStore {
        std::string dir; // ${VAR}-expanded; NOT resolved against the repo root
        std::string name;
        // Start check: a required layer/level baked below this fraction of the elev.base area prints RG_STORE_WARN
        // (the rest is derived under the car). Optional key "min_start_coverage", [AS] 0.9.
        double min_start_coverage = 0.9;
    };

    struct Spawn {
        double e = 0.0;
        double n = 0.0;
        double yaw_deg = 0.0; // heading of the vehicle's forward (+x) axis: 0 = east (+e), counter-clockwise, 90 = north (a rotation about +Z)
    };

    // Optional top-level "lod" object (PLAN.md R2.1: "make max_distance a
    // config value ... not a hard-coded constant"). Absent entirely -> every
    // field keeps g2m::mesh::LodParams's own default (max_distance_m =
    // 6000.0) - a pre-R2.1 world_config.json with no "lod" key still loads
    // unchanged. rg::WorldTerrain::open reads this into its LodParams'
    // max_distance_m; range0_m/max_level are not yet config-exposed (R2.1's
    // own measurement only swept max_distance_m - see the repo CLAUDE.md's
    // LOD-distance table).
    struct Lod {
        double max_distance_m = 6000.0;
    };

    // Optional top-level "view_stream" object (forward render corridor, RACE-3 lever (a)): build_threads = threads the
    // view streamer's background build fans out to (g2m ViewStreamer::Options::build_threads, >= 1); drone_lead = the
    // drone camera's render focus leads by its velocity like the car cameras do. Measured on the Frankfurter Kreuz probe
    // at 165 m/s: L0 ahead p5 184 m (2 threads, no lead) -> 312 m (4 threads + lead); 8 threads 320 m but a 0.4 s longer
    // start gate. Env RG_VIEW_BUILD_THREADS / RG_DRONE_LEAD override both for measurements.
    struct ViewStream {
        std::uint32_t build_threads = 4;
        bool drone_lead = true;
        // Road ribbon worker threads in game/scripts/road_stream.gd (1..8, default 1 = one worker as before).
        std::uint32_t road_threads = 1;
        // Optional "road_lod" block: the road ribbon LOD step per tile by distance (geo2map g2m.ribbon_lod/1 table).
        // file = repo-root-relative or absolute table path; empty = off (every tile at step 0, as before).
        // step_distance_m[i] = focus distance (m, to the tile centre) from which step i + 1 is used, strictly ascending,
        // at most the table's step count (checked when the world opens). A built tile is refined only toward the finer step
        // the distance asks for minus hysteresis_m, and only while the road worker has no new tile to build.
        std::string road_lod_file;
        std::vector<double> road_lod_step_distance_m;
        double road_lod_hysteresis_m = 150.0;
    };

    // Optional top-level "physics" object (R2.2 plan section 3): the terrain
    // streaming gate's own tuning knobs - how far around the vehicle tiles
    // must be resident (radius_m), which data/surfaces/surfaces.json entry a
    // real-terrain vehicle's tyres see (terrain_surface), how many tile
    // fills a tick may spend catching up (max_tile_fills_per_tick, mirrors
    // ps::terrain::TerrainConfig::max_tile_fills_per_tick), how many worker
    // threads the (not-yet-built, R3 scope is config-only) tile loader may
    // use (loader_workers), how much extra clearance a spawn-point tile
    // check demands beyond bare contact (spawn_clearance_m), and how long
    // Session may wait for the initial required tiles before giving up
    // (startup_timeout_s). Absent entirely -> every field keeps its default
    // below; not yet consumed by anything (R4 wires FixedRateLoop and the
    // streaming gate itself into Session).
    // Optional nested "road_surfaces" object inside "physics" (G2.5a-grip
    // R-b, roads_plan.md section 7): maps g2m::LandClass::PavedRoad/
    // UnpavedRoad/everything-else to a data/surfaces/surfaces.json name, so
    // a road-mode session's tyres can see per-cell grip (rg::RoadSurfaceMap,
    // rg/road_classes.h) instead of one uniform `terrain_surface` above -
    // `terrain_surface` is unchanged and still applies wherever
    // `road_surfaces.enabled` is false or a chunk has no road classes at
    // all. Absent entirely -> `enabled` stays false and paved/unpaved/
    // off_road keep the defaults below, which also match the render path's
    // own pre-existing hardcoded colours (world_terrain.cpp's
    // chunk_vertex_colors) exactly - a world_config.json with no
    // "road_surfaces" block renders byte-identically to before this struct
    // existed. Physics wiring (reading `enabled`, building a grip LUT from
    // these names) is R-c, not this commit - R-b only parses and renders.
    struct RoadSurfaces {
        bool enabled = false;
        std::string paved = "asphalt";
        std::string unpaved = "dirt";
        std::string off_road = "grass";
        // Road clearing tiers (rg/road_tiers.h): the resolved path of an rg.road_tiers/1 file, empty = no tiers (default).
        // Needs render_classes "osm" (road mode) or "none" (route-stamped class tiles); "served" is refused (no tier channel).
        std::string tiers;
    };

    struct PhysicsTerrainConfig {
        bool engine_map_cache_enabled = true;
        std::string rolling_resistance_model = "quadratic";
        double radius_m = 400.0;
        std::string terrain_surface = "asphalt";
        std::uint32_t max_tile_fills_per_tick = 1;
        int loader_workers = 2;
        // Look-ahead prefetch of the height-tile streamer (g2m::phys::StreamerConfig): the gate-radius square around
        // position + velocity * lookahead_s, that displacement capped at lookahead_cap_m, is requested like the
        // prefetch square (never part of the gate). The cap is four physics tiles: the square then reaches two tiles
        // past the prefetch square, which at 480 km/h is the 7 s of warning a slow tile fetch needs (vault RACE-035).
        double lookahead_s = 6.0;
        double lookahead_cap_m = 1020.0;
        // Relocation gate (RACE-3): a relocation that leaves at speed (the drone, a moving camera) holds the clock
        // until every tile within relocation_gate_s of travel along its heading is resident (the gate square swept
        // that far, capped like the look-ahead at lookahead_cap_m); afterwards that speed steers the look-ahead and
        // the request order for up to relocation_hint_hold_s, or until the player is at least that fast.
        // rank_by_time_to_reach: physics tiles are requested by estimated time to reach, not plain distance.
        double relocation_gate_s = 6.0;
        double relocation_hint_hold_s = 20.0;
        bool rank_by_time_to_reach = true;
        // Background shape prefetch; both zero preserves the synchronous path.
        std::uint32_t prefetch_margin_tiles = 0;
        std::uint32_t prefetch_max_tiles = 0;
        // Floor catch (RACE-18): a car with no wheel contact that has dropped drop_m below its last grounded z is put
        // back where it last drove (rg/floor_catch.h). "physics.floor_catch" in the world config.
        FloorCatchConfig floor_catch;
        double spawn_clearance_m = 0.10;
        // Start-up gate: fail when NOTHING moved (resident/missing/in-flight/failed counts) for startup_timeout_s
        // (no-progress timeout; a cold derive after a pin bump legitimately takes minutes), or when the whole wait
        // exceeds startup_max_s (absolute cap, <= 0 = none). See rg/startup_watch.h.
        double startup_timeout_s = 60.0;
        double startup_max_s = 900.0;
        RoadSurfaces road_surfaces;
    };

    std::string format; // always "rg.world/1" once successfully loaded
    std::string region;
    UtmOrigin session_origin_utm;
    SourceStore source_store;
    DerivedStore derived_store;
    Spawn spawn;
    Lod lod;
    ViewStream view_stream;
    // Optional top-level "render_classes": "osm" (default), "served", or "none". "osm" paints each terrain
    // chunk from the raw OSM road raster. "served" paints from g2m.terrain.class. "none" leaves terrain as natural
    // underlay; constructed road/path surfaces are rendered by the road stream. The class layer is still enabled
    // separately when road physics needs it.
    bool render_classes_served = false;
    bool render_classes_none = false;
    // Optional top-level "rail": true opts the release in to the served railway layer g2m.rail.geom (RACE-028). The
    // release id changes, so a store derived for the default release is not reused; false (default) leaves it as it was.
    bool rail_served = false;
    // Optional top-level "fields": true opts the release in to the farm field polygons g2m.fields.geom (fields plan F1).
    // The release id changes, so a store derived for the default release is not reused; false (default) leaves it.
    bool fields_served = false;
    std::string rail_config_path; // rg.rail/1 file, resolved at load when rail_served: "rail_config" (relative to the config) or rail.json beside it
    TerrainSmoothing terrain_smoothing;
    // "terrain"."source" (RACE-18): "game_carve" (default) = the game carves the road bed into the raw DEM itself (rg.height.carved);
    // "carved" = the ground is geo2map's pre-baked g2m.terrain.carved, served as is. The release always holds the carved layer, so one bake serves both.
    bool terrain_source_carved=false;
    double road_verge_drop_m=0.06;
    // "road_carving" block: "unpaved" (default true) levels every unpaved way like a paved road (RoadSurfacePatch); false = paved only.
    bool road_carve_unpaved=true;
    // "road_separation" block (rg::RoadSeparation): grade-separated crossings in the road patch and approach decks.
    double road_separation_clearance_m=2.5;
    double road_separation_margin_m=3.0;
    double road_separation_approach_reach_m=60.0;
    // "deck_end_fill" block: no road fill past the end plane of a profiled bridge deck (rg::DeckEndFill; geo2map ae4d97e values [D]).
    bool deck_end_fill_enabled=true;
    double deck_end_fill_start_m=1.5, deck_end_fill_fade_m=1.0, deck_end_fill_reach_m=30.0, deck_end_fill_forward_cos=0.5;
    bool deck_strip_fill_enabled=true; double deck_strip_margin_m=1.0, deck_strip_clearance_m=2.5, deck_strip_shoulder_m=1.0;
    PhysicsTerrainConfig physics;
    std::string surface_map; // resolved to an absolute path (see below)
    std::string palette;     // resolved to an absolute path (see below)
};

// Loads and strictly validates a "rg.world/1" world-config JSON file (see
// data/world/world_config.json for the shape this parses). On success
// returns the parsed/resolved config; on failure returns std::nullopt and,
// if err is non-null, sets *err to a human-readable "<path>: <problem>"
// message (mirrors physics_sim's io loaders' error-string style) - never
// throws, so a malformed file is always reported as an ordinary error
// return, not an exception (deliberate: see this .cpp's own top comment for
// why it avoids catch-and-touch-the-exception entirely, vault TOOL-019).
//
// Path resolution (two conventions, picked deliberately - see the .cpp for
// the reasoning):
//  - "dir" fields (source_store.dir, derived_store.dir) go through ${VAR}
//    placeholder expansion ONLY. They name a location outside the repo (a
//    geo2map_engine store/cache directory) and are never resolved against
//    the repo root, and are used as-is (relative-to-CWD) if not absolute.
//  - "surface_map"/"palette" are resolved against the REPO ROOT, defined as
//    the nearest ancestor directory of the CONFIG FILE ITSELF that contains
//    a top-level CMakeLists.txt (so a config file living in a different
//    checked-out repo resolves against THAT repo's root, not necessarily
//    racing_game's). An already-absolute value is used as-is. Neither file
//    is required to exist - only the path is resolved.
//
// Placeholder expansion: "${NAME}" inside any string field (source_store.dir
// and derived_store.dir; no other field is expanded) is replaced by the
// environment variable NAME. RG_G2M_HOME is special-cased: if unset, it
// defaults to "<repo root>/cache/g2m/home-r1" (repo root = the nearest
// ancestor of THIS CONFIG FILE with a CMakeLists.txt - see the .cpp's
// find_repo_root; that directory is gitignored, PLAN.md R2.1 coordinator
// update 2026-09-26 - a local copy of the source store, never the original
// external geo2map_cache directory) instead of being an error. Any other
// unset/unknown "${NAME}" is a validation error.
//
// RG_G2M_DERIVED (checked directly, not a "${NAME}" placeholder): if set and
// non-empty, overrides the resolved derived_store.dir entirely (used as-is).
// Optional - world_config.json's own "derived_store.dir":
// "${RG_G2M_HOME}/derived" already tracks the RG_G2M_HOME default above.
std::optional<WorldConfig> load_world_config(const std::string& path, std::string* err);

// The settings screen's "Map data folder" (rg::Settings map_data.store_dir):
// points the source store at `dir` and the derived store at "<dir>/baked" (the
// same relation data/world/world_config.json states with ${RG_G2M_HOME}),
// unless RG_G2M_DERIVED is set, which keeps winning exactly as in
// load_world_config. An empty `dir` changes nothing (the config's own
// ${RG_G2M_HOME} / default stays). Applied by RgSimulation to the loaded
// config before the world opens; a pure function so it is unit-testable.
void apply_store_dir_override(WorldConfig& config, const std::string& dir);

} // namespace rg
