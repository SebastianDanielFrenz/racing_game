// rg/world_terrain.h — rg::WorldTerrain: the engine-neutral seam between
// geo2map_engine's offline in-process server/mesh stack and the game
// (PLAN.md R2.1). Owns one local geo2map_engine release built from a
// WorldConfig's source/derived stores and serves g2m::mesh::TerrainChunkMesh
// chunks around a camera point, with LOD (g2m::mesh::select_chunks) and a
// blocking, cached height-tile fetch path.
//
// No Godot type anywhere in this header or its .cpp (PLAN.md 11.1) -
// godot_ext/src/rg_terrain_view.h/.cpp is the only place a RenderChunk's
// data crosses into godot:: RenderingServer calls.
#pragma once

#include "rg/road_classes.h"
#include "rg/gate_priority.h"
#include "rg/buildings.h"
#include "g2m/world/road_ribbons.h"
#include "g2m/world/ribbon_lod.h"
#include "rg/road_surface.h"
#include "rg/road_tiers.h"
#include "rg/terrain_colours.h"
#include "rg/terrain_render.h"
#include "rg/rail_meshes.h"
#include "g2m/layer/field_tile.h"
#include "rg/world_config.h"

#include "g2m/core/geo/session_frame.h"
#include "g2m/layer/height_tile.h"
#include "g2m/layer/osm_roads.h"
#include "g2m/mesh/lod_select.h"
#include "g2m/mesh/terrain_chunk.h"
#include "g2m/layer/terrain_class.h"
#include "g2m/world/chunk_road_classes.h"
#include "g2m/world/chunk_terrain_classes.h"
#include "g2m/world/terrain_service.h"
#include "g2m/world/tile_fetch.h"
#include "g2m/world/view_streamer.h"

#include <array>
#include <chrono>
#include <atomic>
#include <cstdint>
#include <future>
#include <list>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace rg {

// The render chunk selection and build moved to geo2map (g2m/world/view_streamer.h, terrain migration phase 3b).
using g2m::world::TileCarveFn;
using g2m::world::chunk_window_carve;
using g2m::world::select_view_keys;
// Everything a selection + build needs (LOD params, session origin, height/class lookups, carve state, colour hook,
// road LOD). WorldTerrain::view_source() returns one over itself with the game's colours (rg::chunk_colour_hook).
using TerrainViewSource = g2m::world::ViewSource;

// Thin wrappers over g2m::world::build_view_chunks / build_static_view with the game's colours
// (rg::chunk_colour_hook(surfaces)) - the argument lists the game's callers and tests have used since R2.1/R8.
// Byte-identical for any thread_count >= 1; `cancel` checked before each chunk (false = `out` partial).
void build_static_view_from_lookup(double cam_x, double cam_y, const g2m::mesh::LodParams& params, double e0,
                                   double n0, g2m::mesh::TileLookup lookup, void* ctx, unsigned thread_count,
                                   std::vector<RenderChunk>& out, const g2m::world::ClassLookup& class_lookup = {},
                                   const RoadSurfaceMap& surfaces = {}, TileCarveFn carve_state = nullptr,
                                   const g2m::world::TerrainClassLookup& terrain_classes = {});
bool build_render_chunks(const std::vector<g2m::mesh::ChunkKey>& keys, g2m::mesh::TileLookup lookup, void* ctx,
                         double e0, double n0, unsigned thread_count, std::vector<RenderChunk>& out,
                         const std::atomic<bool>* cancel = nullptr, const g2m::world::ClassLookup& class_lookup = {},
                         const RoadSurfaceMap& surfaces = {}, TileCarveFn carve_state = nullptr,
                         const g2m::world::TerrainClassLookup& terrain_classes = {});

class WorldTerrain {
public:
    ~WorldTerrain();
    WorldTerrain(const WorldTerrain&) = delete;
    WorldTerrain& operator=(const WorldTerrain&) = delete;

    // Opens the source store (read-only) and derived store (read-write) from
    // `config`, builds the one local release over
    // config.source_store.scope's raw tiles (g2m::builtin_local_release_params
    // + g2m::make_local_release - the SAME wiring g2m_tiler's own `bake`
    // subcommand and geo2map_engine's own golden tests use, PLAN.md decision
    // 10: "prebake and on-demand share the same resolver"), and adds it to an
    // offline g2m::Server (config.offline = true: the only IUpstream is a
    // g2m::LocalSourceUpstream over the source store, which never touches
    // the network - see g2m/server/upstream.h). On any failure (a store that
    // fails to open, a malformed release) returns nullptr and, if err is
    // non-null, sets *err to a human-readable message (the g2m::Error's own
    // ErrorCode/message - never throws, matching this repo's other loaders,
    // e.g. world_config.cpp's own TOOL-019 reasoning: geo2map_engine's own
    // Result<T> is exception-free throughout, so nothing here needs to
    // catch anything).
    static std::unique_ptr<WorldTerrain> open(const WorldConfig& config, std::string* err);

    // Blocking fetch + decode of one terrain.height tile (any level), cached
    // (thread-safe double-checked insert - see fetch_height_tile_cached's
    // own doc comment above for the exact locking scheme this wraps).
    // Returns nullptr if the tile is out of coverage or the request
    // otherwise fails (a missing tile in a LOD hole is expected at the edge
    // of the imported region - callers must handle it, see
    // g2m::mesh::gather_window's own NoData contract). Thin wrapper around
    // height_tile_shared() below with unchanged behaviour - the returned raw
    // pointer stays valid for WorldTerrain's own lifetime (the cache never
    // erases an entry, so the shared_ptr it holds never expires).
    const g2m::HeightTile* height_tile(const g2m::TileKey& key);

    // Same lookup as height_tile(), but returns the full
    // HeightTileFetchResult (status plus a shared_ptr the caller can hold
    // onto beyond WorldTerrain's own lifetime, e.g. to hand a tile to
    // another thread) instead of a bare raw pointer. [AMEND] "R3
    // decoupling": this is racing_game's own result type, built from
    // existing g2m types - R4 adapts it to g2m::phys::IHeightTileFetch once
    // that interface exists in the pinned geo2map_engine submodule.
    std::shared_ptr<const g2m::OsmTile> source_osm_tile(const g2m::TileKey& key); // background consumers only
    g2m::world::RoadRibbonTile road_visual_tile(const g2m::TileKey& key,double lift_m);
    // The immutable shared result avoids copying a large L2 mesh before the render adapter uploads its arrays.
    // lod_step: road ribbon LOD step (0 = finest, the only step without a "view_stream.road_lod" table); clamped to the table.
    // times (optional): this call's own build split in microseconds; 0 on a cache hit or a wait for another thread's build.
    struct RoadTileTimes { std::int64_t fetch_us = 0; std::int64_t build_us = 0; };
    std::shared_ptr<const g2m::world::RoadRibbonTile> road_visual_tile_shared(const g2m::TileKey& key,
                                                                              double lift_m, int lod_step = 0,
                                                                              RoadTileTimes* times = nullptr);
    // The loaded ribbon LOD table's step count (0 = no table: every tile at step 0).
    [[nodiscard]] int road_lod_steps() const { return ribbon_lod_ ? static_cast<int>(ribbon_lod_->steps()) : 0; }
    std::vector<Building> buildings_tile(const g2m::TileKey& key,double min_height,double fallback_height,double storey_height);
    // `priority` is what a still-missing tile is requested at (a tile already cached returns at once):
    // Render for presentation callers, the physics priority (physics_priority()) for the physics fetch.
    g2m::world::HeightTileFetchResult height_tile_shared(const g2m::TileKey& key,
                                                         g2m::world::Priority priority = g2m::world::Priority::Render);
    // The priority the physics fetch asks at: Gate until the start-up gate has opened, then Physics
    // (Session::setup_terrain flips it). Any thread.
    void set_physics_priority(g2m::world::Priority priority) noexcept {
        physics_priority_.store(static_cast<std::uint8_t>(priority), std::memory_order_relaxed);
    }
    // World teardown (RgSimulation): every later or running non-pool wait on a ticket gives up within one 50 ms slice,
    // so the loader threads can be joined without waiting for their in-flight derives. One-way; a WorldTerrain is
    // opened per world and never reused after this. Any thread.
    void cancel_waits() noexcept { waits_cancelled_.store(true, std::memory_order_relaxed); }
    [[nodiscard]] g2m::world::Priority physics_priority() const noexcept {
        return static_cast<g2m::world::Priority>(physics_priority_.load(std::memory_order_relaxed));
    }
    // Per-key physics priority: Gate for a key in the streamer's gate set (published by Session::gate_check),
    // Physics for every other physics fetch; physics_priority() until the first publish. Any thread.
    void publish_gate_keys(std::span<const g2m::TileKey> gate_l0) { gate_priority_.publish(gate_l0); }
    [[nodiscard]] g2m::world::Priority physics_priority_l0(const g2m::TileKey& key) const {
        return gate_priority_.for_l0(key, physics_priority());
    }
    [[nodiscard]] g2m::world::Priority physics_priority_l2(const g2m::TileKey& l2) const {
        return gate_priority_.for_l2(l2, physics_priority());
    }
    // The geo2map terrain service this WorldTerrain runs on (one worker pool, priorities, dedup).
    [[nodiscard]] g2m::world::TerrainService& service() { return *service_; }
    // The raw DEM tile (g2m.terrain.height) of a key, whatever the release serves as height(); blocking, never on a pool thread. Null when unavailable.
    [[nodiscard]] std::shared_ptr<const g2m::HeightTile> raw_height_tile(const g2m::TileKey& key);
    // Presentation-only lookup: never fetches or waits for derivation.
    const g2m::HeightTile* cached_height_tile(const g2m::TileKey& key);
    std::vector<std::shared_ptr<const RoadDeck>> road_decks();
    // ---- Railways (RACE-028; the release carries g2m.rail.geom only with world_config "rail": true) ----
    [[nodiscard]] bool has_rail_layer() const { return rail_served_; }
    // The decoded g2m.rail.geom tile (level 2, the pieces whose first vertex lies in it), blocking, from a non-pool
    // thread. An absent tile (outside coverage) is an empty tile; null when the release has no rail layer or the fetch failed.
    std::shared_ptr<const g2m::RailGeomTile> rail_tile(const g2m::TileKey& key,
                                                       g2m::world::Priority priority = g2m::world::Priority::Render);
    // ---- Field polygons (fields plan F1; the release carries g2m.fields.geom only with world_config "fields": true) ----
    [[nodiscard]] bool has_fields_layer() const { return fields_served_; }
    // The world config's "view_stream" block (render build threads, drone render lead).
    [[nodiscard]] const WorldConfig::ViewStream& view_stream() const { return view_stream_; }
    // The decoded g2m.fields.geom tile (level 2), blocking, from a non-pool thread. An absent tile (outside coverage)
    // is an empty tile; null when the release has no fields layer or the fetch failed. Feed it to an rg::FieldIndex.
    std::shared_ptr<const g2m::FieldTile> field_tile(const g2m::TileKey& key,
                                                     g2m::world::Priority priority = g2m::world::Priority::Prefetch);
    // The field colours the terrain's colour hook paints (fields plan F3, rg/field_colours.h): non-null exactly when the
    // release has the fields layer. An rg::FieldStreamer publishes to it; view_source()'s hook reads it on the build
    // threads, so a chunk built after a publish already carries the new colours.
    [[nodiscard]] std::shared_ptr<FieldColourBoard> field_colour_board() const { return field_colours_; }
    // The look and collision numbers (data/world/rail.json). Null config = no rail collision decks.
    void set_rail_config(std::shared_ptr<const RailConfig> config);
    [[nodiscard]] std::shared_ptr<const RailConfig> rail_config() const;
    // The road clearing tiers (rg/road_tiers.h), null unless physics.road_surfaces.tiers is set. With them the road
    // segments of road_segments_shared carry RoadSegment::tier and the ribbons RoadRibbonVertex::road_tier.
    [[nodiscard]] std::shared_ptr<const RoadTiersConfig> road_tiers() const { return road_tiers_; }
    // Collision decks of the rail bridges within `radius_m` of the UTM point (a piece reaches up to 512 m past its tile).
    // Sim thread, never waits: tiles are requested in the background and appear once derived; a deck is built once
    // every ground height under it is known (spans over unknown ground have no collision, so nothing ever blocks a road).
    // way_id of a deck is the NEGATED rail way id, start/end station the piece index and index + 1.
    std::vector<std::shared_ptr<const RoadDeck>> rail_decks_near(double easting, double northing, double radius_m);
    std::shared_ptr<const g2m::RoadGeomTile> cached_road_geometry_at(double easting,double northing);
    std::shared_ptr<const g2m::RoadGeomTile> road_geometry_at(double easting, double northing);

    // Blocking fetch + decode of one g2m.roads.graph tile (level 2, 1024 m; the OSM road topology with
    // way ids, node ids and ALL tags - no profile fitting, no DEM), cached. A key outside the release's
    // coverage yields an empty tile (like road_surface_patch); a fetch/decode failure yields nullptr and
    // is not cached. Used by the route generator (tools/rg_route_gen) and the route planner tests.
    // `priority`: what a missing tile is requested at (the route planner's region build asks at Warm).
    std::shared_ptr<const g2m::RoadGraphTile> road_graph_tile(const g2m::TileKey& key,
                                                              g2m::world::Priority priority = g2m::world::Priority::Render);

    // Builds every LOD-selected chunk around (cam_x, cam_y) (session-local
    // metres) using this WorldTerrain's own store/server and
    // lod_params() - see build_static_view_from_lookup's doc comment above
    // for the determinism/threading contract this wraps.
    void build_static_view(double cam_x, double cam_y, std::vector<RenderChunk>& out);

    // A TerrainViewSource over this WorldTerrain (lod_params() as of THIS
    // call, the session origin, height_tile() as the lookup) for
    // rg::TerrainViewStreamer. The returned struct points at `this`: the
    // streamer holding it must be destroyed before this WorldTerrain.
    [[nodiscard]] TerrainViewSource view_source();

    // The coarsest pyramid level whose height tiles get the road bed carved in (default 2). Level 0 is what
    // physics collides with; L1 (2 m) and L2 (4 m) are carved with the SAME L2 road surface so the visible
    // ground within ~1 km matches the road bed instead of hiding it (owner 2026-10-13: "I drove through the
    // visible ground" - uncarved L1+ DEM sits above the carved road). Changing it only affects tiles produced
    // afterwards (call it right after open(), before any render chunk is built).
    // How the height tile `key` was produced (see ChunkCarve): Carved with the road surface, Fallback (uncarved because
    // the road surface could not be derived at that moment) or NotCarved (level above carve_max_level(), no road layer).
    // A key never produced reads NotCarved. Thread-safe.
    [[nodiscard]] ChunkCarve tile_carve(const g2m::TileKey& key) const;
    // Height tiles currently in the Fallback state (produced uncarved, not yet healed).
    [[nodiscard]] std::size_t fallback_tile_count() const;
    // Re-derives every Fallback tile whose road surface is available now (blocking per tile, on the caller thread);
    // returns how many became Carved. Call from a background thread.
    std::size_t heal_fallback_tiles();
    // Probe aid: the physics road bed (centre-line heights of the ground road segments) inside the UTM box
    // [e0,e1]x[n0,n1], from the road surfaces already derived (never waits). {easting, northing, z}.
    void road_bed_points(double e0, double e1, double n0, double n1, int stride, std::vector<std::array<double, 3>>& out);
    [[nodiscard]] int carve_max_level() const { return carve_max_level_; }
    void set_carve_max_level(int level) { carve_max_level_ = level < 0 ? 0 : (level > 2 ? 2 : level); }

    // True when geometry-derived surface classes are enabled for physics grip in both "served" and
    // "none" render modes. In "none", classes are built directly from route meshes and terrain stays unpainted.
    // The legacy OSM raster is retained only for world configs that explicitly select render_classes="osm".
    [[nodiscard]] bool served_terrain_class() const { return served_terrain_class_; }
    // The decoded g2m.terrain.class tile `key` (blocking, from a non-pool thread; the service caches it). Null when
    // the layer is not in the release, the tile is absent (outside coverage) or failed (reported once per call).
    [[nodiscard]] std::shared_ptr<const g2m::TerrainClassTile> terrain_class_tile(
        const g2m::TileKey& key, g2m::world::Priority priority = g2m::world::Priority::Render);

    [[nodiscard]] const g2m::mesh::LodParams& lod_params() const { return lod_params_; }
    void set_lod_params(const g2m::mesh::LodParams& params) { lod_params_ = params; }
    // The LodParams as open() made them from the world config (before any in-game LOD setting).
    [[nodiscard]] const g2m::mesh::LodParams& world_lod_params() const { return world_lod_params_; }
    // The render road LOD policy (in-game setting; null = g2m::default_render_road_lod()) that view_source() and
    // build_static_view() build road classes with from now on. Thread-safe.
    void set_render_road_lod(std::shared_ptr<const g2m::RenderRoadLod> lod);
    [[nodiscard]] std::shared_ptr<const g2m::RenderRoadLod> render_road_lod() const;

    [[nodiscard]] const g2m::geo::SessionFrame& frame() const { return *frame_; }
    [[nodiscard]] const g2m::ReleaseId& release_id() const { return manifest_rid_; }

    // Diagnostics (PLAN.md R2.1's own "log clearly whether a tile came from
    // cache or was derived" requirement) - counts since open().
    struct FetchStats {
        std::uint64_t cache_hits = 0;   // height_tile() calls served from height_cache_
        std::uint64_t server_ok = 0;    // Server::tile() calls that returned 200
        std::uint64_t server_miss = 0;  // Server::tile() calls that returned anything else
    };
    [[nodiscard]] FetchStats fetch_stats() const;

    struct RouteMeshCacheStats {
        std::uint64_t hits = 0;
        std::uint64_t builds = 0;
        std::uint64_t waits = 0;
        std::uint64_t build_microseconds = 0;
        std::size_t resident_bytes = 0;
    };
    [[nodiscard]] RouteMeshCacheStats route_mesh_cache_stats() const;

    // Thin wrapper around road_segments_shared (G2.5a-grip R-b) for the
    // render path, which only ever needs "does this tile have roads", never
    // the Ok/Absent/Failed distinction: returns road_segments_shared's own
    // `segments` (Ok or Absent) or, on Failed, a non-null, empty vector -
    // "no roads" is a valid output, never fatal (roads_plan.md R-2). Both
    // this and road_segments_shared share the SAME cache.
    std::shared_ptr<const std::vector<g2m::RoadSegment>> road_segments(const g2m::TileKey& key);

    // Blocking fetch + decode of one g2m.src.osm tile's road segments
    // (roads_plan.md R-2, tri-state added G2.5a-grip R-b plan section 7),
    // cached (same double-checked-insert scheme as height_tile_shared, its
    // own dedicated mutex/map - see RoadFetchStatus's own doc comment for
    // exactly which statuses are cached). Fetches over the same
    // manifest_rid_/transport_ the height-tile path uses. Only a genuine
    // failure (RoadFetchStatus::Failed) is reported to stderr - Absent is
    // the release's own coverage edge, not a problem, and is never logged.
    g2m::world::RoadSegmentsResult road_segments_shared(const g2m::TileKey& key,
                                                        g2m::world::Priority priority = g2m::world::Priority::Render);

    // Whether this release's manifest lists the g2m.src.osm layer at all
    // (G2.5a-grip R-b plan section 7 R-b) - read once, at open(), from
    // g2m::ReleaseManifest::find_layer. Distinct from a per-tile
    // RoadFetchStatus::Absent (a covered release's own coverage edge): a
    // release with no g2m.src.osm layer at all would report every tile
    // NotFound "unknown layer" or "level not in layer" instead (server.cpp's
    // check_tile), which road_segments_shared treats as Failed, not Absent -
    // a caller that wants to tell "no road layer in this release" apart from
    // "transient fetch failure" should check this first.
    [[nodiscard]] bool has_road_layer() const { return has_road_layer_; }

    // Diagnostics (R-4 owner-review follow-up, 2026-09-27): counts since
    // open(), across every calling thread (plain atomics, relaxed - counters
    // only, no other state depends on their ordering). `ok`/`fail` are
    // mutually exclusive per road_segments_shared() call that actually
    // reached the transport (a cache hit increments only `cache_hits`, not
    // `ok`). G2.5a-grip R-b: `ok` also counts RoadFetchStatus::Absent (a
    // release's own coverage edge - a normal, cacheable, non-failure answer,
    // never logged to stderr), not only RoadFetchStatus::Ok.
    struct OsmFetchStats {
        std::uint64_t ok = 0;          // road_segments_shared() calls that resolved Ok or Absent
        std::uint64_t fail = 0;        // road_segments_shared() calls that resolved Failed (see stderr)
        std::uint64_t cache_hits = 0;  // road_segments_shared()/road_segments() calls served from osm_cache_
    };
    [[nodiscard]] OsmFetchStats osm_fetch_stats() const;

private:
    WorldTerrain() = default;

    using RouteMeshKey = std::tuple<g2m::TileKey, double, int>; // tile, lift, ribbon LOD step
    struct RouteMeshCacheEntry {
        std::shared_future<std::shared_ptr<const g2m::world::RoadRibbonTile>> future;
        std::list<RouteMeshKey>::iterator lru;
        std::size_t bytes = 0;
        bool ready = false;
    };

    // The game's height products, run on the service's pool (terrain migration phase 2). The carved
    // L0 tile (raw DEM -> smoothing -> road patch) and the road surface of one L2 tile are caller-defined
    // products of g2m::world::TerrainService; until phase 7 the carve stays here.
    struct RoadSurface {
        std::shared_ptr<const g2m::RoadGeomTile> geometry; // completed profiles, what road_geometry_at serves
        std::shared_ptr<const RoadSurfacePatch> patch;
    };
    // The raw DEM (g2m.terrain.height) of a key whatever the release serves as height(): the release always holds the carved layer, so height()
    // is carved and the raw tile comes through raw_tile + decode (same arithmetic as the service's own height()).
    g2m::world::Outcome<g2m::HeightTile> raw_dem(g2m::world::ProductContext& ctx, const g2m::TileKey& key);
    g2m::world::Outcome<g2m::HeightTile> produce_height(g2m::world::ProductContext& ctx, const g2m::TileKey& key);
    g2m::world::Outcome<RoadSurface> produce_road_surface(g2m::world::ProductContext& ctx, const g2m::TileKey& l2);
    // Joins (or runs) the road-surface product of the L2 tile owning `key` from inside a producer.
    g2m::world::Outcome<RoadSurface> join_road_surface(g2m::world::ProductContext& ctx, const g2m::TileKey& l2);
    // Blocking wait on a ticket from a non-pool thread; false on cancellation (service shutdown).
    template <class T>
    bool wait_ticket(g2m::world::Ticket<T>& ticket);
    // Blocks for the road surface of the L2 tile owning `key`; null when the fetch failed. Empty
    // geometry/patch for a tile the release does not cover.
    std::shared_ptr<const RoadSurface> road_surface(const g2m::TileKey& key, g2m::world::Priority priority);
    TerrainSmoothing smoothing_;
    double verge_drop_m_=0.06;
    RoadSeparation separation_;
    DeckEndFill deck_end_;
    bool carve_unpaved_=true;
    bool terrain_source_carved_=false; // "terrain"."source" == "carved": height() of the service IS the ground (RACE-18)
    std::mutex decks_mutex_;
    std::map<std::tuple<std::int64_t,int,int>,std::shared_ptr<const RoadDeck>> published_decks_;
    std::mutex graph_mutex_;
    std::map<g2m::TileKey, std::shared_ptr<const g2m::RoadGraphTile>> graph_cache_;
    // Brief lock around the two maps only (the old geometry_mutex_ also serialised the derivation, which
    // the service's per-key dedup now does). The maps keep every published surface alive for the process,
    // like before, so an LRU eviction in the service can never make a 16 s derivation run twice.
    std::mutex geometry_cache_mutex_;
    std::map<g2m::TileKey,std::shared_ptr<const g2m::RoadGeomTile>> road_geometry_cache_;
    std::map<g2m::TileKey, std::shared_ptr<const RoadSurface>> geometry_cache_;

    std::unique_ptr<g2m::geo::SessionFrame> frame_;

    g2m::ReleaseId manifest_rid_{};
    std::string terrain_height_layer_;
    g2m::mesh::LodParams lod_params_;
    g2m::mesh::LodParams world_lod_params_;
    bool served_terrain_class_ = false;
    bool render_classes_disabled_ = false;
    // Explicit route meshes are reused by render requests and by each of the sixteen L0 physics tiles under an L2
    // geometry tile. Single-flight futures deduplicate concurrent requests; the byte-bounded LRU holds only immutable
    // completed meshes and never holds this lock while resolving geometry or sampling heights.
    mutable std::mutex route_mesh_cache_mutex_;
    std::map<RouteMeshKey, RouteMeshCacheEntry> route_mesh_cache_;
    std::list<RouteMeshKey> route_mesh_cache_lru_;
    std::size_t route_mesh_cache_resident_bytes_ = 0;
    std::uint64_t route_mesh_cache_hits_ = 0, route_mesh_cache_builds_ = 0, route_mesh_cache_waits_ = 0;
    std::uint64_t route_mesh_cache_build_microseconds_ = 0;
    mutable std::mutex physics_class_overlay_mutex_;
    std::map<g2m::TileKey, std::shared_ptr<const g2m::TerrainClassTile>> physics_class_overlay_cache_;
    mutable std::mutex road_lod_mutex_;
    std::shared_ptr<const g2m::RenderRoadLod> road_lod_;

    std::mutex cache_mutex_;
    std::map<g2m::TileKey, std::shared_ptr<const g2m::HeightTile>> height_cache_;
    std::vector<std::shared_ptr<const g2m::HeightTile>> retired_tiles_; // replaced by heal_fallback_tiles, kept alive (cache_mutex_)
    mutable std::mutex stats_mutex_;
    FetchStats stats_;

    std::mutex osm_cache_mutex_;
    std::map<g2m::TileKey, g2m::world::RoadSegmentsResult> osm_cache_; // only Ok/Absent are ever inserted
    std::atomic<std::uint64_t> osm_ok_{0};
    std::atomic<std::uint64_t> osm_fail_{0};
    std::atomic<std::uint64_t> osm_cache_hits_{0};
    bool road_profiles_enabled_ = true;
    int carve_max_level_ = 2;
    mutable std::mutex carve_mutex_;
    std::map<g2m::TileKey, ChunkCarve> carve_; // per produced height tile
    std::map<g2m::TileKey, std::shared_ptr<const g2m::HeightTile>> fallback_tiles_; // the uncarved tiles of the Fallback keys
    bool has_road_layer_ = false; // set once, at open(), from the manifest
    bool rail_served_ = false;    // set once, at open(), from world_config "rail"
    bool fields_served_ = false;  // set once, at open(), from world_config "fields"
    WorldConfig::ViewStream view_stream_; // set once, at open(), from world_config "view_stream"
    std::shared_ptr<const g2m::world::RibbonLodTable> ribbon_lod_; // view_stream.road_lod.file, null = off
    std::shared_ptr<FieldColourBoard> field_colours_; // with fields_served_
    mutable std::mutex rail_mutex_;
    std::shared_ptr<const RailConfig> rail_config_;
    std::shared_ptr<const RoadTiersConfig> road_tiers_; // null = no tiers
    struct RailDeckTile {
        g2m::world::Ticket<g2m::RailGeomTile> ticket;
        std::vector<std::shared_ptr<const RoadDeck>> decks;
        bool final_ = false;
        int attempts = 0;
        std::chrono::steady_clock::time_point retry_at{};
    };
    std::map<g2m::TileKey, RailDeckTile> rail_deck_tiles_; // sim thread (rail_decks_near) only
    RoadSurfaceMap road_surfaces_; // from config.physics.road_surfaces (G2.5a-grip R-b)
    std::atomic<std::uint8_t> physics_priority_{static_cast<std::uint8_t>(g2m::world::Priority::Physics)};
    GatePriorityKeys gate_priority_;
    std::atomic<bool> waits_cancelled_{false}; // cancel_waits()
    g2m::world::ProductKind height_kind_ = 0;  // rg.height.carved
    g2m::world::ProductKind surface_kind_ = 0; // rg.road.surface

    // Declared LAST: members destruct in reverse order, and the service's pool runs producers that use
    // every member above, so it must be joined first.
    std::unique_ptr<g2m::world::TerrainService> service_;
};

} // namespace rg
