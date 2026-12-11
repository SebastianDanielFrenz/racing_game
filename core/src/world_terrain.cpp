// rg/world_terrain.cpp — see rg/world_terrain.h for the public contract.
//
// Exception-free throughout (vault TOOL-019, same reasoning as
// world_config.cpp's own top comment): geo2map_engine's Result<T> is
// exception-free, and every g2m call here is checked via .ok()/.error()
// rather than caught. The one geo2map_engine API that CAN throw -
// g2m::geo::SessionFrame's constructor, on a non-multiple-of-1000 e0/n0 or an
// invalid zone - is guarded by an explicit check in WorldTerrain::open()
// before it is ever called, so this file never needs a try/catch.
#include "rg/world_terrain.h"
#include "rg/ticket_wait.h"
#include "rg/world_service_client.h"
#include "stream_trace.h"
#include "rg/route_surface_mesh.h"
#include "rg/surface_layers.h"
#include "rg/route_check.h"

#include "g2m/layer/layer_id.h"
#include "g2m/layer/src_osm.h"
#include "g2m/layer/road_dem_dependencies.h"
#include "g2m/world/chunk_road_classes.h"
#include "g2m/world/height_sampler.h"
#include "g2m/world/tile_fetch.h"
#include "g2m/server/tile_store.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <thread>
#include <utility>

namespace rg {

namespace {

// RG_TERRAIN_FORCE_FALLBACK=N: the first N coarse tiles are produced as Fallback (test aid, read once).
std::atomic<int>& force_fallback_counter() {
    static std::atomic<int> left = []() {
        const char* v = std::getenv("RG_TERRAIN_FORCE_FALLBACK");
        return v != nullptr ? std::max(0, std::atoi(v)) : 0;
    }();
    return left;
}
int force_fallback_budget() { return force_fallback_counter().load(std::memory_order_relaxed); }
bool force_fallback_take() { return force_fallback_counter().fetch_sub(1, std::memory_order_relaxed) > 0; }

const g2m::HeightTile* world_terrain_lookup(void* ctx, const g2m::TileKey& key) {
    return static_cast<WorldTerrain*>(ctx)->height_tile(key);
}

std::uint8_t world_terrain_carve_state(void* ctx, const g2m::TileKey& key) {
    return static_cast<std::uint8_t>(static_cast<WorldTerrain*>(ctx)->tile_carve(key));
}

std::shared_ptr<const std::vector<g2m::RoadSegment>> world_terrain_road_class_lookup(void* ctx,
                                                                                      const g2m::TileKey& key) {
    return static_cast<WorldTerrain*>(ctx)->road_segments(key);
}

std::shared_ptr<const g2m::TerrainClassTile> world_terrain_class_lookup(void* ctx, const g2m::TileKey& key) {
    return static_cast<WorldTerrain*>(ctx)->terrain_class_tile(key);
}

} // namespace

namespace {
g2m::world::ViewSource wrapper_source(g2m::mesh::TileLookup lookup, void* ctx, double e0, double n0,
                                      const g2m::world::ClassLookup& class_lookup, const RoadSurfaceMap& surfaces,
                                      TileCarveFn carve_state, const g2m::world::TerrainClassLookup& terrain_classes) {
    g2m::world::ViewSource source;
    source.e0 = e0;
    source.n0 = n0;
    source.lookup = lookup;
    source.ctx = ctx;
    source.class_lookup = class_lookup;
    source.terrain_classes = terrain_classes;
    source.carve_state = carve_state;
    source.colour = chunk_colour_hook(surfaces);
    return source;
}
} // namespace

bool build_render_chunks(const std::vector<g2m::mesh::ChunkKey>& keys, g2m::mesh::TileLookup lookup, void* ctx,
                         double e0, double n0, unsigned thread_count, std::vector<RenderChunk>& out,
                         const std::atomic<bool>* cancel, const g2m::world::ClassLookup& class_lookup,
                         const RoadSurfaceMap& surfaces, TileCarveFn carve_state,
                         const g2m::world::TerrainClassLookup& terrain_classes) {
    return g2m::world::build_view_chunks(keys,
                                         wrapper_source(lookup, ctx, e0, n0, class_lookup, surfaces, carve_state,
                                                        terrain_classes),
                                         thread_count, out, cancel);
}

void build_static_view_from_lookup(double cam_x, double cam_y, const g2m::mesh::LodParams& params, double e0,
                                   double n0, g2m::mesh::TileLookup lookup, void* ctx, unsigned thread_count,
                                   std::vector<RenderChunk>& out, const g2m::world::ClassLookup& class_lookup,
                                   const RoadSurfaceMap& surfaces, TileCarveFn carve_state,
                                   const g2m::world::TerrainClassLookup& terrain_classes) {
    g2m::world::ViewSource source =
        wrapper_source(lookup, ctx, e0, n0, class_lookup, surfaces, carve_state, terrain_classes);
    source.params = params;
    g2m::world::build_static_view(cam_x, cam_y, source, thread_count, out);
}

WorldTerrain::~WorldTerrain() = default;

std::unique_ptr<WorldTerrain> WorldTerrain::open(const WorldConfig& config, std::string* err) {
    auto fail = [&](const std::string& msg) -> std::unique_ptr<WorldTerrain> {
        if (err != nullptr) {
            *err = msg;
        }
        return nullptr;
    };

    // Validate everything g2m::geo::SessionFrame's constructor would
    // otherwise throw std::invalid_argument for (this project's loaders are
    // exception-free throughout, vault TOOL-019 - see this file's own top
    // comment) BEFORE doing any store I/O.
    if (!g2m::geo::UtmZone{config.session_origin_utm.zone}.valid()) {
        return fail("WorldTerrain::open: session_origin_utm.zone " +
                     std::to_string(config.session_origin_utm.zone) + " is out of range (must be 1..60)");
    }
    const double e0 = config.session_origin_utm.e0;
    const double n0 = config.session_origin_utm.n0;
    const double e0_rounded = std::round(e0 / 1000.0) * 1000.0;
    const double n0_rounded = std::round(n0 / 1000.0) * 1000.0;
    if (std::abs(e0 - e0_rounded) > 1e-6 || std::abs(n0 - n0_rounded) > 1e-6) {
        return fail("WorldTerrain::open: session_origin_utm.e0/n0 must be multiples of 1000 m (got e0=" +
                     std::to_string(e0) + ", n0=" + std::to_string(n0) + ")");
    }

    std::unique_ptr<WorldTerrain> wt(new WorldTerrain());
    wt->road_profiles_enabled_ = config.physics.road_surfaces.enabled;
    wt->smoothing_ = config.terrain_smoothing;
    wt->verge_drop_m_ = config.road_verge_drop_m;
    wt->separation_ = RoadSeparation{config.road_separation_clearance_m, config.road_separation_margin_m, config.road_separation_approach_reach_m};
    wt->carve_unpaved_ = config.road_carve_unpaved;
    wt->terrain_source_carved_ = config.terrain_source_carved;
    wt->deck_end_ = DeckEndFill{config.deck_end_fill_enabled, config.deck_end_fill_start_m, config.deck_end_fill_fade_m, config.deck_end_fill_reach_m, config.deck_end_fill_forward_cos,
        config.deck_strip_fill_enabled, config.deck_strip_margin_m, config.deck_strip_clearance_m, config.deck_strip_shoulder_m};

    // --- the geo2map terrain service: stores, release, in-process server and ONE worker pool ---
    // (terrain migration plan phase 2). The layer opt-ins and the attribution are what the game's own
    // builtin_local_release_params call used before, so the release id is unchanged.
    g2m::world::TerrainServiceConfig service_cfg;
    service_cfg.stores.source_dir = config.source_store.dir;
    service_cfg.stores.source_scope = config.source_store.scope;
    service_cfg.elevation_source = config.source_store.elevation_layer;
    service_cfg.stores.source_read_only = config.source_store.read_only;
    service_cfg.stores.derived_dir = config.derived_store.dir;
    if (!config.derived_store.name.empty()) {
        service_cfg.stores.derived_name = config.derived_store.name;
    }
    service_cfg.layers.roads = wt->road_profiles_enabled_;
    service_cfg.layers.geometry = wt->road_profiles_enabled_;
    // RACE-18: the release ALWAYS holds g2m.terrain.carved when roads are on, so one bake serves terrain.source game_carve and carved.
    // service height() then serves carved; the game_carve path reads the raw DEM through raw_dem() (raw_tile + decode).
    service_cfg.layers.carved = wt->road_profiles_enabled_;
    if (config.terrain_source_carved && !wt->road_profiles_enabled_)
        return fail("WorldTerrain::open: terrain.source \"carved\" needs physics.road_surfaces.enabled (the carved layer comes with the road layers)");
    // Opt-in: g2m.terrain.class joins the release (and the carved layer with it; height() still serves the plain
    // terrain height, so physics and the carve fallbacks are unchanged). The release id changes: a store derived
    // for the default release is not reused. Off (the default) leaves the release id as it was.
    wt->served_terrain_class_ = config.render_classes_served || config.render_classes_none;
    wt->render_classes_disabled_ = config.render_classes_none;
    service_cfg.layers.classes = config.render_classes_served && !config.render_classes_none;
    // Opt-in: g2m.rail.geom (RACE-028). Needs only src.osm and elev.base; the release id changes with it.
    service_cfg.layers.rail = config.rail_served;
    wt->rail_served_ = config.rail_served;
    // Opt-in: g2m.fields.geom (fields plan F1). Needs only src.osm; the release id changes with it.
    service_cfg.layers.fields = config.fields_served;
    wt->fields_served_ = config.fields_served;
    wt->view_stream_ = config.view_stream;
    if (!config.view_stream.road_lod_file.empty()) {
        auto table = g2m::world::load_ribbon_lod_file(config.view_stream.road_lod_file);
        if (!table) return fail("WorldTerrain::open: view_stream.road_lod: " + table.error().message);
        if (config.view_stream.road_lod_step_distance_m.size() > table->steps())
            return fail("WorldTerrain::open: view_stream.road_lod.step_distance_m lists " +
                        std::to_string(config.view_stream.road_lod_step_distance_m.size()) + " steps, the table has " +
                        std::to_string(table->steps()));
        wt->ribbon_lod_ = std::make_shared<const g2m::world::RibbonLodTable>(std::move(*table));
    }
    if (wt->fields_served_) wt->field_colours_ = std::make_shared<FieldColourBoard>();
    if (config.rail_served) {
        std::string rail_err;
        auto rail_config = load_rail_config(config.rail_config_path, &rail_err);
        if (!rail_config) return fail("WorldTerrain::open: rail: " + rail_err);
        wt->rail_config_ = std::make_shared<const RailConfig>(std::move(*rail_config));
    }
    if (!config.physics.road_surfaces.tiers.empty()) {
        // "osm" (road mode) and "none" (route-stamped class tiles) carry tiers; "served" class cells have no tier channel.
        if (!wt->road_profiles_enabled_ || (config.render_classes_served && !config.render_classes_none))
            return fail("WorldTerrain::open: road tiers need physics.road_surfaces.enabled and render_classes \"osm\" or \"none\"");
        std::string tiers_err;
        auto tiers = load_road_tiers_config(config.physics.road_surfaces.tiers, &tiers_err);
        if (!tiers) return fail("WorldTerrain::open: road tiers: " + tiers_err);
        wt->road_tiers_ = std::make_shared<const RoadTiersConfig>(std::move(*tiers));
    }
    service_cfg.zone = g2m::geo::UtmZone{config.session_origin_utm.zone};
    service_cfg.e0_m = static_cast<std::int64_t>(e0_rounded);
    service_cfg.n0_m = static_cast<std::int64_t>(n0_rounded);
    service_cfg.attribution = {
        g2m::ReleaseSource{"dgm1_hessen", "2026-09", "dl-de/zero-2-0",
                           "Hessisches Landesamt fuer Bodenmanagement und Geoinformation (HVBG), dl-de/zero-2-0",
                           false}};
    service_cfg.derive_workers = 0; // auto
    if (!config.server_url.empty()) {
        std::string remote_error;
        if (!configure_remote_terrain(service_cfg, config.server_url, config.derived_store.dir + "/remote", &remote_error))
            return fail("World server: " + remote_error);
    }
    auto service_result = g2m::world::TerrainService::open(service_cfg);
    if (!service_result.ok()) {
        return fail("WorldTerrain::open: " + service_result.error().message);
    }
    wt->service_ = std::move(service_result.value());
    wt->manifest_rid_ = wt->service_->release_id();
    // Start check (streaming plan, 2026-12-01): which release the game opened and what the derived store already holds
    // under it. A required layer with no rows is derived under the car (roads.geom: seconds per tile), so say so loudly.
    {
        const std::string rid_hex = wt->service_->release_id_hex();
        std::fprintf(stderr, "RG_STORE release_id=%s source=%s scope=%s derived=%s/%s.sqlite3\n", rid_hex.c_str(),
                     config.source_store.dir.c_str(), config.source_store.scope.c_str(), config.derived_store.dir.c_str(),
                     config.derived_store.name.empty() ? "tiles" : config.derived_store.name.c_str());
        g2m::TileStoreConfig probe;
        probe.dir = config.derived_store.dir;
        if (!config.derived_store.name.empty()) probe.name = config.derived_store.name;
        probe.read_only = true;  // a probe never creates or changes the store the service owns
        auto store = g2m::TileStore::open(probe);
        if (!store.ok()) {
            std::fprintf(stderr, "RG_STORE_WARN derived store cannot be opened for the start check: %s\n", store.error().message.c_str());
        } else {
            auto index = store.value()->index(rid_hex);
            if (!index) {
                std::fprintf(stderr, "RG_STORE_WARN derived store index failed: %s\n", index.error().message.c_str());
            } else {
                std::map<std::string, std::uint64_t> counts;
                for (const auto& e : *index) ++counts[e.layer];
                std::string line;
                for (const auto& [layer, n] : counts) line += " " + layer + "=" + std::to_string(n);
                std::fprintf(stderr, "RG_STORE rows under this release:%s\n", counts.empty() ? " none" : line.c_str());
                std::vector<std::string> required = {"g2m.terrain.height"};
                if (service_cfg.layers.roads) required.push_back("g2m.roads.graph");
                if (service_cfg.layers.geometry) required.push_back("g2m.roads.geom");
                for (const std::string& layer : required) {
                    if (counts.find(layer) == counts.end()) {
                        std::fprintf(stderr, "RG_STORE_WARN no baked rows for %s under release %s: its tiles are derived on demand under the car "
                                     "(bake the full layer set of this release with g2m_tiler; a bake under another layer set lands under another release id)\n",
                                     layer.c_str(), rid_hex.c_str());
                    }
                }
                // Partial coverage: a required layer that has SOME rows can still miss most of the area (the corridor store held
                // 68 of about 2449 roads.geom tiles). The area is what g2m.elev.base covers at its finest level; per required layer
                // and level, compare the baked keys with elev.base's distinct ancestors at that level.
                std::set<g2m::TileKey> base;
                int base_level = 1 << 30;
                for (const auto& e : *index)
                    if (e.layer == "g2m.elev.base") base_level = std::min(base_level, e.key.level);
                for (const auto& e : *index)
                    if (e.layer == "g2m.elev.base" && e.key.level == base_level) base.insert(e.key);
                if (!base.empty()) {
                    std::map<std::pair<std::string, int>, std::set<g2m::TileKey>> baked;
                    for (const auto& e : *index)
                        if (std::find(required.begin(), required.end(), e.layer) != required.end()) baked[{e.layer, e.key.level}].insert(e.key);
                    const double min_coverage = config.derived_store.min_start_coverage;  // world config, [AS] 0.9
                    for (const auto& [lk, keys] : baked) {
                        const int level = lk.second;
                        if (level < base_level) continue;  // finer than elev.base: no reference set
                        std::set<g2m::TileKey> expected;
                        for (g2m::TileKey k : base) {
                            while (k.level < level) k = k.parent();
                            expected.insert(k);
                        }
                        std::uint64_t hit = 0;
                        for (const g2m::TileKey& k : expected) hit += keys.count(k);
                        const double coverage = expected.empty() ? 1.0 : static_cast<double>(hit) / static_cast<double>(expected.size());
                        std::fprintf(stderr, "RG_STORE coverage %s L%d %llu/%zu (%.1f %%)\n", lk.first.c_str(), level,
                                     static_cast<unsigned long long>(hit), expected.size(), 100.0 * coverage);
                        if (coverage < min_coverage)
                            std::fprintf(stderr, "RG_STORE_WARN %s level %d is only %.1f %% baked under release %s (%llu of %zu tiles of the "
                                         "elev.base area): the rest is derived on demand under the car\n",
                                         lk.first.c_str(), level, 100.0 * coverage, rid_hex.c_str(), static_cast<unsigned long long>(hit),
                                         expected.size());
                    }
                }
            }
        }
    }
    // G2.5a-grip R-b plan section 7: read once, here, rather than re-querying
    // the server per call - has_road_layer() is a plain bool return.
    wt->has_road_layer_ = wt->service_->has_layer(g2m::kSrcOsmLayer);
    wt->height_kind_ = g2m::world::TerrainService::register_product_kind("rg.height.carved");
    wt->surface_kind_ = g2m::world::TerrainService::register_product_kind("rg.road.surface");

    wt->frame_ = std::make_unique<g2m::geo::SessionFrame>(g2m::geo::UtmZone{config.session_origin_utm.zone},
                                                          static_cast<std::int64_t>(e0_rounded),
                                                          static_cast<std::int64_t>(n0_rounded));

    wt->terrain_height_layer_ = std::string(g2m::kTerrainHeightLayer);
    wt->lod_params_.zone = wt->frame_->zone();
    // max_distance_m comes from config (WorldConfig::Lod, PLAN.md R2.1: "make
    // max_distance a config value ... not a hard-coded constant") - defaults
    // to LodParams's own 6000.0 when world_config.json has no "lod" section.
    // range0_m/max_level keep LodParams's own defaults (not yet
    // config-exposed - only max_distance_m was swept/measured for R2.1).
    // WorldTerrain::set_lod_params still overrides all of it if a caller
    // wants to.
    wt->lod_params_.max_distance_m = config.lod.max_distance_m;
    wt->world_lod_params_ = wt->lod_params_;

    // G2.5a-grip R-b: render colour naming only (see chunk_vertex_colors'
    // own comment) - `enabled` is read by nothing yet (R-c wires physics).
    wt->road_surfaces_.paved = config.physics.road_surfaces.paved;
    wt->road_surfaces_.unpaved = config.physics.road_surfaces.unpaved;
    wt->road_surfaces_.off_road = config.physics.road_surfaces.off_road;

    return wt;
}

namespace {

using g2m::world::Outcome;
using g2m::world::Priority;
using g2m::world::ProductContext;
using g2m::world::TileState;

// A non-pool caller waits on its ticket in short slices so a service shutdown or cancel_waits() cannot hang it.
template <class T>
bool wait_for_ticket(g2m::world::Ticket<T>& ticket, const g2m::world::TerrainService& service, const std::atomic<bool>& cancelled) {
    return rg::wait_ticket_or_stop(ticket, [&] { return service.stopping() || cancelled.load(std::memory_order_relaxed); });
}

} // namespace

template <class T>
bool WorldTerrain::wait_ticket(g2m::world::Ticket<T>& ticket) {
    return wait_for_ticket(ticket, *service_, waits_cancelled_);
}

Outcome<g2m::HeightTile> WorldTerrain::raw_dem(ProductContext& ctx, const g2m::TileKey& key) {
    if (ctx.service().height_layer() == g2m::kTerrainHeightLayer) return ctx.height(key);
    Outcome<g2m::world::RawTile> raw = ctx.raw_tile(std::string(g2m::kTerrainHeightLayer), key);
    if (raw.state != TileState::Ready || !raw.value) {
        Outcome<g2m::HeightTile> o;
        o.state = raw.state == TileState::Absent ? TileState::Absent : (raw.state == TileState::NotBaked ? TileState::NotBaked : TileState::Failed);
        o.message = raw.message;
        return o;
    }
    g2m::world::HeightTileFetchResult d = g2m::world::decode_height_tile_container(raw.value->container, g2m::kTerrainHeightLayer, key);
    if (!d.tile) return Outcome<g2m::HeightTile>::failed("raw_dem: decode of g2m.terrain.height failed for " + g2m::to_string(key));
    return Outcome<g2m::HeightTile>::ready(std::move(d.tile), raw.bytes);
}

Outcome<g2m::HeightTile> WorldTerrain::produce_height(ProductContext& ctx, const g2m::TileKey& key) {
    // terrain.source "carved": the service's height() IS the pre-baked ground; nothing is derived or carved here. A missing tile is a missing tile.
    if (terrain_source_carved_) {
        stream_trace::Scope trace(stream_trace::RawHeight, key.level);
        return ctx.height(key);
    }
    // Raw DEM tile of this key (g2m.terrain.height): joined if running, derived here otherwise.
    const Outcome<g2m::HeightTile> raw = [&] { stream_trace::Scope trace(stream_trace::RawHeight, key.level); return raw_dem(ctx, key); }();
    {
        std::lock_guard<std::mutex> lk(stats_mutex_);
        if (raw.state == TileState::Ready) {
            ++stats_.server_ok;
        } else {
            ++stats_.server_miss;
        }
    }
    if (raw.state == TileState::Absent) return Outcome<g2m::HeightTile>::absent(raw.message);
    if (raw.state != TileState::Ready || !raw.value) {
        std::fprintf(stderr, "RG_TERRAIN_FETCH response key=%s message=%s\n", g2m::to_string(key).c_str(), raw.message.c_str());
        return Outcome<g2m::HeightTile>::failed(raw.message);
    }
    std::shared_ptr<const g2m::HeightTile> tile = raw.value;
    if (smoothing_.enabled) {
        stream_trace::Scope trace(stream_trace::Smooth, key.level);
        tile = smooth_terrain(*tile, smoothing_, [this, &ctx](const g2m::TileKey& k) { return raw_dem(ctx, k).value; });
    }
    if (tile && road_profiles_enabled_ && has_road_layer_ && key.level <= carve_max_level_) {
        g2m::TileKey l2 = key;
        while (l2.level < 2) l2 = l2.parent();
        Outcome<RoadSurface> surface = [&] { stream_trace::Scope trace(stream_trace::RoadSurface, key.level); return join_road_surface(ctx, l2); }();
        // Debug/test hook: RG_TERRAIN_FORCE_FALLBACK=N makes the first N coarse (L1/L2) tiles behave as if their road
        // surface were not available, to exercise the Fallback -> heal path on real data.
        if (key.level > 0 && force_fallback_budget() > 0 && force_fallback_take()) { surface.state = TileState::Failed; surface.value = nullptr; surface.message = "forced (RG_TERRAIN_FORCE_FALLBACK)"; }
        if (surface.state != TileState::Ready || !surface.value) {
            if (key.level > 0) {
                // Render-only coarse level: a road surface that cannot be derived leaves the smoothed DEM (the
                // pre-2026-10-13 behaviour) instead of a hole in the view; physics (L0) still fails loudly.
                // The tile is remembered as a Fallback so it can be re-carved once the surface exists (heal_fallback_tiles).
                {
                    std::lock_guard<std::mutex> lk(carve_mutex_);
                    carve_[key] = ChunkCarve::Fallback;
                    fallback_tiles_[key] = tile;
                }
                std::fprintf(stderr, "RG_TERRAIN_FALLBACK tile=%s road_surface=%s state=%d message=%s\n", g2m::to_string(key).c_str(),
                             g2m::to_string(l2).c_str(), static_cast<int>(surface.state), surface.message.c_str());
                return Outcome<g2m::HeightTile>::ready(std::move(tile), sizeof(g2m::HeightTile));
            }
            return Outcome<g2m::HeightTile>::failed("road surface " + g2m::to_string(l2) + ": " + surface.message);
        }
        stream_trace::Scope trace(stream_trace::Apply, key.level);
        auto carved = std::make_shared<g2m::HeightTile>(*tile);
        surface.value->patch->apply(*carved);
        tile = std::move(carved);
        std::lock_guard<std::mutex> lk(carve_mutex_);
        carve_[key] = ChunkCarve::Carved;
    }
    return Outcome<g2m::HeightTile>::ready(std::move(tile), sizeof(g2m::HeightTile));
}

Outcome<WorldTerrain::RoadSurface> WorldTerrain::join_road_surface(ProductContext& ctx, const g2m::TileKey& l2) {
    // A nested product: joined if another worker is deriving it, run inline otherwise (never waits for
    // queued work), so the 25-odd L0 tiles of one L2 tile derive their roads once.
    g2m::world::detail::ErasedOutcome e = ctx.service().join_erased(
        {surface_kind_, l2.packed(), 0}, typeid(RoadSurface), [this, &ctx, l2]() {
            return g2m::world::detail::erase<RoadSurface>(produce_road_surface(ctx, l2));
        });
    Outcome<RoadSurface> out;
    out.state = e.state;
    out.value = std::static_pointer_cast<const RoadSurface>(e.value);
    out.message = std::move(e.message);
    out.bytes = e.bytes;
    return out;
}

std::shared_ptr<const WorldTerrain::RoadSurface> WorldTerrain::road_surface(const g2m::TileKey& key, Priority priority) {
    g2m::TileKey l2 = key;
    while (l2.level < 2) l2 = l2.parent();
    {
        std::lock_guard<std::mutex> lock(geometry_cache_mutex_);
        if (auto it = geometry_cache_.find(l2); it != geometry_cache_.end()) return it->second;
    }
    auto ticket = service_->product<RoadSurface>(
        surface_kind_, l2, priority, 0,
        [this](ProductContext& ctx, const g2m::TileKey& k) { return produce_road_surface(ctx, k); });
    if (!wait_ticket(ticket)) return nullptr;
    return ticket.value(); // null on Failed/Cancelled (produce_road_surface never reports Absent)
}

Outcome<WorldTerrain::RoadSurface> WorldTerrain::produce_road_surface(ProductContext& ctx, const g2m::TileKey& key) {
    {
        std::lock_guard<std::mutex> lock(geometry_cache_mutex_);
        if (auto it = geometry_cache_.find(key); it != geometry_cache_.end()) {
            return Outcome<RoadSurface>::ready(it->second, 4096);
        }
    }
    const auto publish_empty = [&]() {
        auto empty = std::make_shared<RoadSurface>();
        empty->patch = std::make_shared<RoadSurfacePatch>(g2m::RoadGeomTile{});
        std::lock_guard<std::mutex> lock(geometry_cache_mutex_);
        const auto it = geometry_cache_.emplace(key, std::move(empty)).first;
        return Outcome<RoadSurface>::ready(it->second, 4096);
    };

    // Never derive roads.geom on the drive path: a derive costs seconds and held the gate; a tile the store does not
    // hold drives on smoothed terrain instead (bake ahead with g2m_tiler).
    const Outcome<g2m::RoadGeomTile> fetched = [&] {
        stream_trace::Scope trace(stream_trace::RoadGeom, key.level);
        return ctx.road_geom(key, g2m::world::DerivePolicy::Never);
    }();
    if (fetched.state == TileState::NotBaked) {
        std::fprintf(stderr, "RG_ROAD_SURFACE unavailable key=%s reason=not_baked fallback=smoothed_terrain\n", g2m::to_string(key).c_str());
        return publish_empty();
    }
    if (fetched.state == TileState::Absent) {
        // Outside coverage, or "required dependency absent": complete-way profile fitting can reach outside
        // the local DEM. Missing optional road geometry must not discard valid terrain.
        if (fetched.message != "outside coverage") {
            std::fprintf(stderr, "RG_ROAD_SURFACE unavailable key=%s reason=required_dependency_absent fallback=smoothed_terrain\n", g2m::to_string(key).c_str());
        }
        return publish_empty();
    }
    if (fetched.state != TileState::Ready || !fetched.value) {
        if (fetched.message.find("deriver g2m.roads.geom: roads.geom: ") != std::string::npos) {
            // The deriver's own validation rejected this tile (deterministic, e.g. utm32n/2/452/5428
            // "reference endpoints" near Koenigstein, 2026-10-06). Retrying cannot succeed and blocked the
            // start-up gate for 30 s; degrade to smoothed terrain like a missing dependency.
            std::fprintf(stderr, "RG_ROAD_SURFACE unavailable key=%s reason=deriver_rejected message=%s fallback=smoothed_terrain\n", g2m::to_string(key).c_str(), fetched.message.c_str());
            return publish_empty();
        }
        std::fprintf(stderr, "RG_ROAD_SURFACE fetch_failed key=%s message=%s\n", g2m::to_string(key).c_str(), fetched.message.c_str());
        return Outcome<RoadSurface>::failed(fetched.message);
    }
    auto geometry = std::make_shared<g2m::RoadGeomTile>(*fetched.value); // completion below edits the profiles
    std::optional<stream_trace::Scope> complete_trace(std::in_place, stream_trace::RoadComplete, key.level);

    // The library's five-metre fit can exhaust its bounded projection solver
    // on kilometre-long noisy DEM stretches. Retry explicit numerical declines
    // at twenty metres with the SAME certified grade/curvature constraints.
    auto builder = g2m::RoadReferenceBuilder::make(geometry->source.graph);
    auto dependencies = g2m::road_dem_dependencies(geometry->source.graph, key.zone);
    std::vector<std::shared_ptr<const g2m::HeightTile>> dem_storage;
    std::vector<const g2m::HeightTile*> dem_tiles;
    std::vector<LevelledWay> levelled;   // unpaved ways with no served profile, levelled from their own polyline
    if (builder.ok() && dependencies.ok()) {
        bool complete = true;
        for (const auto& dependency : *dependencies) {
            const Outcome<g2m::world::RawTile> raw = ctx.raw_tile(dependency.layer, dependency.key);
            if (raw.state != TileState::Ready || !raw.value) { complete = false; break; }
            auto decoded = g2m::world::decode_height_tile_container(raw.value->container, dependency.layer, dependency.key);
            if (!decoded.tile) { complete = false; break; }
            dem_tiles.push_back(decoded.tile.get());
            dem_storage.push_back(std::move(decoded.tile));
        }
        if (complete) {
            auto dem = g2m::RoadDemSampler::make(dem_tiles);
            if (dem.ok()) complete_road_profiles(*geometry, *dem);
            if (dem.ok()) for (auto& entry : geometry->entries) {
                if (entry.profile || !entry.decline) continue;
                if (entry.decline->message.find("bounded solver") == std::string::npos &&
                    entry.decline->message.find("endpoint curvature") == std::string::npos) continue;
                g2m::RoadProfileLimits limits; limits.sample_spacing_m = 20; limits.max_iterations = 16384;
                limits.reference.allow_curvature_exceptions = true;
                auto profile = g2m::build_road_profile(*builder, *dem, key.zone, entry.way_id, entry.stretch, limits);
                if (profile.ok()) {
                    std::fprintf(stderr, "RG_ROAD_SURFACE retry_accepted way=%lld refs=%u:%u\n", static_cast<long long>(entry.way_id), entry.stretch.start_ref, entry.stretch.end_ref);
                    entry.profile = std::move(*profile); entry.decline.reset();
                }
            }
            if (dem.ok() && carve_unpaved_) levelled = level_declined_unpaved(*geometry, *dem);
        }
    }
    complete_trace.reset();
    auto surface = std::make_shared<RoadSurface>();
    surface->geometry = std::make_shared<const g2m::RoadGeomTile>(*geometry);
    {
        stream_trace::Scope patch_trace(stream_trace::RoadPatch, key.level);
        surface->patch = std::make_shared<RoadSurfacePatch>(*geometry, verge_drop_m_, separation_, carve_unpaved_, &levelled, deck_end_);
    }
    std::fprintf(stderr, "RG_ROAD_SURFACE key=%s accepted=%zu declined=%zu separated=%zu\n", g2m::to_string(key).c_str(), surface->patch->accepted, surface->patch->declined, surface->patch->separated);
    {
        std::lock_guard<std::mutex> lock(decks_mutex_);
        for (const auto& d : surface->patch->decks) published_decks_.try_emplace(std::tuple{d->way_id, static_cast<int>(std::round(d->start_station)), static_cast<int>(std::round(d->end_station))}, d);
    }
    std::lock_guard<std::mutex> lock(geometry_cache_mutex_);
    road_geometry_cache_.emplace(key, surface->geometry);
    const auto it = geometry_cache_.emplace(key, std::move(surface)).first;
    return Outcome<RoadSurface>::ready(it->second, 1 << 20);
}

std::shared_ptr<const g2m::RoadGraphTile> WorldTerrain::road_graph_tile(const g2m::TileKey& key,
                                                                       g2m::world::Priority priority) {
    {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        if (auto it = graph_cache_.find(key); it != graph_cache_.end()) return it->second;
    }
    auto ticket = service_->raw_tile(std::string(g2m::kRoadGraphLayer), key, priority);
    if (!wait_ticket(ticket)) return nullptr;
    std::shared_ptr<const g2m::RoadGraphTile> result;
    if (ticket.state() == g2m::world::TileState::Absent) {
        // The release has no such tile (outside coverage): an empty graph, like road_surface.
        auto empty = std::make_shared<g2m::RoadGraphTile>();
        empty->key = key;
        result = std::move(empty);
    } else if (ticket.state() == g2m::world::TileState::Ready) {
        const auto raw = ticket.value();
        auto container = g2m::parse_container(raw->container);
        if (!container.ok() || container.value().header.key != key || container.value().header.layer != g2m::kRoadGraphLayer) {
            std::fprintf(stderr, "RG_ROAD_GRAPH invalid_container key=%s\n", g2m::to_string(key).c_str());
            return nullptr;
        }
        auto body = g2m::decode_body(container.value().body);
        if (!body.ok()) return nullptr;
        auto graph = g2m::decode_road_graph(body.value());
        if (!graph.ok()) {
            std::fprintf(stderr, "RG_ROAD_GRAPH invalid_graph key=%s message=%s\n", g2m::to_string(key).c_str(), graph.error().message.c_str());
            return nullptr;
        }
        result = std::make_shared<g2m::RoadGraphTile>(std::move(graph.value()));
    } else {
        std::fprintf(stderr, "RG_ROAD_GRAPH fetch_failed key=%s message=%s\n", g2m::to_string(key).c_str(), ticket.message().c_str());
        return nullptr;
    }
    std::lock_guard<std::mutex> lock(graph_mutex_);
    return graph_cache_.emplace(key, std::move(result)).first->second;
}

std::vector<std::shared_ptr<const RoadDeck>> WorldTerrain::road_decks() {
    // Publication has its own brief lock: a physics tick must never wait for
    // seconds of background DEM/profile derivation on the service pool.
    std::lock_guard<std::mutex> lock(decks_mutex_);
    std::vector<std::shared_ptr<const RoadDeck>> result;
    for(const auto& [id,d]:published_decks_) {(void)id;result.push_back(d);}
    return result;
}

std::shared_ptr<const g2m::RoadGeomTile> WorldTerrain::cached_road_geometry_at(double easting,double northing) {
    auto key=g2m::tile_key_at(frame_->zone(),2,easting,northing);if(!key)return nullptr;
    // Opportunistic traffic: only what has been derived already, never a wait for a running derivation
    // (the cache lock is brief now - the derivation runs on the service pool).
    std::lock_guard<std::mutex> lock(geometry_cache_mutex_);
    auto it=road_geometry_cache_.find(*key);return it==road_geometry_cache_.end()?nullptr:it->second;
}

std::shared_ptr<const g2m::RoadGeomTile> WorldTerrain::road_geometry_at(double easting,double northing) {
    auto key=g2m::tile_key_at(frame_->zone(),2,easting,northing);if(!key) return nullptr;
    const auto surface=road_surface(*key,g2m::world::Priority::Render);
    return surface?surface->geometry:nullptr; // null geometry: no road tile there (uncovered / rejected)
}

g2m::world::RoadRibbonTile WorldTerrain::road_visual_tile(const g2m::TileKey& key,double lift) {
    const auto shared = road_visual_tile_shared(key, lift);
    return shared ? *shared : g2m::world::RoadRibbonTile{};
}

std::shared_ptr<const g2m::world::RoadRibbonTile> WorldTerrain::road_visual_tile_shared(
    const g2m::TileKey& key, double lift, int lod_step, RoadTileTimes* times) {
    // The initial physics residency square spans nine L2 route tiles. Keep that working set resident;
    // 64 MiB evicted neighbouring meshes while the loader was still stamping their L0 children.
    constexpr std::size_t kRouteMeshCacheBudget = 256u * 1024u * 1024u;
    lod_step = std::clamp(lod_step, 0, road_lod_steps());
    const RouteMeshKey cache_key{key, lift, lod_step};
    std::shared_future<std::shared_ptr<const g2m::world::RoadRibbonTile>> future;
    std::shared_ptr<std::promise<std::shared_ptr<const g2m::world::RoadRibbonTile>>> producer;
    {
        std::lock_guard<std::mutex> lock(route_mesh_cache_mutex_);
        const auto hit = route_mesh_cache_.find(cache_key);
        if (hit != route_mesh_cache_.end()) {
            ++route_mesh_cache_hits_;
            if (hit->second.future.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
                ++route_mesh_cache_waits_;
            route_mesh_cache_lru_.splice(route_mesh_cache_lru_.end(), route_mesh_cache_lru_, hit->second.lru);
            future = hit->second.future;
        } else {
            producer = std::make_shared<std::promise<std::shared_ptr<const g2m::world::RoadRibbonTile>>>();
            future = producer->get_future().share();
            route_mesh_cache_lru_.push_back(cache_key);
            route_mesh_cache_.emplace(cache_key,
                RouteMeshCacheEntry{future, std::prev(route_mesh_cache_lru_.end()), 0, false});
            ++route_mesh_cache_builds_;
        }
    }
    if (!producer) return future.get();

    try {
        const auto fetch_started = std::chrono::steady_clock::now();
        const auto geometry = road_geometry_at(key.min_easting() + 512, key.min_northing() + 512);
        if (times) times->fetch_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - fetch_started).count();
        // Per-build height tile memo: the build samples the ground hundreds of thousands of times over a handful of
        // tiles, and every height_tile_shared() call takes the cache mutex and bumps a shared refcount - the one
        // cache line all road worker threads fight over. The memo holds the tiles for this build (lock-free, local
        // to this call; the shared_ptrs keep them alive, the sampler only ever needs their raw pointers).
        std::vector<std::pair<g2m::TileKey, std::shared_ptr<const g2m::HeightTile>>> height_memo;
        const auto ground = [this, key, &height_memo](double e, double n) {
            return g2m::world::sample_height_bilinear(
                [this, &height_memo](const auto& height_key) -> const g2m::HeightTile* {
                    for (const auto& entry : height_memo)
                        if (entry.first == height_key) return entry.second.get();
                    auto tile = height_tile_shared(height_key).tile;
                    const g2m::HeightTile* raw = tile.get();
                    height_memo.emplace_back(height_key, std::move(tile));
                    return raw;
                },
                key.zone, 0, 0, e, n);
        };
        const auto build_started = std::chrono::steady_clock::now();
        g2m::world::RoadRibbonTile mesh;
        if (geometry) {
            // Road clearing tiers: every ribbon vertex carries its road's tier (RoadRibbonVertex::road_tier), null = 255.
            g2m::world::RoadRibbonOptions ribbon_options;
            if (road_tiers_) ribbon_options.road_tiers = &road_tiers_->map;
            if (lod_step > 0) g2m::world::apply_ribbon_lod(ribbon_options, *ribbon_lod_, lod_step);
            mesh = g2m::world::build_road_ribbons(*geometry, key, ground, lift, separation_, ribbon_options);
            append_route_surface_mesh(mesh, *geometry, key, ground, lift, separation_);
        } else {
            mesh.key = key;
        }
        if (const auto osm = source_osm_tile(key))
            append_standalone_path_mesh(mesh, *osm, key, ground, lift);
        resolve_surface_layers(mesh); // layers never overlap (surface_layers.h); after every layer is appended
        const auto build_elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - build_started).count();
        if (times) times->build_us = build_elapsed;
        auto immutable = std::make_shared<const g2m::world::RoadRibbonTile>(std::move(mesh));
        producer->set_value(immutable);

        const std::size_t bytes = immutable->vertices.capacity() * sizeof(g2m::world::RoadRibbonVertex) +
                                  immutable->indices.capacity() * sizeof(std::int32_t);
        std::lock_guard<std::mutex> lock(route_mesh_cache_mutex_);
        route_mesh_cache_build_microseconds_ += static_cast<std::uint64_t>(std::max<std::int64_t>(build_elapsed, 0));
        const auto built = route_mesh_cache_.find(cache_key);
        if (built != route_mesh_cache_.end()) {
            built->second.ready = true;
            built->second.bytes = bytes;
            route_mesh_cache_resident_bytes_ += bytes;
        }
        // Evict completed least-recently-used meshes until the retained geometry fits the budget. In-flight entries
        // are skipped; a temporary overage is allowed while callers build distinct tiles concurrently.
        while (route_mesh_cache_resident_bytes_ > kRouteMeshCacheBudget) {
            bool evicted = false;
            for (auto lru = route_mesh_cache_lru_.begin(); lru != route_mesh_cache_lru_.end(); ++lru) {
                const auto candidate = route_mesh_cache_.find(*lru);
                if (candidate == route_mesh_cache_.end()) {
                    route_mesh_cache_lru_.erase(lru);
                    evicted = true;
                    break;
                }
                if (!candidate->second.ready) continue;
                route_mesh_cache_resident_bytes_ -= candidate->second.bytes;
                route_mesh_cache_lru_.erase(candidate->second.lru);
                route_mesh_cache_.erase(candidate);
                evicted = true;
                break;
            }
            if (!evicted) break;
        }
        return immutable;
    } catch (...) {
        const auto failure = std::current_exception();
        try { producer->set_exception(failure); } catch (...) {}
        std::lock_guard<std::mutex> lock(route_mesh_cache_mutex_);
        const auto failed = route_mesh_cache_.find(cache_key);
        if (failed != route_mesh_cache_.end()) {
            route_mesh_cache_lru_.erase(failed->second.lru);
            route_mesh_cache_.erase(failed);
        }
        std::rethrow_exception(failure);
    }
}

std::shared_ptr<const g2m::OsmTile> WorldTerrain::source_osm_tile(const g2m::TileKey& key) {
    auto ticket=service_->source_osm(key,g2m::world::Priority::Render);
    if(!wait_ticket(ticket))return {};
    return ticket.value(); // null unless Ready
}

std::vector<Building> WorldTerrain::buildings_tile(const g2m::TileKey& key,double min_height,double fallback,double storey) {
    const auto osm=source_osm_tile(key);if(!osm)return {};
    // The raw DEM (not the carved one): buildings stand on the terrain, not on a road bed. The sampler hands
    // out raw pointers, so every tile it asks for is held here until the call ends.
    std::vector<std::shared_ptr<const g2m::HeightTile>> keep;
    return extract_buildings(*osm,key,min_height,fallback,storey,[this,key,&keep](double e,double n){
        return g2m::world::sample_height_bilinear([this,&keep](const auto& k)->const g2m::HeightTile*{
            std::shared_ptr<const g2m::HeightTile> tile;
            if(service_->height_layer()==g2m::kTerrainHeightLayer){
                auto ticket=service_->height(k,g2m::world::Priority::Render);
                if(!wait_ticket(ticket))return nullptr;
                tile=ticket.value();
            } else {
                auto ticket=service_->raw_tile(std::string(g2m::kTerrainHeightLayer),k,g2m::world::Priority::Render);
                if(!wait_ticket(ticket))return nullptr;
                const auto raw=ticket.value();
                if(!raw)return nullptr;
                tile=g2m::world::decode_height_tile_container(raw->container,g2m::kTerrainHeightLayer,k).tile;
            }
            if(!tile)return nullptr;
            keep.push_back(std::move(tile));
            return keep.back().get();
        },key.zone,0,0,e,n);
    });
}

const g2m::HeightTile* WorldTerrain::cached_height_tile(const g2m::TileKey& key) {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    const auto it=height_cache_.find(key);
    return it==height_cache_.end()?nullptr:it->second.get();
}

g2m::world::HeightTileFetchResult WorldTerrain::height_tile_shared(const g2m::TileKey& key, g2m::world::Priority priority) {
    g2m::world::HeightTileFetchFn fetch_fn = [this, priority](const g2m::TileKey& k) -> g2m::world::HeightTileFetchResult {
        // The carved tile is a service product: the raw DEM, the smoothing and the road patch run on the
        // service's pool, this caller (a physics loader or render worker) only waits on the ticket.
        auto ticket = service_->product<g2m::HeightTile>(
            height_kind_, k, priority, 0,
            [this](g2m::world::ProductContext& ctx, const g2m::TileKey& tk) { return produce_height(ctx, tk); });
        if (!wait_ticket(ticket)) return g2m::world::HeightTileFetchResult{g2m::Status::Internal, nullptr};
        switch (ticket.state()) {
            case g2m::world::TileState::Ready: {
                auto tile = ticket.value();
                if (tile) return g2m::world::HeightTileFetchResult{g2m::Status::Ok, std::move(tile)};
                return g2m::world::HeightTileFetchResult{g2m::Status::Internal, nullptr};
            }
            case g2m::world::TileState::Absent:
                return g2m::world::HeightTileFetchResult{g2m::Status::NotFound, nullptr};
            default:
                std::fprintf(stderr, "RG_TERRAIN_FETCH failed key=%s message=%s\n", g2m::to_string(k).c_str(), ticket.message().c_str());
                return g2m::world::HeightTileFetchResult{g2m::Status::Internal, nullptr};
        }
    };

    bool was_cache_hit = false;
    g2m::world::HeightTileFetchResult out = g2m::world::fetch_height_tile_cached(cache_mutex_, height_cache_, key, fetch_fn, &was_cache_hit);
    if (was_cache_hit) {
        std::lock_guard<std::mutex> lk(stats_mutex_);
        ++stats_.cache_hits;
    }
    return out;
}

const g2m::HeightTile* WorldTerrain::height_tile(const g2m::TileKey& key) {
    g2m::world::HeightTileFetchResult result = height_tile_shared(key);
    return result.tile.get();
}

ChunkCarve WorldTerrain::tile_carve(const g2m::TileKey& key) const {
    std::lock_guard<std::mutex> lk(carve_mutex_);
    const auto it = carve_.find(key);
    return it == carve_.end() ? ChunkCarve::NotCarved : it->second;
}

std::size_t WorldTerrain::fallback_tile_count() const {
    std::lock_guard<std::mutex> lk(carve_mutex_);
    return fallback_tiles_.size();
}

std::size_t WorldTerrain::heal_fallback_tiles() {
    std::vector<std::pair<g2m::TileKey, std::shared_ptr<const g2m::HeightTile>>> todo;
    {
        std::lock_guard<std::mutex> lk(carve_mutex_);
        todo.assign(fallback_tiles_.begin(), fallback_tiles_.end());
    }
    std::size_t healed = 0;
    for (const auto& [key, uncarved] : todo) {
        // The road surface is joined/derived through the service again: a transient failure that made the tile a
        // fallback is retried here, a deterministic one stays a fallback (and is reported by fallback_tile_count).
        const auto surface = road_surface(key, Priority::Render);
        if (!surface || !surface->patch) continue;
        auto carved = std::make_shared<g2m::HeightTile>(*uncarved);
        surface->patch->apply(*carved);
        {
            std::lock_guard<std::mutex> lk(cache_mutex_);
            const auto it = height_cache_.find(key);
            if (it != height_cache_.end()) {
                // The old tile stays alive: a chunk build may still hold a raw pointer from height_tile().
                retired_tiles_.push_back(it->second);
                it->second = carved;
            } else {
                height_cache_.emplace(key, carved);
            }
        }
        {
            std::lock_guard<std::mutex> lk(carve_mutex_);
            carve_[key] = ChunkCarve::Carved;
            fallback_tiles_.erase(key);
        }
        ++healed;
    }
    return healed;
}

void WorldTerrain::road_bed_points(double e0, double e1, double n0, double n1, int stride,
                                   std::vector<std::array<double, 3>>& out) {
    std::vector<std::shared_ptr<const RoadSurface>> surfaces;
    {
        std::lock_guard<std::mutex> lock(geometry_cache_mutex_);
        for (const auto& [key, surface] : geometry_cache_) {
            const double ke = static_cast<double>(key.min_easting()), kn = static_cast<double>(key.min_northing());
            const double size = static_cast<double>(key.size_m());
            if (ke > e1 || ke + size < e0 || kn > n1 || kn + size < n0) continue;
            if (surface && surface->patch) surfaces.push_back(surface);
        }
    }
    for (const auto& surface : surfaces) {
        std::vector<std::array<double, 3>> all;
        surface->patch->bed_points(all, stride);
        for (const auto& p : all)
            if (p[0] >= e0 && p[0] <= e1 && p[1] >= n0 && p[1] <= n1) out.push_back(p);
    }
}

void WorldTerrain::build_static_view(double cam_x, double cam_y, std::vector<RenderChunk>& out) {
    const unsigned hw = std::thread::hardware_concurrency();
    const unsigned threads = hw == 0 ? 4u : std::min(hw, 8u);
    const std::shared_ptr<const g2m::RenderRoadLod> road_lod = render_road_lod();
    if (render_classes_disabled_) {
        build_static_view_from_lookup(cam_x, cam_y, lod_params_, static_cast<double>(frame_->e0_m()),
                                      static_cast<double>(frame_->n0_m()), &world_terrain_lookup, this, threads, out,
                                      g2m::world::ClassLookup{}, road_surfaces_);
        return;
    }
    if (served_terrain_class_) {
        build_static_view_from_lookup(cam_x, cam_y, lod_params_, static_cast<double>(frame_->e0_m()),
                                      static_cast<double>(frame_->n0_m()), &world_terrain_lookup, this, threads, out,
                                      g2m::world::ClassLookup{}, road_surfaces_, nullptr,
                                      g2m::world::TerrainClassLookup{&world_terrain_class_lookup, this, road_lod.get()});
        return;
    }
    build_static_view_from_lookup(cam_x, cam_y, lod_params_, static_cast<double>(frame_->e0_m()),
                                  static_cast<double>(frame_->n0_m()), &world_terrain_lookup, this, threads, out,
                                  g2m::world::ClassLookup{&world_terrain_road_class_lookup, this, road_lod.get()},
                                  road_surfaces_);
}

void WorldTerrain::set_render_road_lod(std::shared_ptr<const g2m::RenderRoadLod> lod) {
    std::lock_guard<std::mutex> lock(road_lod_mutex_);
    road_lod_ = std::move(lod);
}

std::shared_ptr<const g2m::RenderRoadLod> WorldTerrain::render_road_lod() const {
    std::lock_guard<std::mutex> lock(road_lod_mutex_);
    return road_lod_;
}

TerrainViewSource WorldTerrain::view_source() {
    TerrainViewSource source;
    source.params = lod_params_;
    source.e0 = static_cast<double>(frame_->e0_m());
    source.n0 = static_cast<double>(frame_->n0_m());
    source.lookup = &world_terrain_lookup;
    source.ctx = this;
    source.road_lod = render_road_lod();
    if (render_classes_disabled_) {
        // No route colour window: the underlying terrain keeps its natural material; route surfaces are separate
        // streamed geometry. Physics still fetches the served class tiles through HeightTileSharedFetch.
    } else if (served_terrain_class_) {
        // Takes precedence over class_lookup in g2m::world::build_one_chunk; class_lookup stays unset so the OSM
        // road raster (and its src.osm fetches) is not run for render.
        source.terrain_classes = g2m::world::TerrainClassLookup{&world_terrain_class_lookup, this, source.road_lod.get()};
    } else {
        source.class_lookup = g2m::world::ClassLookup{&world_terrain_road_class_lookup, this, source.road_lod.get()};
    }
    source.colour = chunk_colour_hook(road_surfaces_, field_colours_);
    source.carve_state = &world_terrain_carve_state;
    return source;
}

g2m::world::RoadSegmentsResult WorldTerrain::road_segments_shared(const g2m::TileKey& key, g2m::world::Priority priority) {
    g2m::world::RoadSegmentsFetchFn fetch_fn = [this, priority](const g2m::TileKey& k) -> g2m::world::RoadSegmentsResult {
        if (road_tiers_) {
            // Road clearing tiers: the service's own road_segments product is extracted without a tier map, so the same
            // pure extraction (identical order and fields) is run here on the decoded g2m.src.osm tile with the tier
            // rules; RoadSegment::tier is the only difference. The service caches the OSM tile.
            auto osm = service_->source_osm(k, priority);
            if (!wait_ticket(osm)) return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Failed, nullptr};
            if (osm.state() == g2m::world::TileState::Ready) {
                const auto tile = osm.value();
                return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Ok,
                    std::make_shared<const std::vector<g2m::RoadSegment>>(g2m::extract_road_segments(
                        tile->data, service_->frame().zone(), g2m::RoadStyle::default_style(), &road_tiers_->map))};
            }
            if (osm.state() == g2m::world::TileState::Absent)
                return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Absent,
                    std::make_shared<const std::vector<g2m::RoadSegment>>()};
            std::fprintf(stderr,
                         "WorldTerrain::road_segments_shared: g2m.src.osm fetch/decode failed (tile %s) - "
                         "reporting no roads for this tile\n",
                         g2m::to_string(k).c_str());
            return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Failed, nullptr};
        }
        auto ticket = service_->road_segments(k, priority);
        if (!wait_ticket(ticket)) return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Failed, nullptr};
        switch (ticket.state()) {
            case g2m::world::TileState::Ready: {
                const auto tile = ticket.value();
                // Aliases the tile: the segment list lives as long as any holder of the result.
                return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Ok,
                    std::shared_ptr<const std::vector<g2m::RoadSegment>>(tile, &tile->segments)};
            }
            case g2m::world::TileState::Absent:
                return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Absent,
                    std::make_shared<const std::vector<g2m::RoadSegment>>()};
            default:
                std::fprintf(stderr,
                             "WorldTerrain::road_segments_shared: g2m.src.osm fetch/decode failed (tile %s) - "
                             "reporting no roads for this tile\n",
                             g2m::to_string(k).c_str());
                return g2m::world::RoadSegmentsResult{g2m::world::RoadFetchStatus::Failed, nullptr};
        }
    };

    bool was_cache_hit = false;
    g2m::world::RoadSegmentsResult out = g2m::world::fetch_road_segments_cached(osm_cache_mutex_, osm_cache_, key, fetch_fn, &was_cache_hit);
    if (was_cache_hit) {
        osm_cache_hits_.fetch_add(1, std::memory_order_relaxed);
    } else if (out.status == g2m::world::RoadFetchStatus::Failed) {
        osm_fail_.fetch_add(1, std::memory_order_relaxed);
    } else {
        osm_ok_.fetch_add(1, std::memory_order_relaxed);
    }
    return out;
}

std::shared_ptr<const std::vector<g2m::RoadSegment>> WorldTerrain::road_segments(const g2m::TileKey& key) {
    g2m::world::RoadSegmentsResult result = road_segments_shared(key);
    if (result.segments) return result.segments;
    static const auto kNoRoads = std::make_shared<const std::vector<g2m::RoadSegment>>();
    return kNoRoads; // Failed: "no roads" is a valid, non-fatal answer for the render path
}

std::shared_ptr<const g2m::TerrainClassTile> WorldTerrain::terrain_class_tile(
    const g2m::TileKey& key, g2m::world::Priority priority) {
    if (key.level == 0) {
        std::lock_guard<std::mutex> lock(physics_class_overlay_mutex_);
        const auto hit = physics_class_overlay_cache_.find(key);
        if (hit != physics_class_overlay_cache_.end()) return hit->second;
    }
    std::shared_ptr<const g2m::TerrainClassTile> base;
    if (render_classes_disabled_ && key.level == 0) {
        // Explicit route geometry is the material source. Re-deriving a separate carved class raster duplicates
        // road work and can retain route material outside the visible meshes. Unknown resolves to off-road.
        auto natural = std::make_shared<g2m::TerrainClassTile>();
        natural->reset(key);
        base = std::move(natural);
    } else {
        base = service_->peek_terrain_class(key);
    }
    if (!base) {
        auto ticket = service_->terrain_class(key, priority);
        if (!wait_ticket(ticket)) return nullptr;
        switch (ticket.state()) {
            case g2m::world::TileState::Ready:
                base = ticket.value();
                break;
            case g2m::world::TileState::Absent:
                return nullptr; // outside coverage: no class data
            default:
                std::fprintf(stderr,
                             "WorldTerrain::terrain_class_tile: g2m.terrain.class fetch/derive failed (tile %s) - "
                             "this chunk has no class data\n",
                             g2m::to_string(key).c_str());
                return nullptr;
        }
    }
    if (!base || key.level != 0) return base;

    // The served terrain-class product classifies roadbeds and landcover, while explicit unpaved, sidewalk and
    // cycleway strips are constructed from the same RoadGeomTile cross-sections as the visible route mesh. Project
    // those exact triangles onto the integer-metre physics lattice so their wheel material follows the visible strip.
    auto stamped = std::make_shared<g2m::TerrainClassTile>(*base);
    const auto l2 = key.parent().parent();
    const auto route_mesh = road_visual_tile_shared(l2, 0.0);
    // A road-geometry fetch can transiently fail while its class product is already available. Do not memoize that
    // incomplete overlay: a later physics fetch can retry geometry and will then align the class to the visible mesh.
    if (!route_mesh || route_mesh->indices.empty()) return base;
    const auto ground = [this, l2, priority](double e, double n) {
        return g2m::world::sample_height_bilinear(
            [this, priority](const auto& height_key) {
                return height_tile_shared(height_key, priority).tile.get();
            }, l2.zone, 0, 0, e, n);
    };
    stamp_route_surface_classes(*stamped, *route_mesh, ground);
    {
        std::lock_guard<std::mutex> lock(physics_class_overlay_mutex_);
        const auto [it, inserted] = physics_class_overlay_cache_.emplace(key, stamped);
        if (!inserted) return it->second;
    }
    return stamped;
}

WorldTerrain::FetchStats WorldTerrain::fetch_stats() const {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    return stats_;
}

WorldTerrain::RouteMeshCacheStats WorldTerrain::route_mesh_cache_stats() const {
    std::lock_guard<std::mutex> lock(route_mesh_cache_mutex_);
    return RouteMeshCacheStats{route_mesh_cache_hits_, route_mesh_cache_builds_, route_mesh_cache_waits_,
                               route_mesh_cache_build_microseconds_, route_mesh_cache_resident_bytes_};
}

WorldTerrain::OsmFetchStats WorldTerrain::osm_fetch_stats() const {
    return OsmFetchStats{osm_ok_.load(std::memory_order_relaxed), osm_fail_.load(std::memory_order_relaxed),
                          osm_cache_hits_.load(std::memory_order_relaxed)};
}


// ---- Railways (RACE-028) ----
std::shared_ptr<const g2m::RailGeomTile> WorldTerrain::rail_tile(const g2m::TileKey& key, g2m::world::Priority priority) {
    if (!rail_served_) return nullptr;
    auto ticket = service_->rail_geom(key, priority);
    if (!wait_ticket(ticket)) return nullptr;
    if (ticket.state() == g2m::world::TileState::Absent) {
        auto empty = std::make_shared<g2m::RailGeomTile>();
        empty->key = key;
        return empty;
    }
    if (ticket.state() != g2m::world::TileState::Ready) {
        std::fprintf(stderr, "RG_RAIL fetch_failed key=%s message=%s\n", g2m::to_string(key).c_str(), ticket.message().c_str());
        return nullptr;
    }
    return ticket.value();
}

// ---- Field polygons (fields plan F1) ----
std::shared_ptr<const g2m::FieldTile> WorldTerrain::field_tile(const g2m::TileKey& key, g2m::world::Priority priority) {
    if (!fields_served_) return nullptr;
    auto ticket = service_->fields(key, priority);
    if (!wait_ticket(ticket)) return nullptr;
    if (ticket.state() == g2m::world::TileState::Absent) {
        auto empty = std::make_shared<g2m::FieldTile>();
        empty->key = key;
        return empty;
    }
    if (ticket.state() != g2m::world::TileState::Ready) {
        std::fprintf(stderr, "RG_FIELDS fetch_failed key=%s message=%s\n", g2m::to_string(key).c_str(), ticket.message().c_str());
        return nullptr;
    }
    return ticket.value();
}

void WorldTerrain::set_rail_config(std::shared_ptr<const RailConfig> config) {
    std::lock_guard<std::mutex> lock(rail_mutex_);
    rail_config_ = std::move(config);
}

std::shared_ptr<const RailConfig> WorldTerrain::rail_config() const {
    std::lock_guard<std::mutex> lock(rail_mutex_);
    return rail_config_;
}

std::vector<std::shared_ptr<const RoadDeck>> WorldTerrain::rail_decks_near(double easting, double northing, double radius_m) {
    std::vector<std::shared_ptr<const RoadDeck>> result;
    const auto config = rail_config();
    if (!rail_served_ || !config || !config->collision_enabled) return result;
    constexpr double kTile = 1024.0;
    constexpr double kPieceReachM = 600.0; // a piece reaches up to 512 m (+ one segment) past the tile that owns it
    const double reach = radius_m + kPieceReachM;
    const int x0 = static_cast<int>(std::floor((easting - reach) / kTile)), x1 = static_cast<int>(std::floor((easting + reach) / kTile));
    const int y0 = static_cast<int>(std::floor((northing - reach) / kTile)), y1 = static_cast<int>(std::floor((northing + reach) / kTile));
    const auto now = std::chrono::steady_clock::now();
    const double e0 = frame_->e0_m(), n0 = frame_->n0_m();
    const RailGroundFn ground = [this, e0, n0](double e, double n) { return service_->surface_height_exact(e - e0, n - n0); };
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const g2m::TileKey key{frame_->zone(), 2, x, y};
            if (!key.valid()) continue;
            auto& entry = rail_deck_tiles_[key];
            if (!entry.final_ && now >= entry.retry_at) {
                auto tile = service_->peek_rail_geom(key);
                if (!tile) {
                    // Ask in the background (a dropped ticket would withdraw the interest, so the entry keeps it).
                    const auto state = entry.ticket ? entry.ticket.state() : g2m::world::TileState::Cancelled;
                    if (state == g2m::world::TileState::Absent) {
                        entry.final_ = true;
                    } else if (state != g2m::world::TileState::Pending) {
                        entry.ticket = service_->rail_geom(key, g2m::world::Priority::Prefetch);
                        entry.retry_at = now + std::chrono::milliseconds(250);
                    }
                } else {
                    int unknown = 0;
                    auto meshes = build_rail_deck_meshes(*tile, *config, ground, &unknown);
                    int bridge_pieces = 0;
                    for (const auto& p : tile->pieces) bridge_pieces += (p.flags & g2m::kRailBridge) != 0 && (p.flags & (g2m::kRailTunnel | g2m::kRailDeclined)) == 0;
                    if (bridge_pieces > 0 && (entry.attempts < 20 || entry.attempts % 12 == 0 || unknown == 0)) {
                        int spans = 0, dropped = 0;
                        for (const auto& m : meshes) { spans += m.spans; dropped += m.spans_dropped; }
                        std::fprintf(stderr, "RG_RAIL decks key=%s bridge_pieces=%d decks=%zu spans_kept=%d spans_dropped=%d unknown_ground_spans=%d attempt=%d\n",
                                     g2m::to_string(key).c_str(), bridge_pieces, meshes.size(), spans, dropped, unknown, entry.attempts + 1);
                    }
                    entry.decks.clear();
                    for (auto& m : meshes) {
                        auto deck = std::make_shared<RoadDeck>();
                        deck->way_id = -m.way_id;
                        deck->start_ref = 0;
                        deck->start_station = static_cast<double>(m.piece);
                        deck->end_station = static_cast<double>(m.piece) + 1.0;
                        deck->min_easting = m.min_easting;
                        deck->max_easting = m.max_easting;
                        deck->min_northing = m.min_northing;
                        deck->max_northing = m.max_northing;
                        deck->land_class = g2m::LandClass::PavedRoad;
                        deck->mesh.origin[0] = m.origin_e;
                        deck->mesh.origin[1] = m.origin_n;
                        deck->mesh.origin[2] = 0.0;
                        deck->mesh.positions = std::move(m.positions);
                        deck->mesh.indices = std::move(m.indices);
                        entry.decks.push_back(std::move(deck));
                    }
                    // Ground tiles still loading (unknown heights under a deck): look again in a second, a few times.
                    ++entry.attempts;
                    const double retry_s = rail_deck_retry_delay_s(entry.attempts, unknown);
                    if (retry_s <= 0.0) {
                        entry.final_ = true;
                        entry.ticket = {};
                    } else {
                        entry.retry_at = now + std::chrono::milliseconds(static_cast<long long>(retry_s * 1000.0));
                    }
                }
            }
            for (const auto& d : entry.decks) result.push_back(d);
        }
    }
    return result;
}

} // namespace rg
