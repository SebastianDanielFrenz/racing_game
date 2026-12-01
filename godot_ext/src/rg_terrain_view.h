// godot_ext/src/rg_terrain_view.h — RgTerrainView: the Godot-facing seam for
// rg::WorldTerrain (PLAN.md R2.1). Mirrors RgSimulation's own shape (a Node
// exposing engine-neutral state to GDScript, all rg::/g2m:: types confined
// to this .h/.cpp pair) but for STATIC preview terrain rather than a
// running physics sim: load_preview() opens a WorldTerrain from a
// world_config.json path, runs one LOD chunk selection
// (rg::WorldTerrain::build_static_view) and queues every resulting
// rg::RenderChunk for upload; _process() drains that queue a few chunks per
// frame via the low-level RenderingServer (mesh_create/
// mesh_add_surface_from_arrays/instance_create2/instance_set_transform) so
// a large chunk set (hundreds of meshes, PLAN.md R2.1's own LOD-distance
// measurement) never stalls a single frame.
//
// Engine-neutral rule (PLAN.md 11.1, repo CLAUDE.md): every RenderChunk's
// mesh/LOD-selection LOGIC lives in rg_core (rg::WorldTerrain,
// build_static_view_from_lookup) - this class only reads the already-built
// RenderChunk arrays and hands them to Godot's RenderingServer. No Jolt/g2m
// decode/LOD-selection code runs anywhere in this file.
//
// RID lifetime: every RID this class creates (one mesh + one instance per
// chunk) is tracked in mesh_rids_/instance_rids_ and freed in
// free_all_uploaded() - called from both the destructor and the start of
// load_preview() (a second load_preview() call replaces the previous
// preview instead of leaking it), so a full editor-quit/headless-exit run
// leaves zero RenderingServer RIDs alive (PLAN.md R2.1 smoke-test
// acceptance: "0 RID leaks").
//
// Streaming (R2.2 R8): load_preview() also creates an rg::TerrainViewStreamer
// (Godot-free, rg_core) seeded with the preview's chunk set. update_focus()
// (called by GDScript every frame with the car's / camera's session-local XY)
// forwards to it; apply_diff() (run from _process) takes a ready diff,
// appends its adds to the upload queue, uploads within upload_budget_ms per
// frame (steady clock), and only once the LAST add is uploaded starts freeing
// the removed chunks' RIDs - under the same per-frame budget (a diff's
// ~100-200 frees cost 4-9 ms in one frame otherwise, measured) - and commits
// the diff back to the streamer after the last one - the streamer header's
// ordering contract, so a chunk swap never opens a hole (overlap only).
// chunks_/mesh_rids_/instance_rids_ stay index-aligned: adds are appended
// (uploaded prefix == RID arrays), removals swap-remove all three at once
// (only ever with the whole queue uploaded and no new diff taken until the
// last removal), index_of_ maps key -> index.
#pragma once
#include <tuple>

#include "rg/field_raster_census.h"
#include "rg/crop_looks.h"
#include "rg/field_geometry.h"
#include "rg/field_raster_config.h"
#include "rg/field_raster_streamer.h"
#include "rg/field_streamer.h"
#include "rg/lod_settings.h"
#include "rg/synthetic_terrain.h"
#include "rg/terrain_render.h"
#include "rg/terrain_stream.h"
#include "rg/terrain_view_streamer.h"
#include "rg/view_build_progress.h"
#include "rg/world_terrain.h"
#include "terrain_surface_pack.h"

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace rg_godot {

class RgSimulation; // initialize_shared()

class RgTerrainView : public godot::Node3D {
    GDCLASS(RgTerrainView, godot::Node3D)

public:
    RgTerrainView() = default;
    ~RgTerrainView() override;

    // Opens its OWN rg::WorldTerrain from a world_config.json ABSOLUTE path
    // (the GDScript caller resolves res:// -> filesystem path itself, same
    // "no Godot resource-path convention leaks into rg_core" rule as
    // RgSimulation::initialize's own vehicle/surface JSON paths). Returns
    // false and sets get_last_error() on failure (a malformed config, a
    // store that fails to open) instead of letting rg::WorldTerrain::open's
    // std::string* err cross the GDExtension boundary as anything but a
    // godot::String. Use this for a standalone preview (no running Session,
    // e.g. --terrain-preview); use initialize_shared() below once a
    // RgSimulation is running in terrain mode, so the decoded tiles are not
    // fetched/decoded twice.
    bool initialize(const godot::String& world_config_absolute_path);
    godot::Dictionary get_road_visual_tile(int x,int y,double lift_m,double line_width_m,int lod_step);
    godot::Dictionary get_road_lod() const;
    godot::Dictionary get_building_tile(int x,int y,double min_height,double fallback_height,double storey_height);
    godot::Dictionary get_building_mesh_tile(int x,int y,double min_height,double fallback_height,double storey_height,double skyline_height);
    // Railways (RACE-028): the mesh of one level-2 tile (vertices/normals in Godot axes, colours, clockwise indices,
    // origin_session) - empty when the world has no rail layer; get_rail_info() = {enabled, view_distance_m}.
    godot::Dictionary get_rail_tile(int x,int y);
    godot::Dictionary get_rail_info() const;
    // The world config's view_stream.drone_lead (true without a real-world terrain): the drone's render focus leads.
    bool get_drone_lead() const;

    // R2.2 R7: reuses `sim`'s Session-owned WorldTerrain (render and physics
    // share the same decoded tiles since R4) instead of opening/decoding a
    // second copy. Frees any previously uploaded preview (own or shared)
    // first, same as initialize(). Returns false and sets get_last_error()
    // if `sim` is null or has no terrain-mode Session yet (call this only
    // once RgSimulation::get_init_status()'s state is "ready", or after
    // RgSimulation::is_terrain_mode() is true). get_spawn_x()/get_spawn_y()
    // are NOT populated by this path (WorldTerrain carries no spawn point of
    // its own - read RgSimulation::get_render_origin_session() /
    // world().get_pose(chassis) instead); both stay 0.0. Callable again
    // after release() (or after another initialize()/initialize_shared()
    // call, which tears down the previous one first).
    bool initialize_shared(RgSimulation* sim);

    // Frees every uploaded chunk and drops the WorldTerrain (owned or
    // shared) - for a world switch (terrain -> flat, or reloading a
    // different terrain). initialize()/initialize_shared() may be called
    // again afterward; this method itself is also safe to call again
    // (idempotent no-op once already released).
    void release();

    // The world_config.json's own spawn point, expressed session-local
    // (WorldConfig::Spawn::e/n minus WorldConfig::UtmOrigin::e0/n0 -
    // exactly load_preview()'s own (spawn_x, spawn_y) convention) - cached
    // at initialize() time so GDScript callers (main.gd's --terrain-preview
    // branch) don't have to re-parse world_config.json themselves just to
    // find a reasonable load_preview()/set_render_origin() point. 0.0 before
    // a successful initialize().
    [[nodiscard]] double get_spawn_x() const { return spawn_x_session_; }
    [[nodiscard]] double get_spawn_y() const { return spawn_y_session_; }

    // Selects the LOD chunk set around (spawn_x, spawn_y) - SESSION-LOCAL
    // metres (x east of e0, y north of n0), i.e. WorldConfig::Spawn::e/n
    // minus WorldConfig::UtmOrigin::e0/n0 - via
    // rg::WorldTerrain::build_static_view, and queues every chunk for
    // per-frame upload (_process). Frees any previously uploaded chunks
    // first (a second call replaces the preview, never leaks the old one).
    // Returns false + sets get_last_error() if initialize() was not called
    // successfully first. Records get_last_build_time_ms() (the
    // build_static_view wall time alone, not upload). Since R8 the selection
    // runs through a fresh rg::TerrainViewStreamer's build_initial (the same
    // chunk set and order), which then streams from update_focus() on.
    bool load_preview(float spawn_x, float spawn_y);
    // Same selection as load_preview but built on a worker (the first build derives every coarse LOD tile and takes
    // minutes on a cold store): returns at once; poll_preview() every frame gives {state: building|ready|error|idle,
    // done, total (chunks), message}; the chunks are queued for upload when the poll first reports "ready". Streaming
    // (update_focus) is ignored while building. A second call, load_preview, release() or destruction waits for a
    // running build (it cannot be cancelled).
    bool begin_preview(float spawn_x, float spawn_y);
    godot::Dictionary poll_preview();
    // Headless benchmark scene (C9): drops any terrain, then streams rg::SyntheticTerrain (rolling hills, no map store)
    // exactly like load_preview + update_focus stream a real world (same LodParams defaults; max_distance_m > 0
    // overrides). The terrain-only queries (bed/ground checks, road and building tiles, decks, heal) see no terrain.
    bool load_synthetic_preview(double spawn_x, double spawn_y, double max_distance_m);

    // The session-local (E - E0, N - N0, U) point every queued/uploaded
    // chunk's instance transform is currently expressed relative to (PLAN.md
    // 11.3 floating origin / PLAN.md R2.1: "render_origin = spawn snapped to
    // integer metres"). `session_origin`'s x/y/z fields hold the RAW
    // session-frame components (east, north, up) - NOT yet permuted into
    // Godot's own x/y/z axes; the permutation happens once, uniformly, in
    // chunk_instance_transform() below (see .cpp), the same fixed Z-up ->
    // Y-up basis frame_convert.h's iso_to_godot_transform already applies
    // for the chassis/ground in rg_simulation.cpp. Re-transforms every
    // already-uploaded instance immediately (so calling this after
    // load_preview() still moves the whole preview consistently); does NOT
    // rebuild meshes or re-run LOD selection.
    void set_render_origin(godot::Vector3 session_origin);

    [[nodiscard]] godot::String get_last_error() const { return last_error_; }
    [[nodiscard]] std::int64_t get_chunk_count() const { return static_cast<std::int64_t>(chunks_.size()); }
    [[nodiscard]] std::int64_t get_uploaded_chunk_count() const { return static_cast<std::int64_t>(next_upload_index_); }
    // Every queued chunk is uploaded AND no streaming diff is half-applied.
    [[nodiscard]] bool is_fully_uploaded() const { return next_upload_index_ >= chunks_.size() && !diff_in_progress_; }
    [[nodiscard]] std::int64_t get_total_vertex_count() const;
    [[nodiscard]] double get_last_build_time_ms() const { return last_build_time_ms_; }
    // Wall time spent inside RenderingServer upload calls across every chunk
    // uploaded so far this preview (sum of per-chunk times, not wall-clock
    // elapsed across frames - PLAN.md R2.1's own "per-chunk upload
    // microseconds" measurement, accumulated).
    [[nodiscard]] double get_total_upload_time_ms() const { return total_upload_time_ms_; }

    // Count budget for the INITIAL preview load only (a loading phase: 8
    // chunks/frame drains the ~488-chunk preview in ~60 frames).
    void set_upload_budget_per_frame(std::int64_t chunks_per_frame);
    [[nodiscard]] std::int64_t get_upload_budget_per_frame() const { return upload_budget_per_frame_; }
    // Time budget for streamed diffs (R8): per frame, uploads and then
    // removals continue while less than this many milliseconds (steady
    // clock) have been spent in this frame's apply_diff - always at least one
    // upload or removal, so a diff always makes progress. Default 0.8 ms.
    void set_upload_budget_ms(double budget_ms);
    [[nodiscard]] double get_upload_budget_ms() const { return upload_budget_ms_; }

    // R8: the render LOD focus (session-local metres - the car, or the fly
    // camera via godot_to_session). Call every frame; cheap and non-blocking
    // (rg::TerrainViewStreamer::update_focus). No-op before load_preview().
    void update_focus(double session_x, double session_y);
    // The same with the car's velocity (session frame, m/s) and its actual
    // position (ref_x, ref_y; the focus leads it, see rg/render_focus.h): the
    // streamer orders each diff's adds by what the car reaches first, and the
    // upload budget grows with the speed. Call instead of update_focus.
    void update_focus_moving(double session_x, double session_y, double vx, double vy, double ref_x, double ref_y);
    // In-game LOD settings (rg/lod_settings.h; RgShell.get_lod_choice()): {view_distance_m, terrain_detail,
    // road_detail, map_detail}. Kept across release()/initialize and applied at every load_preview; while streaming,
    // the streamer reselects at once and rebuilds only the chunk levels whose road-class LOD changed (swapped in place).
    void set_view_lod(const godot::Dictionary& choice);
    // Adaptive upload budget (default on): base upload_budget_ms (0.8) with
    // nothing pending, rising to upload_budget_max_ms (3.0) with the backlog
    // and the speed (rg::adaptive_upload_budget_ms). Off = the fixed budget.
    void set_upload_adaptive(bool enabled) { upload_adaptive_ = enabled; }
    [[nodiscard]] bool get_upload_adaptive() const { return upload_adaptive_; }
    void set_upload_budget_max_ms(double budget_ms);
    // The highest LOD level whose heights are carved with the road surface
    // (0..2, default 2; 0 = the old behaviour: only L0 is carved). Call right
    // after initialize()/initialize_shared(), BEFORE load_preview - chunks
    // already built keep the carve they were built with. A/B measurement.
    void set_carve_max_level(std::int64_t level);
    [[nodiscard]] std::int64_t get_carve_max_level() const;
    [[nodiscard]] double get_upload_budget_max_ms() const { return upload_budget_max_ms_; }
    // {l0_ahead_m, l1_ahead_m, l2_ahead_m, l3_ahead_m}: how far from
    // (px, py) (session-local) along (dx, dy) the UPLOADED ground is covered
    // by chunks of level <= k (rg::lod_coverage_ahead, 4 m steps, 3 km).
    [[nodiscard]] godot::Dictionary get_lod_coverage(double px, double py, double dx, double dy) const;
    // The visible surface (highest uploaded chunk surface) against the physics
    // surface (the carved L0 height tiles) at the car and 5/20/60 m along
    // (dx, dy): {visible_above_m (the largest visible - physics there), at_offset_m,
    // visible_level, samples, max_since_reset_m} plus far_above_m / far_samples
    // for the points 150 and 300 m ahead (physics tiles only where resident).
    // -1000 when nothing could be compared.
    [[nodiscard]] godot::Dictionary get_ground_check(double px, double py, double dx, double dy);
    // The RENDERED ground (highest uploaded chunk surface) against the physics ROAD BED (the centre line of the ground
    // roads of the road surfaces derived so far) for every bed point within `ahead_m` along (dx, dy) of (px, py)
    // (and 100 m behind): {samples, above_max_m, above_p95_m, above_tolerance, worst_level, worst_carve (0 not carved,
    // 1 carved, 2 fallback), worst_x, worst_y (session), l<k>_above_max_m / l<k>_samples (k = level of the highest chunk)}.
    // Unlike get_ground_check this reaches the coarse levels. -1000 / 0 samples when nothing could be compared.
    [[nodiscard]] godot::Dictionary get_bed_check(double px, double py, double dx, double dy, double ahead_m, std::int64_t max_samples = 800);
    // Hides / shows every uploaded terrain chunk (debug: look at the ribbons without the ground, or the reverse).
    void set_terrain_visible(bool visible);
    [[nodiscard]] bool get_terrain_visible() const { return terrain_visible_; }
    // Whether the terrain chunks cast shadows (default on; RG_PERF_AB=terrain_shadows switches it to measure the cost
    // of drawing the terrain into the sun's shadow splits). Applies to every uploaded chunk and every later upload.
    void set_cast_shadows(bool on);
    [[nodiscard]] bool get_cast_shadows() const { return cast_shadows_; }
    // Window statistics since the last call, then cleared: {upload_ms_avg,
    // upload_ms_max, frames, chunks_uploaded, chunk_latency_p95_ms,
    // chunk_latency_max_ms, budget_ms_avg}. Meant for a 1 Hz log line.
    [[nodiscard]] godot::Dictionary take_report_stats();
    // A Godot-space position (this node's parent frame = render frame) back
    // to raw session-local (east, north, up) - the inverse of
    // chunk_instance_transform's mapping, using the current render origin.
    [[nodiscard]] godot::Vector3 godot_to_session(godot::Vector3 godot_pos) const;
    // No diff in flight (streamer Idle) and nothing queued for upload.
    [[nodiscard]] bool is_stream_idle() const;
    // {pending_adds, pending_removals, last_diff_added, last_diff_removed,
    //  upload_ms_this_frame (all of this frame's apply_diff), last_remove_ms
    //  (the current/last diff's RID frees summed over frames), diffs_applied,
    //  selections_started, last_build_ms, streamer_phase (0 Idle, 1 Building,
    //  2 Ready, 3 Applying), resident_chunks, diff_errors}
    [[nodiscard]] godot::Dictionary get_stream_stats() const;
    [[nodiscard]] godot::Dictionary get_frame_costs() const;

    // The material RenderingServer attaches to every uploaded chunk's mesh
    // surface (mesh_surface_set_material) - GDScript builds this from
    // game/shaders/terrain.gdshader (a ShaderMaterial's RID via
    // Material.get_rid()) and passes it in before/after load_preview(); an
    // already-uploaded chunk is re-tagged immediately (not just chunks
    // uploaded afterward), same "apply to everything now, and to whatever
    // comes later" contract as set_render_origin. Godot's default material
    // does NOT read the mesh's own vertex COLOR array as albedo, so without
    // this call the hypsometric per-vertex colours upload_one_chunk sets
    // would never actually be visible - terrain.gdshader's `ALBEDO =
    // COLOR.rgb` is what makes them show up.
    void set_material(const godot::RID& material_rid);

    // ---- Field colours (fields plan F3, docs/fields_plan.md 2.3) ----
    // Starts an rg::FieldStreamer over this view's WorldTerrain: the field polygons around the focus (fed by
    // update_focus / update_focus_moving), their colours for the day set by set_field_date, published to the terrain's
    // FieldColourBoard. Chunks built afterwards carry the colours (the chunk colour hook); _process's recolour pass
    // pushes a new board version into the chunks already on the GPU within the frame budget. crops_path / looks_path:
    // absolute paths of data/world/crops.json and crop_looks.json. False (get_last_error) without a terrain, when the
    // release has no fields layer or a file does not load. Again after a success turns the layer back on.
    bool enable_fields(const godot::String& crops_path, const godot::String& looks_path);
    // Off: the streamer drops its tiles and clears the board; the recolour pass puts the terrain colours back.
    void disable_fields();
    [[nodiscard]] bool get_fields_enabled() const { return fields_on_; }
    // The game day the colours are for (rg::TimeController::local_date; GDScript reads RgSky's date_text).
    void set_field_date(std::int64_t year, std::int64_t month, std::int64_t day);
    // {enabled, tiles_wanted, tiles_resident, tiles_failed, fields, coloured, overflow, fetches, publishes,
    //  board_version, swept_version, sweeping, chunks_checked, chunks_recoloured, full_uploads, attribute_update,
    //  recolour_ms_last, last_step_ms}
    [[nodiscard]] godot::Dictionary get_field_stats() const;

    // ---- Low field tier (fields plan F4, docs/fields_plan.md 2.2-2.4) ----
    // On top of the field colours (enable_fields first): an rg::FieldRasterStreamer builds the id raster pages around the
    // camera from each published FieldGeometry, and this view owns the three textures the ground shader reads (field_ids,
    // field_id_slots, field_table) and the field_region_* globals, uploading finished pages and changed table layers within
    // the per-frame budgets of data/world/field_render.json. The soil colour array comes from GDScript
    // (set_field_soil_texture). render_json: absolute path of data/world/field_render.json. False (get_last_error) without the
    // field colours or when the file does not load. Again after a success is a no-op that returns true.
    bool enable_field_raster(const godot::String& render_json);
    // Stops the worker, puts field_region_on back to 0 and frees the three textures (the colour tier keeps running).
    void disable_field_raster();
    [[nodiscard]] bool get_field_raster_enabled() const { return raster_streamer_ != nullptr; }
    // The soil colour Texture2DArray's RID (game/scripts/field/field_soil_textures.gd); soil shows through bare ground once set.
    void set_field_soil_texture(const godot::RID& texture_rid);
    // The edge census and the near/far agreement on the live geometry around the focus (rg::field_raster_census), blocking:
    // {ok, error, fields_in_range, pages, raster_ms_mean, raster_ms_max, near_{checked,wrong,measured,p50,p99,max},
    //  far_{...}, agree_{checked,same,near_wrong,far_wrong}, agreement, wrong_share_near, wrong_share_far}
    [[nodiscard]] godot::Dictionary get_field_raster_census(std::int64_t samples, std::int64_t seed = 1, double corner_texels = 1.5);
    // Long field outline edges around the focus (session metres, inward direction), for shots with an edge in the foreground.
    [[nodiscard]] godot::Array get_field_edge_views(std::int64_t count, double min_m, double max_m, double min_length_m);
    // True when every page the camera wants is built and uploaded and every table layer is current (screenshots, measurements).
    [[nodiscard]] bool is_field_raster_settled() const;

    // ---- What the medium and high field tiers (RgFieldCropView, fields plan F5) read from this view. Not bound: C++ only. ----
    // The crop lid: a second instance of each L0 chunk's own mesh (kChunkQuads = 64 quads of 1 m, 65 x 65 vertices - the lid's field
    // edges are as fine as the ground's) with `material`, no shadows, for the chunks whose rectangle (session metres, west, south,
    // east, north) `wanted` accepts within range_m of (camera_x, camera_y). clear_lid drops every instance. A chunk removed or
    // replaced loses its lid at once, a new one gets it at the next sync; set_render_origin moves the instances with their chunks.
    void sync_lid(const godot::RID& material, double camera_x, double camera_y, double range_m,
                  const std::function<bool(double, double, double, double)>& wanted);
    void clear_lid();
    [[nodiscard]] std::int64_t lid_chunk_count() const { return static_cast<std::int64_t>(lid_.size()); }
    // The session frame's absolute UTM origin (metres); 0 without a terrain.
    [[nodiscard]] double session_e0_m() const;
    [[nodiscard]] double session_n0_m() const;
    // The terrain's height at a session point (metres), nullopt where its height tile is not resident yet.
    [[nodiscard]] std::optional<double> ground_height_session(double session_x, double session_y) const;
    // The resident fields' outlines the id raster was last given (null while the low tier is off), the raster's configuration (null
    // likewise; its `crops` block is the medium and high tiers'), and the crop looks enable_fields loaded (null while the field
    // colours are off). The pointers/shared_ptrs stay valid until the low tier is disabled.
    [[nodiscard]] std::shared_ptr<const rg::FieldGeometry> field_geometry() const { return raster_geometry_; }
    [[nodiscard]] const rg::FieldRasterConfig* field_raster_config() const { return raster_config_ ? &*raster_config_ : nullptr; }
    [[nodiscard]] std::shared_ptr<const rg::CropLooks> field_crop_looks() const { return field_looks_; }
    // Changes whenever field_geometry() points at another geometry (a new board version), for a reader that caches what it found.
    [[nodiscard]] std::uint64_t field_geometry_version() const { return raster_geometry_version_; }
    [[nodiscard]] godot::Vector3 render_origin_session() const { return render_origin_session_; }

    void _process(double delta) override;

protected:
    static void _bind_methods();

private:
    void free_all_uploaded();
    void sync_road_decks();
    struct DeckInstance { rg::RenderChunk chunk; godot::RID mesh, instance; };
    std::map<std::tuple<std::int64_t,int,int>,DeckInstance> deck_instances_;
    void reset_chunks();
    // Common prologue for initialize()/initialize_shared()/release(): cancels
    // + joins the streamer (its TerrainViewSource points into terrain_),
    // frees every uploaded chunk, and drops terrain_ - either the sole owner
    // (own preview) or one of several (shared with a Session), so a shared
    // WorldTerrain stays alive iff the Session (or something else) still
    // holds it.
    void teardown_terrain();
    // One frame of streaming (see the file comment): take a ready diff, upload
    // within budget, then (all adds in) free removals within budget, then
    // (all removals done) commit.
    void apply_diff(std::chrono::steady_clock::time_point frame_start);
    void apply_view_lod_to_terrain(); // lod_choice_ -> terrain_'s LodParams and road LOD policy
    void remove_chunk_at(std::size_t index);
    // `prepacked`: the chunk's surface arrays from the pack worker (moved from); null = pack here (decks, swaps).
    void upload_one_chunk(const rg::RenderChunk& chunk, godot::Array* prepacked = nullptr);
    // Field colours (see enable_fields): one frame of the recolour sweep, and one chunk's recolour.
    void field_recolour_tick(std::chrono::steady_clock::time_point frame_start);
    void recolour_chunk_at(std::size_t index);
    void stop_fields();
    void feed_field_focus();
    // Off-main-thread surface packing (C9): every chunk appended to chunks_ is packed by pack_job_; finished surfaces
    // move to surfaces_ (for chunks_[next_upload_index_ ...], in order). See the .cpp.
    void drain_packed();
    bool pack_idle();
    void start_packing(std::size_t first);
    void reset_packing();
    bool upload_next_chunk();
    SurfacePackJob pack_job_;
    std::size_t pack_taken_ = 0;
    std::deque<godot::Array> surfaces_;
    [[nodiscard]] godot::Transform3D chunk_instance_transform(const rg::RenderChunk& chunk) const;

    // R2.2 R7: shared_ptr (not unique_ptr) so initialize_shared() can hold
    // the SAME WorldTerrain a RgSimulation's terrain-mode Session owns
    // (rg::Session::world_terrain()) instead of opening a second copy;
    // initialize() still owns its copy outright (refcount 1) exactly as
    // before, just via a shared_ptr now.
    std::shared_ptr<rg::WorldTerrain> terrain_;
    // true after initialize() (this view opened terrain_), false after initialize_shared() (the Session's terrain,
    // whose ticket waits RgSimulation cancels). Teardown cancels the waits of an owned terrain only.
    bool owns_terrain_ = false;
    std::unique_ptr<rg::SyntheticTerrain> synthetic_; // load_synthetic_preview only; outlives streamer_ (declared before it)
    // Declared AFTER terrain_ so it is destroyed (worker cancelled + joined)
    // BEFORE the WorldTerrain its TerrainViewSource points into.
    std::unique_ptr<rg::TerrainViewStreamer> streamer_;
    std::vector<rg::RenderChunk> chunks_;
    std::vector<godot::RID> mesh_rids_;      // [i] <-> chunks_[i], for i < next_upload_index_
    std::vector<godot::RID> instance_rids_;  // same
    std::map<g2m::mesh::ChunkKey, std::size_t> index_of_; // key -> index into chunks_ (lookup only)
    std::size_t next_upload_index_ = 0;
    std::int64_t upload_budget_per_frame_ = 8;
    double upload_budget_ms_ = 0.8;
    double upload_budget_max_ms_ = 3.0;
    bool upload_adaptive_ = true;
    double focus_vx_ = 0.0; // the car's velocity as of the last update_focus_moving (session frame)
    double focus_vy_ = 0.0;
    double current_budget_ms_ = 0.8; // this frame's budget (stats)
    std::chrono::steady_clock::time_point diff_selected_at_{};
    rg::SampleWindow upload_ms_window_;
    rg::SampleWindow latency_ms_window_;
    rg::SampleWindow budget_ms_window_;
    std::int64_t chunks_uploaded_window_ = 0;
    std::int64_t chunks_uploaded_total_ = 0;
    double ground_check_max_m_ = -1000.0;
    bool terrain_visible_ = true;
    bool cast_shadows_ = true;
    // Re-carving of Fallback tiles (road surface was missing when the coarse tile was built) and the rebuild of the
    // resident chunks built from them; see heal_tick().
    void heal_tick();
    void replace_chunk_at(std::size_t index, rg::RenderChunk&& fresh);
    void cancel_heal_rebuild();
    static constexpr std::size_t kHealBatch = 8;          // chunks per background rebuild batch
    static constexpr std::size_t kHealSwapsPerFrame = 2;  // finished chunks swapped in per frame (upload cost bound)
    rg::ChunkRebuildJob heal_job_;
    std::vector<rg::RenderChunk> heal_ready_;
    double heal_swap_ms_ = 0.0;
    std::future<std::size_t> heal_future_;

    // begin_preview(): the initial build on a worker.
    enum class PreviewState { Idle, Building, Ready, Failed };
    void join_preview();
    PreviewState preview_state_ = PreviewState::Idle;
    std::future<void> preview_future_;
    std::vector<rg::RenderChunk> preview_chunks_;
    std::shared_ptr<rg::ViewBuildProgress> preview_progress_;
    std::chrono::steady_clock::time_point preview_started_{};
    double heal_next_check_s_ = 0.0;
    std::int64_t healed_tiles_total_ = 0;
    std::int64_t rebuilt_chunks_total_ = 0;
    bool bulk_loading_ = false; // the initial preview set is still uploading (count budget)

    bool diff_in_progress_ = false;
    std::uint64_t diff_serial_ = 0;
    std::vector<g2m::mesh::ChunkKey> diff_removed_;
    std::vector<rg::RenderChunk> diff_replaced_; // road LOD rebuilds of the diff in progress, swapped before removals
    rg::LodChoice lod_choice_;
    bool has_lod_choice_ = false;
    std::int64_t lod_rebuilt_chunks_total_ = 0;
    std::size_t diff_remove_next_ = 0; // cursor into diff_removed_
    std::int64_t last_diff_added_ = 0;
    std::int64_t last_diff_removed_ = 0;
    std::int64_t diffs_applied_ = 0;
    std::int64_t diff_errors_ = 0; // a removed key that was not resident (never expected)
    double upload_ms_this_frame_ = 0.0;
    double heal_ms_this_frame_ = 0.0;
    double decks_ms_this_frame_ = 0.0;
    double last_remove_ms_ = 0.0; // the current/last diff's RID frees, summed over frames

    godot::Vector3 render_origin_session_{}; // raw (east, north, up), see set_render_origin's doc comment
    godot::RID material_rid_; // invalid until set_material() is called - see its doc comment
    double spawn_x_session_ = 0.0;
    double spawn_y_session_ = 0.0;
    godot::String last_error_;
    double last_build_time_ms_ = 0.0;
    double total_upload_time_ms_ = 0.0;
    // Main-thread upload cost split (get_frame_costs; C9 measurement): since the view was created.
    std::int64_t uploads_total_ = 0;
    double upload_pack_ms_total_ = 0.0;
    double upload_surface_ms_total_ = 0.0;
    double upload_instance_ms_total_ = 0.0;

    // Field colours (enable_fields). The streamer is stopped before terrain_ goes (teardown_terrain, destructor).
    std::unique_ptr<rg::FieldStreamer> field_streamer_;
    std::shared_ptr<const rg::CropLooks> field_looks_;   // enable_fields' look table (the crop view encodes the look texture from it)
    // The crop lid (sync_lid): one extra instance per L0 chunk, keyed like the chunks; `mesh` is the chunk mesh it was made for.
    struct LidInstance { godot::RID mesh, instance; double origin[3]; };
    std::map<g2m::mesh::ChunkKey, LidInstance> lid_;
    void free_lid_of(const g2m::mesh::ChunkKey& key);
    bool fields_on_ = false;
    std::optional<std::pair<double, double>> field_focus_; // last update_focus, session metres
    std::optional<rg::CivilDate> field_day_;              // last set_field_date
    // Uploaded chunk key -> the board version its GPU colours were checked against. A chunk without an entry (new,
    // replaced) is checked by the next sweep; a sweep starts when the board version or the uploaded set changed.
    std::map<g2m::mesh::ChunkKey, std::uint64_t> field_stamp_;
    std::uint64_t field_set_serial_ = 0; // bumps when an uploaded chunk is added, replaced or removed
    std::uint64_t field_swept_serial_ = 0;
    std::uint64_t field_swept_version_ = 0;
    std::uint64_t field_dryness_version_ = 0; // F3b: board version whose grass dryness went to the shader global
    double field_dryness_ = 0.0;
    bool field_sweeping_ = false;
    std::size_t field_cursor_ = 0;
    g2m::world::ChunkColourFn field_hook_;   // the terrain's colour hook, taken at a sweep's start
    std::vector<std::uint32_t> field_before_; // scratch: a chunk's colours before the hook re-ran
    int field_attribute_update_ = -1;         // -1 unchecked, 1 RGBA8 colour-only attribute buffer, 0 full re-upload
    std::int64_t field_chunks_checked_ = 0;
    std::int64_t field_chunks_recoloured_ = 0;
    std::int64_t field_full_uploads_ = 0;
    double field_recolour_ms_last_ = 0.0;
    // Worst single chunk since the last sweep started: hook (CPU colours) and upload (GPU bytes) apart, and its size.
    double field_hook_ms_max_ = 0.0;
    double field_upload_ms_max_ = 0.0;
    std::int64_t field_hook_max_vertices_ = 0;
    double field_hook_ms_sum_ = 0.0;
    double field_upload_ms_sum_ = 0.0;
    std::int64_t field_hook_count_ = 0;
    std::int64_t field_upload_count_ = 0;

    // Low field tier (enable_field_raster). The streamer is stopped before terrain_ goes (stop_fields).
    void field_raster_tick(std::chrono::steady_clock::time_point frame_start);
    void field_raster_origin_globals();
    void stop_field_raster();
    std::optional<rg::FieldRasterConfig> raster_config_;
    rg::FieldTableConfig raster_table_config_;
    std::unique_ptr<rg::FieldRasterStreamer> raster_streamer_;
    std::shared_ptr<const rg::FieldTableFeed> raster_feed_;
    std::shared_ptr<const rg::FieldGeometry> raster_geometry_;
    std::uint64_t raster_geometry_version_ = 0; // the board version whose geometry went to the streamer
    godot::RID raster_ids_tex_, raster_slots_tex_, raster_table_tex_, raster_soil_tex_;
    std::vector<std::uint8_t> raster_slots_cpu_;
    bool raster_slots_dirty_ = false;
    std::vector<std::uint64_t> raster_table_held_; // per table layer, the feed version on the GPU (~0 = none yet)
    std::size_t raster_table_next_ = 0;
    std::vector<rg::FieldRasterPage> raster_pages_;
    std::vector<std::uint8_t> raster_layer_bytes_;
    std::int64_t raster_vram_bytes_ = 0;
    // Install costs (main thread): an id page = Image + texture_2d_update + the slot texel, a table layer = copy + Image + update.
    std::int64_t raster_id_installs_ = 0, raster_table_installs_ = 0;
    double raster_id_ms_sum_ = 0.0, raster_id_ms_max_ = 0.0, raster_id_ms_last_ = 0.0;
    double raster_id_page_ms_sum_ = 0.0, raster_id_page_ms_max_ = 0.0, raster_slot_ms_sum_ = 0.0, raster_slot_ms_max_ = 0.0;
    double raster_table_ms_sum_ = 0.0, raster_table_ms_max_ = 0.0, raster_table_ms_last_ = 0.0;
    double raster_tick_ms_last_ = 0.0, raster_tick_ms_max_ = 0.0;
};

} // namespace rg_godot
