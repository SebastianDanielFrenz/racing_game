// godot_ext/src/rg_field_crop_view.h - RgFieldCropView: the thin Godot binding of the medium and high field tiers (fields plan F5,
// docs/fields_plan.md 2.2, 2.3 and 2.6), the farm's RgCropView (farm godot_ext/src/farm/rg_crop_view.h) on racing_game's table path.
// What a patch holds and which patches a camera wants is in rg_core (rg/field_crops.h: pick_tuft_patches, pick_billboard_patches,
// tuft_layout, billboard_layout, fit_patch_plane, the band rule); the shaders in game/shaders/field read the id raster of the low tier
// (RgTerrainView, F4) and the table row of the field under each tuft, clump and lid vertex. This class only
//   * makes the static meshes: the tuft ribbon and the billboard quad, and per density one MultiMesh of them (built once, never changed),
//   * keeps one RenderingServer instance per 16 m patch near the camera, on the plane of the terrain under it, and moves them when the
//     render origin moves (the patch lattice is world aligned, so a patch is a key and a plane),
//   * hands the lid material to RgTerrainView::sync_lid, which draws the terrain's own L0 chunk meshes a second time,
//   * sets the shader globals of the tier (field_crop_*, field_looks, field_impostor_frames, the look tunables) and the one that moves
//     every frame, field_crop_camera.x (the camera's height over the ground under it).
// The three texture arrays (ribbons, canopy tiles, impostors) are loaded by game/scripts/field/field_crop_textures.gd on a worker
// thread, from the file lists get_art_files() returns (the layer order, rg/crop_art_layers.h); field_crop_on stays 0 until they are set.
//
// Which patches and chunks carry anything: a patch or lid chunk is active when the outline box of some field of the raster's geometry
// (RgTerrainView::field_geometry, the fields with a table slot) touches it - bounding boxes through the geometry's 512 m bins, so an
// L-shaped field keeps some empty patches active; the shaders collapse what holds no field. Inactive patches cost a map entry, no
// instance. The geometry changes with the field board's version: every record is looked at again then.
//
// Main thread only. The host calls update once per frame after the camera director, with the render origin and the camera in session
// metres (east, north, up).
#pragma once

#include "rg/field_crops.h"
#include "rg/field_geometry.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/core/object.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace rg_godot {

class RgTerrainView;

class RgFieldCropView : public godot::RefCounted {
    GDCLASS(RgFieldCropView, godot::RefCounted)

public:
    RgFieldCropView();
    ~RgFieldCropView() override;

    // terrain: the RgTerrainView with the field colours and the low tier on (enable_fields, enable_field_raster). tier: a
    // graphics.field_detail value with a crops entry in field_render.json (billboard, medium, high). impostors_json: absolute path of
    // data/textures/crop_art/impostors.json (its folder is the art folder). materials: {tuft_full, tuft_quarter, billboard_small,
    // billboard_big, lid} RIDs of ShaderMaterials of crop_tuft.gdshader (thin_out 1 and 0), crop_billboard.gdshader (cell_index 0 and 1)
    // and crop_lid.gdshader - the host keeps the resources alive. {ok, error}
    godot::Dictionary open(godot::Object* terrain, const godot::String& tier, const godot::String& impostors_json, const godot::Dictionary& materials);
    void close();
    [[nodiscard]] bool is_open() const { return open_; }

    // {dir, ribbons, canopy, impostors}: the art folder and the file names of the three arrays in layer order. Needs open.
    [[nodiscard]] godot::Dictionary get_art_files() const;
    // The three Texture2DArray RIDs; field_crop_on goes to 1 once all three are valid.
    void set_art_textures(const godot::RID& ribbons, const godot::RID& canopy, const godot::RID& impostors);

    // True when the textures are set and every patch that holds a field is placed (the lid follows at the next sync, flush() does both):
    // what a screenshot or a measurement waits for.
    [[nodiscard]] bool is_ready() const;

    // The render origin and the camera, in session metres (east, north, up).
    void update(const godot::Vector3& render_origin, const godot::Vector3& camera);

    // Places every patch and lid chunk now, whatever the per-frame budget (screenshots and measurements).
    void flush();

    // Debug and measurement: the global field_band_mode (0 per plant, the rule; 1 hard switch at the band's centre; 2 screen dither),
    // and what is drawn. None of them touches the textures.
    void set_band_mode(int mode);
    void set_tufts_visible(bool on);
    void set_lid_visible(bool on);
    void set_billboards_visible(bool on);

    // {tuft_patches_full, tuft_patches_quarter, billboard_patches_small, billboard_patches_big, lid_chunks, idle, held, update_ms_last,
    //  update_ms_p99, update_ms_max, crop_on, tier, band_start_m, band_end_m; over the patches placed now: misfit_max_m (the worst drawn tuft patch), withheld and
    //  withheld_misfit_max_m (tuft patches over max_patch_fit_m, not drawn), billboard_misfit_max_m, billboard_quarters (quarter patches in use), billboard_split (patches withheld whole, drawn as quarters), billboard_withheld (quarters still withheld),
    //  billboard_withheld_misfit_max_m}
    [[nodiscard]] godot::Dictionary stats() const;

protected:
    static void _bind_methods();

private:
    struct Key {
        std::int8_t kind = 0;        // 0 tufts, 1 billboards, 2 a quarter (half the side) of a billboard patch the plane could not follow
        std::int32_t x = 0, y = 0;   // rg::CropPatch px, py (a quarter: in units of half a patch)
        std::int8_t density = 0;     // tufts: always 0 (the instance changes its MultiMesh); billboards: the cell size
        bool operator<(const Key& o) const {
            if (kind != o.kind) return kind < o.kind;
            if (x != o.x) return x < o.x;
            if (y != o.y) return y < o.y;
            return density < o.density;
        }
    };
    struct Patch {
        godot::RID instance;           // invalid while the patch has none
        std::int8_t density = 0;       // what the picker wants now (tufts: 0 full, 1 quarter)
        std::int8_t shown = -1;        // the density the instance's MultiMesh holds, -1 none yet
        bool active = false;           // a field outline touches the patch
        bool placed = false;           // the plane is known
        double a = 0.0, b = 0.0, c = 0.0;   // rg::PatchPlane, c in session metres
        double retry_ms = 0.0;         // heights missing: not before this time
        double misfit_m = 0.0;         // rg::PatchPlane::misfit_m over the points in a field
        bool withheld = false;         // misfit over max_patch_fit_m: not drawn, the lid carries the crop
    };

    void build_meshes();
    void set_globals();
    void clear_globals();
    void free_all();
    void free_patch_instance(Patch& p);
    void acquire_instance(Patch& p);
    bool place(Patch& p, const Key& key);
    void send_transform(const Patch& p, const Key& key) const;
    // The side of the patch a key stands for, metres: the patch for tufts and billboards, half of it for a billboard quarter.
    [[nodiscard]] double key_side_m(const Key& key) const;
    // Any field outline box touching the box (UTM millimetres: west, south, east, north)?
    bool area_has_field(std::int64_t west_mm, std::int64_t south_mm, std::int64_t east_mm, std::int64_t north_mm) const;
    void sync_lid_now();
    void step(const godot::Vector3& render_origin, const godot::Vector3& camera, int place_budget, bool force_lid);

    bool open_ = false;
    bool crop_on_ = false;
    // The terrain view is a node that may be freed before this object (scene teardown): it is held by its object id and looked up again
    // on every entry; terrain_ is only valid inside the call that set it.
    godot::ObjectID terrain_id_;
    RgTerrainView* terrain_ = nullptr;
    [[nodiscard]] RgTerrainView* live_terrain() const;
    rg::FieldCropConfig config_;
    rg::FieldCropTier tier_;
    double band_start_m_ = 0.0, band_end_m_ = 0.0;
    std::vector<std::string> ribbon_files_, canopy_files_, impostor_files_;
    std::string art_dir_;
    godot::RID scenario_;
    godot::RID tuft_material_[2], billboard_material_[2], lid_material_;
    godot::RID ribbon_mesh_, quad_mesh_, tuft_multimesh_[2], billboard_multimesh_[2], billboard_quarter_multimesh_[2];
    godot::RID looks_texture_, frames_texture_;
    godot::RID art_textures_[3];

    std::shared_ptr<const rg::FieldGeometry> geometry_;
    std::uint64_t geometry_version_ = 0;
    std::map<Key, Patch> patches_;
    std::vector<godot::RID> idle_;       // instances waiting for a patch
    godot::Vector3 origin_{1e30f, 0.0f, 0.0f};
    godot::Vector3 camera_{};
    double lid_ms_ = -1e30;
    bool tufts_on_ = true, lid_on_ = true, billboards_on_ = true;
    mutable std::vector<std::uint32_t> candidates_;

    double update_ms_last_ = 0.0;
    std::vector<double> update_ms_;
    std::size_t update_at_ = 0;
};

} // namespace rg_godot
