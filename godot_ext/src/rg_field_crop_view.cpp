// godot_ext/src/rg_field_crop_view.cpp - see rg_field_crop_view.h. Ported from the farm's farm/rg_crop_view.cpp: the ribbon mesh, the
// MultiMesh per density, the patch instances on their plane, place / send_transform, the per-frame budget and the stats. New here:
// the billboard quad and its MultiMeshes, the tier's shader globals, the look and frame textures, and the active rule (a field
// outline box touching the patch) in place of the farm's crop grid.
#include "rg_field_crop_view.h"

#include "rg_terrain_view.h"

#include "rg/crop_art_layers.h"
#include "rg/crop_looks.h"

#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_color_array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/vector4.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

using namespace godot;

namespace rg_godot {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kCropHeightMaxM = 4.0;     // a tuft patch's custom AABB: taller than any crop (255 steps of 1.6 cm)
constexpr double kBillboardHeightMaxM = 8.0;// a clump stands up to ~3 m; the box leaves room for the impostor's scale
constexpr double kLidRefreshMs = 250.0;
constexpr double kRetryMs = 250.0;
constexpr int kGroundGrid = 5;            // terrain samples per patch side for its plane: 4 m apart on a 16 m patch

double now_ms() {
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

std::string to_std(const String& s) { return std::string(s.utf8().get_data()); }

PackedByteArray to_bytes(const void* data, std::size_t n) {
    PackedByteArray a;
    a.resize(static_cast<std::int64_t>(n));
    std::memcpy(a.ptrw(), data, n);
    return a;
}

PackedStringArray to_packed(const std::vector<std::string>& v) {
    PackedStringArray a;
    for (const std::string& s : v) a.push_back(String::utf8(s.c_str()));
    return a;
}

// The tuft: three tapered blades, three quads each, 24 vertices (data/world/crop_art.json "tuft_mesh" describes it - the impostor baker
// reads the same block; the numbers are the farm's, as is this code). Normalised: width 1 m at the base, height 1. VERTEX carries the
// across vector and the height along the blade; COLOR.rg the lean of the blade over its height (0.5 = none, full range +-1), COLOR.b a
// random for the blade, so the vertex shader can scale width and height apart without bending the blade by the crop's proportions.
void ribbon_arrays(Array& arrays) {
    PackedVector3Array v, n;
    PackedVector2Array uv;
    PackedColorArray c;
    PackedInt32Array idx;
    const int blades = 3, rows = 4;
    const double taper[rows] = {1.0, 0.95, 0.8, 0.3};
    const double along[rows] = {0.0, 0.42, 0.78, 1.0};
    for (int b = 0; b < blades; ++b) {
        const double yaw = 2.0 * kPi * (static_cast<double>(b) + 0.15 * static_cast<double>(b == 1)) / 3.0;
        const double ax = std::cos(yaw), az = std::sin(yaw);       // across the blade
        const double lx = -az, lz = ax;                            // the way it leans
        const double lean = 0.20 + 0.08 * static_cast<double>(b);
        const int base = static_cast<int>(v.size());
        for (int r = 0; r < rows; ++r) {
            const double f = along[r];
            for (int s = 0; s < 2; ++s) {
                const double sgn = s == 0 ? -0.5 : 0.5;
                v.push_back(Vector3(static_cast<real_t>(ax * sgn * taper[r]), static_cast<real_t>(f), static_cast<real_t>(az * sgn * taper[r])));
                n.push_back(Vector3(0.0f, 1.0f, 0.0f));
                uv.push_back(Vector2(static_cast<real_t>(s), static_cast<real_t>(1.0 - f)));
                const double l = lean * f * f;
                c.push_back(Color(static_cast<float>(0.5 + 0.5 * lx * l), static_cast<float>(0.5 + 0.5 * lz * l), static_cast<float>(b) / 2.0f, 1.0f));
            }
            if (r > 0) {
                const int p = base + (r - 1) * 2;
                idx.push_back(p);
                idx.push_back(p + 2);
                idx.push_back(p + 1);
                idx.push_back(p + 1);
                idx.push_back(p + 2);
                idx.push_back(p + 3);
            }
        }
    }
    arrays.resize(RenderingServer::ARRAY_MAX);
    arrays[RenderingServer::ARRAY_VERTEX] = v;
    arrays[RenderingServer::ARRAY_NORMAL] = n;
    arrays[RenderingServer::ARRAY_TEX_UV] = uv;
    arrays[RenderingServer::ARRAY_COLOR] = c;
    arrays[RenderingServer::ARRAY_INDEX] = idx;
}

// The billboard: one quad. crop_billboard.gdshader rebuilds the corner from UV (x across, y up, UV.y 0 at the top) in world space, so the
// vertices only matter for the mesh's own bounds; the instance gets a custom AABB.
void quad_arrays(Array& arrays) {
    PackedVector3Array v, n;
    PackedVector2Array uv;
    PackedInt32Array idx;
    const Vector2 corners[4] = {Vector2(0.0f, 0.0f), Vector2(1.0f, 0.0f), Vector2(0.0f, 1.0f), Vector2(1.0f, 1.0f)};
    for (const Vector2& u : corners) {
        v.push_back(Vector3(u.x - 0.5f, 1.0f - u.y, 0.0f));
        n.push_back(Vector3(0.0f, 0.0f, 1.0f));
        uv.push_back(u);
    }
    const int tri[6] = {0, 1, 2, 1, 3, 2};
    for (int i : tri) idx.push_back(i);
    arrays.resize(RenderingServer::ARRAY_MAX);
    arrays[RenderingServer::ARRAY_VERTEX] = v;
    arrays[RenderingServer::ARRAY_NORMAL] = n;
    arrays[RenderingServer::ARRAY_TEX_UV] = uv;
    arrays[RenderingServer::ARRAY_INDEX] = idx;
}

// A MultiMesh of `places` (offsets in the patch frame, yaw about up); the buffer is 12 floats per instance, three basis rows with their origins.
RID make_multimesh(RenderingServer* rs, const RID& mesh, const std::vector<rg::TuftPlace>& places, bool yaw) {
    PackedFloat32Array buf;
    buf.resize(static_cast<int64_t>(places.size()) * 12);
    float* w = buf.ptrw();
    for (const rg::TuftPlace& p : places) {
        const float cy = yaw ? std::cos(p.yaw) : 1.0f, sy = yaw ? std::sin(p.yaw) : 0.0f;
        const float row[12] = {cy, 0.0f, sy, p.x, 0.0f, 1.0f, 0.0f, 0.0f, -sy, 0.0f, cy, p.z};
        std::copy(row, row + 12, w);
        w += 12;
    }
    const RID mm = rs->multimesh_create();
    rs->multimesh_set_mesh(mm, mesh);
    rs->multimesh_allocate_data(mm, static_cast<int>(places.size()), RenderingServer::MULTIMESH_TRANSFORM_3D, false, false);
    rs->multimesh_set_buffer(mm, buf);
    return mm;
}

} // namespace

void RgFieldCropView::_bind_methods() {
    ClassDB::bind_method(D_METHOD("open", "terrain", "tier", "impostors_json", "materials"), &RgFieldCropView::open);
    ClassDB::bind_method(D_METHOD("close"), &RgFieldCropView::close);
    ClassDB::bind_method(D_METHOD("is_open"), &RgFieldCropView::is_open);
    ClassDB::bind_method(D_METHOD("get_art_files"), &RgFieldCropView::get_art_files);
    ClassDB::bind_method(D_METHOD("set_art_textures", "ribbons", "canopy", "impostors"), &RgFieldCropView::set_art_textures);
    ClassDB::bind_method(D_METHOD("is_ready"), &RgFieldCropView::is_ready);
    ClassDB::bind_method(D_METHOD("update", "render_origin", "camera"), &RgFieldCropView::update);
    ClassDB::bind_method(D_METHOD("flush"), &RgFieldCropView::flush);
    ClassDB::bind_method(D_METHOD("set_band_mode", "mode"), &RgFieldCropView::set_band_mode);
    ClassDB::bind_method(D_METHOD("set_tufts_visible", "on"), &RgFieldCropView::set_tufts_visible);
    ClassDB::bind_method(D_METHOD("set_lid_visible", "on"), &RgFieldCropView::set_lid_visible);
    ClassDB::bind_method(D_METHOD("set_billboards_visible", "on"), &RgFieldCropView::set_billboards_visible);
    ClassDB::bind_method(D_METHOD("stats"), &RgFieldCropView::stats);
}

RgFieldCropView::RgFieldCropView() = default;

RgTerrainView* RgFieldCropView::live_terrain() const {
    return terrain_id_.is_valid() ? Object::cast_to<RgTerrainView>(ObjectDB::get_instance(terrain_id_)) : nullptr;
}

RgFieldCropView::~RgFieldCropView() { close(); }

void RgFieldCropView::build_meshes() {
    RenderingServer* rs = RenderingServer::get_singleton();
    Array arrays;
    ribbon_arrays(arrays);
    ribbon_mesh_ = rs->mesh_create();
    rs->mesh_add_surface_from_arrays(ribbon_mesh_, RenderingServer::PRIMITIVE_TRIANGLES, arrays);
    Array quad;
    quad_arrays(quad);
    quad_mesh_ = rs->mesh_create();
    rs->mesh_add_surface_from_arrays(quad_mesh_, RenderingServer::PRIMITIVE_TRIANGLES, quad);

    const double patch_m = static_cast<double>(config_.patch_mm) / 1000.0;
    const std::int32_t counts[2] = {config_.tufts_full, config_.tufts_quarter};
    std::vector<rg::TuftPlace> places;
    for (int i = 0; i < 2; ++i) {
        rg::tuft_layout(config_.tufts_full, counts[i], patch_m, places);
        tuft_multimesh_[i] = make_multimesh(rs, ribbon_mesh_, places, true);
        // A tuft stands up to the crop's height and its blades lean and sway: the box is the patch plus a margin all round.
        rs->multimesh_set_custom_aabb(tuft_multimesh_[i], AABB(Vector3(-2.0f, -2.0f, -2.0f), Vector3(static_cast<real_t>(patch_m) + 4.0f, static_cast<real_t>(kCropHeightMaxM) + 4.0f, static_cast<real_t>(patch_m) + 4.0f)));
    }
    for (int i = 0; i < 2; ++i) {
        rg::billboard_layout(patch_m, config_.cell_m[i], places);
        billboard_multimesh_[i] = make_multimesh(rs, quad_mesh_, places, false);
        const real_t m = static_cast<real_t>(config_.cell_m[i]);   // a clump is up to its cell wide (and scaled by billboard_look.z)
        rs->multimesh_set_custom_aabb(billboard_multimesh_[i], AABB(Vector3(-m, -4.0f, -m), Vector3(static_cast<real_t>(patch_m) + 2.0f * m, static_cast<real_t>(kBillboardHeightMaxM) + 4.0f, static_cast<real_t>(patch_m) + 2.0f * m)));
        // The same cells on half the side: a quarter of a patch whose plane the whole patch could not follow.
        rg::billboard_layout(0.5 * patch_m, config_.cell_m[i], places);
        billboard_quarter_multimesh_[i] = make_multimesh(rs, quad_mesh_, places, false);
        rs->multimesh_set_custom_aabb(billboard_quarter_multimesh_[i], AABB(Vector3(-m, -4.0f, -m), Vector3(static_cast<real_t>(0.5 * patch_m) + 2.0f * m, static_cast<real_t>(kBillboardHeightMaxM) + 4.0f, static_cast<real_t>(0.5 * patch_m) + 2.0f * m)));
    }
}

// The look table and the impostor frames are textures of this view; the arrays come from the host.
void RgFieldCropView::set_globals() {
    RenderingServer* rs = RenderingServer::get_singleton();
    rs->global_shader_parameter_set("field_crop_tier", Vector4(static_cast<real_t>(tier_.tuft_full_m), static_cast<real_t>(tier_.tuft_reach_m), static_cast<real_t>(tier_.tuft_width_m), tier_.lid ? 1.0f : 0.0f));
    rs->global_shader_parameter_set("field_crop_band", Vector4(static_cast<real_t>(band_start_m_), static_cast<real_t>(band_end_m_ - band_start_m_), static_cast<real_t>(config_.mid_m), static_cast<real_t>(config_.mid_band_m)));
    rs->global_shader_parameter_set("field_crop_reach", Vector4(tier_.billboards ? static_cast<real_t>(config_.reach_m) : 0.0f, static_cast<real_t>(config_.fade_m), static_cast<real_t>(config_.lid_range_m), 0.0f));
    rs->global_shader_parameter_set("field_crop_cells", Vector2(static_cast<real_t>(config_.cell_m[0]), static_cast<real_t>(config_.cell_m[1])));
    for (const auto& kv : config_.look) {
        const std::string name = "field_" + kv.first;
        const std::vector<double>& v = kv.second;
        switch (v.size()) {
            case 1: rs->global_shader_parameter_set(name.c_str(), static_cast<real_t>(v[0])); break;
            case 2: rs->global_shader_parameter_set(name.c_str(), Vector2(static_cast<real_t>(v[0]), static_cast<real_t>(v[1]))); break;
            case 3: rs->global_shader_parameter_set(name.c_str(), Vector3(static_cast<real_t>(v[0]), static_cast<real_t>(v[1]), static_cast<real_t>(v[2]))); break;
            case 4: rs->global_shader_parameter_set(name.c_str(), Vector4(static_cast<real_t>(v[0]), static_cast<real_t>(v[1]), static_cast<real_t>(v[2]), static_cast<real_t>(v[3]))); break;
            default: break;
        }
    }
    rs->global_shader_parameter_set("field_looks", looks_texture_);
    rs->global_shader_parameter_set("field_impostor_frames", frames_texture_);
}

void RgFieldCropView::clear_globals() {
    RenderingServer* rs = RenderingServer::get_singleton();
    if (rs == nullptr) return;
    rs->global_shader_parameter_set("field_crop_on", 0);
    for (const char* name : {"field_looks", "field_crop_art", "field_canopy", "field_impostors", "field_impostor_frames"}) rs->global_shader_parameter_set(name, RID());
    rs->global_shader_parameter_set("field_crop_camera", Vector2(1.5f, 0.0f));
    rs->global_shader_parameter_set("field_band_mode", 0);
}

Dictionary RgFieldCropView::open(Object* terrain, const String& tier, const String& impostors_json, const Dictionary& materials) {
    Dictionary out;
    out["ok"] = false;
    close();
    const auto fail = [&out](const std::string& what) {
        out["error"] = String::utf8(what.c_str());
        return out;
    };
    RgTerrainView* tv = Object::cast_to<RgTerrainView>(terrain);
    RenderingServer* rs = RenderingServer::get_singleton();
    if (tv == nullptr || rs == nullptr || !tv->is_inside_tree()) return fail("no RgTerrainView in the tree");
    const rg::FieldRasterConfig* raster = tv->field_raster_config();
    const std::shared_ptr<const rg::CropLooks> looks = tv->field_crop_looks();
    if (raster == nullptr || looks == nullptr) return fail("the low field tier is off (enable_fields and enable_field_raster first)");
    const rg::FieldCropTier* t = raster->crops.tier(to_std(tier));
    if (t == nullptr) return fail("field_render.json has no crops tier \"" + to_std(tier) + "\"");

    std::string err;
    const auto impostors = rg::load_crop_impostors(to_std(impostors_json), &err);
    if (!impostors) return fail(err);
    for (const rg::CropImpostor& c : *impostors)
        if (c.look_id > static_cast<std::int32_t>(looks->crops.size()) || looks->crops[static_cast<std::size_t>(c.look_id - 1)].name != c.look)
            return fail("impostors.json: look " + c.look + " is not look id " + std::to_string(c.look_id) + " of crop_looks.json");

    const char* const keys[5] = {"tuft_full", "tuft_quarter", "billboard_small", "billboard_big", "lid"};
    RID mats[5];
    for (int i = 0; i < 5; ++i) {
        mats[i] = materials.get(keys[i], RID());
        if (!mats[i].is_valid()) return fail(std::string("materials: ") + keys[i] + " is not a material RID");
    }

    config_ = raster->crops;
    tier_ = *t;
    rg::crop_band(tier_, band_start_m_, band_end_m_);
    terrain_ = tv;
    terrain_id_ = tv->get_instance_id();
    scenario_ = tv->get_world_3d()->get_scenario();
    tuft_material_[0] = mats[0];
    tuft_material_[1] = mats[1];
    billboard_material_[0] = mats[2];
    billboard_material_[1] = mats[3];
    lid_material_ = mats[4];

    ribbon_files_ = rg::crop_ribbon_files(looks->art);
    canopy_files_ = rg::crop_canopy_files(looks->art);
    impostor_files_.clear();
    for (const rg::CropImpostor& c : *impostors) impostor_files_.push_back(c.file);
    const std::string path = to_std(impostors_json);
    const std::size_t slash = path.find_last_of("/\\");
    art_dir_ = slash == std::string::npos ? std::string(".") : path.substr(0, slash);

    // The look table (RGBA8, nearest, no mips) and the impostor frames (RGBAF), as textures of this view.
    std::vector<std::uint8_t> table;
    rg::encode_look_table(*looks, table);
    looks_texture_ = rs->texture_2d_create(Image::create_from_data(rg::kLookTableWidth, rg::kLookTableHeight, false, Image::FORMAT_RGBA8, to_bytes(table.data(), table.size())));
    std::vector<float> frames;
    rg::encode_impostor_frames(*impostors, frames);
    frames_texture_ = rs->texture_2d_create(Image::create_from_data(rg::kImpostorStages, rg::kImpostorFrameRows, false, Image::FORMAT_RGBAF, to_bytes(frames.data(), frames.size() * sizeof(float))));

    build_meshes();
    {
        std::int32_t side = 1;
        while (side * side < config_.tufts_full) ++side;
        rs->material_set_param(tuft_material_[0], "side", side);
        rs->material_set_param(tuft_material_[0], "thin_out", 1);
        rs->material_set_param(tuft_material_[1], "thin_out", 0);
        rs->material_set_param(tuft_material_[0], "density_width", 2.0);
        rs->material_set_param(tuft_material_[1], "density_width", 2.0);
        rs->material_set_param(billboard_material_[0], "cell_index", 0);
        rs->material_set_param(billboard_material_[1], "cell_index", 1);
    }
    set_globals();
    update_ms_.assign(1024, 0.0);
    update_at_ = 0;
    geometry_.reset();
    geometry_version_ = ~0ull;
    origin_ = Vector3(1e30f, 0.0f, 0.0f);
    lid_ms_ = -1e30;
    open_ = true;
    out["ok"] = true;
    return out;
}

Dictionary RgFieldCropView::get_art_files() const {
    Dictionary d;
    if (!open_) return d;
    d["dir"] = String::utf8(art_dir_.c_str());
    d["ribbons"] = to_packed(ribbon_files_);
    d["canopy"] = to_packed(canopy_files_);
    d["impostors"] = to_packed(impostor_files_);
    return d;
}

void RgFieldCropView::set_art_textures(const RID& ribbons, const RID& canopy, const RID& impostors) {
    if (!open_) return;
    RenderingServer* rs = RenderingServer::get_singleton();
    art_textures_[0] = ribbons;
    art_textures_[1] = canopy;
    art_textures_[2] = impostors;
    rs->global_shader_parameter_set("field_crop_art", ribbons);
    rs->global_shader_parameter_set("field_canopy", canopy);
    rs->global_shader_parameter_set("field_impostors", impostors);
    crop_on_ = ribbons.is_valid() && canopy.is_valid() && impostors.is_valid();
    rs->global_shader_parameter_set("field_crop_on", crop_on_ ? 1 : 0);
}

void RgFieldCropView::free_patch_instance(Patch& p) {
    if (!p.instance.is_valid()) return;
    RenderingServer::get_singleton()->instance_set_visible(p.instance, false);
    idle_.push_back(p.instance);
    p.instance = RID();
    p.shown = -1;
    p.placed = false;
}

void RgFieldCropView::acquire_instance(Patch& p) {
    if (p.instance.is_valid()) return;
    RenderingServer* rs = RenderingServer::get_singleton();
    if (!idle_.empty()) {
        p.instance = idle_.back();
        idle_.pop_back();
    } else {
        p.instance = rs->instance_create();
        rs->instance_set_scenario(p.instance, scenario_);
        rs->instance_geometry_set_cast_shadows_setting(p.instance, RenderingServer::SHADOW_CASTING_SETTING_OFF);
    }
    p.shown = -1;
}

void RgFieldCropView::free_all() {
    RenderingServer* rs = RenderingServer::get_singleton();
    if (rs == nullptr) return;
    for (auto& kv : patches_)
        if (kv.second.instance.is_valid()) rs->free_rid(kv.second.instance);
    for (const RID& r : idle_) rs->free_rid(r);
    patches_.clear();
    idle_.clear();
}

void RgFieldCropView::close() {
    if (!open_) return;
    free_all();
    if (RgTerrainView* t = live_terrain()) t->clear_lid();
    RenderingServer* rs = RenderingServer::get_singleton();
    if (rs != nullptr) {
        clear_globals();
        for (RID* m : {&tuft_multimesh_[0], &tuft_multimesh_[1], &billboard_multimesh_[0], &billboard_multimesh_[1], &billboard_quarter_multimesh_[0], &billboard_quarter_multimesh_[1], &ribbon_mesh_, &quad_mesh_, &looks_texture_, &frames_texture_}) {
            if (m->is_valid()) rs->free_rid(*m);
            *m = RID();
        }
    }
    for (RID& r : art_textures_) r = RID();
    terrain_ = nullptr;
    terrain_id_ = ObjectID();
    geometry_.reset();
    crop_on_ = false;
    open_ = false;
}

// The patch's NE corner in the render frame: x to the south and z to the west (the frame of rg::TuftPlace).
double RgFieldCropView::key_side_m(const Key& key) const {
    const double patch_m = static_cast<double>(config_.patch_mm) / 1000.0;
    return key.kind == 2 ? 0.5 * patch_m : patch_m;
}

void RgFieldCropView::send_transform(const Patch& p, const Key& key) const {
    const double patch_m = key_side_m(key);
    const double east = (static_cast<double>(key.x) + 1.0) * patch_m - terrain_->session_e0_m();
    const double north = (static_cast<double>(key.y) + 1.0) * patch_m - terrain_->session_n0_m();
    Basis basis;
    basis.set_column(0, Vector3(1.0f, static_cast<real_t>(p.a), 0.0f));
    basis.set_column(1, Vector3(0.0f, 1.0f, 0.0f));
    basis.set_column(2, Vector3(0.0f, static_cast<real_t>(p.b), 1.0f));
    const Vector3 at(static_cast<real_t>(-(north - origin_.y)), static_cast<real_t>(p.c - origin_.z), static_cast<real_t>(-(east - origin_.x)));
    RenderingServer::get_singleton()->instance_set_transform(p.instance, Transform3D(basis, at));
}

// The terrain under the patch on a kGroundGrid x kGroundGrid grid (rg::fit_patch_ground), the points that lie in a field marked: the
// plants stand only there, and a ditch or a hedge beside the field must not tilt their plane. A point whose height tile is not resident
// leaves the patch unplaced and it tries again. A patch whose marked points leave the plane by more than max_patch_fit_m (a bump in the
// field the plane cannot follow) is withheld: its plants would be buried under the lid or float beside it, so the lid shows the crop
// there alone (the billboard tier, without a lid, shows the field's colour on the ground). A billboard patch withheld is not given up: its
// four quarters (kind 2, half the side) are placed and fitted on their own, and only a quarter the plane still cannot follow stays out.
bool RgFieldCropView::place(Patch& p, const Key& key) {
    const double patch_m = key_side_m(key);
    const double east = (static_cast<double>(key.x) + 1.0) * patch_m - terrain_->session_e0_m();
    const double north = (static_cast<double>(key.y) + 1.0) * patch_m - terrain_->session_n0_m();
    const double step = patch_m / static_cast<double>(kGroundGrid - 1);
    double h[kGroundGrid * kGroundGrid];
    std::uint8_t mark[kGroundGrid * kGroundGrid];
    for (int i = 0; i < kGroundGrid; ++i) {
        for (int j = 0; j < kGroundGrid; ++j) {
            // i runs south and j west from the NE corner (the frame of rg::TuftPlace)
            const double se = east - j * step, sn = north - i * step;
            const auto v = terrain_->ground_height_session(se, sn);
            if (!v) return false;
            h[i * kGroundGrid + j] = *v;
            mark[i * kGroundGrid + j] = geometry_ != nullptr &&
                    geometry_->contains(static_cast<std::int64_t>(std::llround((se + terrain_->session_e0_m()) * 1000.0)),
                                        static_cast<std::int64_t>(std::llround((sn + terrain_->session_n0_m()) * 1000.0)), candidates_)
                ? 1 : 0;
        }
    }
    const rg::PatchPlane plane = rg::fit_patch_ground(h, kGroundGrid, patch_m, mark);
    p.a = plane.a;
    p.b = plane.b;
    p.c = plane.c;
    p.misfit_m = plane.misfit_m;
    p.withheld = plane.misfit_m > config_.max_patch_fit_m;
    p.placed = true;
    send_transform(p, key);
    return true;
}

bool RgFieldCropView::area_has_field(std::int64_t west_mm, std::int64_t south_mm, std::int64_t east_mm, std::int64_t north_mm) const {
    if (geometry_ == nullptr) return false;
    geometry_->candidates({west_mm, south_mm, east_mm, north_mm}, 0, candidates_);
    return !candidates_.empty();
}

void RgFieldCropView::sync_lid_now() {
    if (terrain_ == nullptr) return;
    if (!tier_.lid || !lid_on_ || !crop_on_ || geometry_ == nullptr) {
        terrain_->clear_lid();
        return;
    }
    const double e0 = terrain_->session_e0_m(), n0 = terrain_->session_n0_m();
    terrain_->sync_lid(lid_material_, camera_.x, camera_.y, config_.lid_range_m, [this, e0, n0](double x0, double y0, double x1, double y1) {
        return area_has_field(static_cast<std::int64_t>(std::llround((e0 + x0) * 1000.0)), static_cast<std::int64_t>(std::llround((n0 + y0) * 1000.0)),
                              static_cast<std::int64_t>(std::llround((e0 + x1) * 1000.0)), static_cast<std::int64_t>(std::llround((n0 + y1) * 1000.0)));
    });
}

void RgFieldCropView::step(const Vector3& render_origin, const Vector3& camera, int place_budget, bool force_lid) {
    RenderingServer* rs = RenderingServer::get_singleton();
    const bool moved_origin = render_origin != origin_;
    origin_ = render_origin;
    camera_ = camera;
    const double e0 = terrain_->session_e0_m(), n0 = terrain_->session_n0_m();

    // The camera's height over the ground under it: the number the picking and the band both read (the shaders get it as field_crop_camera.x).
    const auto ground = terrain_->ground_height_session(camera.x, camera.y);
    const double height = ground ? std::max(0.0, static_cast<double>(camera.z) - *ground) : 0.0;
    rs->global_shader_parameter_set("field_crop_camera", Vector2(static_cast<real_t>(height), 0.0f));

    // A new geometry (the field board moved): look again at what every patch holds.
    bool geometry_changed = false;
    if (terrain_->field_geometry_version() != geometry_version_) {
        geometry_ = terrain_->field_geometry();
        geometry_version_ = terrain_->field_geometry_version();
        geometry_changed = true;
    }
    const std::int64_t size = config_.patch_mm;
    const auto touches = [this, size](const Key& k) {
        const std::int64_t side = k.kind == 2 ? size / 2 : size;
        const std::int64_t e = static_cast<std::int64_t>(k.x) * side, n = static_cast<std::int64_t>(k.y) * side;
        return area_has_field(e, n, e + side, n + side);
    };

    const std::int64_t cam_e = static_cast<std::int64_t>(std::llround((e0 + camera.x) * 1000.0));
    const std::int64_t cam_n = static_cast<std::int64_t>(std::llround((n0 + camera.y) * 1000.0));
    std::vector<rg::CropPatch> tufts, clumps;
    if (crop_on_ && tufts_on_ && tier_.tuft_reach_m > 0.0) rg::pick_tuft_patches(cam_e, cam_n, height, tier_.tuft_full_m, tier_.tuft_reach_m, config_.patch_mm, tufts);
    if (crop_on_ && billboards_on_ && tier_.billboards) rg::pick_billboard_patches(cam_e, cam_n, height, band_start_m_, config_.mid_m, config_.mid_band_m, config_.reach_m, config_.patch_mm, clumps);

    // Patches that left the ring give their instance back (a patch that holds no field never had one); the rest keep it, so a camera
    // that stands still costs nothing here.
    std::map<Key, std::int8_t> wanted;
    for (const rg::CropPatch& t : tufts) wanted[Key{0, t.px, t.py, 0}] = static_cast<std::int8_t>(t.density);
    for (const rg::CropPatch& t : clumps) wanted[Key{1, t.px, t.py, static_cast<std::int8_t>(t.density)}] = static_cast<std::int8_t>(t.density);
    // A withheld billboard patch is served by its four quarters.
    const auto quarters = [&](const rg::CropPatch& t, const auto& fn) {
        const auto parent = patches_.find(Key{1, t.px, t.py, static_cast<std::int8_t>(t.density)});
        if (parent == patches_.end() || !parent->second.placed || !parent->second.withheld) return;
        for (int qy = 0; qy < 2; ++qy)
            for (int qx = 0; qx < 2; ++qx) fn(Key{2, 2 * t.px + qx, 2 * t.py + qy, static_cast<std::int8_t>(t.density)});
    };
    for (const rg::CropPatch& t : clumps) quarters(t, [&](const Key& k) { wanted[k] = static_cast<std::int8_t>(k.density); });
    for (auto it = patches_.begin(); it != patches_.end();) {
        if (wanted.count(it->first) == 0) {
            free_patch_instance(it->second);
            it = patches_.erase(it);
        } else {
            ++it;
        }
    }
    if (geometry_changed)
        for (auto& kv : patches_) kv.second.active = touches(kv.first);

    const double t_now = now_ms();
    const auto serve = [&](const Key& key, std::int8_t density) {
        auto it = patches_.find(key);
        if (it == patches_.end()) {
            Patch fresh;
            fresh.active = touches(key);
            it = patches_.emplace(key, fresh).first;
        }
        Patch& p = it->second;
        p.density = density;
        if (!p.active) {
            free_patch_instance(p);
            return;
        }
        if (!p.placed) {
            if (place_budget <= 0 || t_now < p.retry_ms) return;
            acquire_instance(p);
            --place_budget;
            if (!place(p, key)) {
                p.retry_ms = t_now + kRetryMs;
                rs->instance_set_visible(p.instance, false);
                return;
            }
        }
        if (p.shown != p.density) {
            p.shown = p.density;
            const bool tuft = key.kind == 0;
            rs->instance_set_base(p.instance, tuft ? tuft_multimesh_[p.density] : (key.kind == 2 ? billboard_quarter_multimesh_[p.density] : billboard_multimesh_[p.density]));
            rs->instance_geometry_set_material_override(p.instance, tuft ? tuft_material_[p.density] : billboard_material_[p.density]);
            const real_t pm = static_cast<real_t>(key_side_m(key));
            if (tuft) {
                rs->instance_set_custom_aabb(p.instance, AABB(Vector3(-2.0f, -2.0f, -2.0f), Vector3(pm + 4.0f, static_cast<real_t>(kCropHeightMaxM) + 4.0f, pm + 4.0f)));
            } else {
                const real_t m = static_cast<real_t>(config_.cell_m[p.density]);
                rs->instance_set_custom_aabb(p.instance, AABB(Vector3(-m, -4.0f, -m), Vector3(pm + 2.0f * m, static_cast<real_t>(kBillboardHeightMaxM) + 4.0f, pm + 2.0f * m)));
            }
        }
        rs->instance_set_visible(p.instance, !p.withheld);
    };
    for (const rg::CropPatch& t : tufts) serve(Key{0, t.px, t.py, 0}, static_cast<std::int8_t>(t.density));
    for (const rg::CropPatch& t : clumps) serve(Key{1, t.px, t.py, static_cast<std::int8_t>(t.density)}, static_cast<std::int8_t>(t.density));
    for (const rg::CropPatch& t : clumps) quarters(t, [&](const Key& k) { serve(k, k.density); });

    if (moved_origin)
        for (auto& kv : patches_)
            if (kv.second.placed && kv.second.instance.is_valid()) send_transform(kv.second, kv.first);

    if (force_lid || t_now - lid_ms_ >= kLidRefreshMs) {
        lid_ms_ = t_now;
        sync_lid_now();
    }
}

bool RgFieldCropView::is_ready() const {
    if (!open_ || !crop_on_ || geometry_ == nullptr) return false;
    for (const auto& kv : patches_)
        if (kv.second.active && !kv.second.placed) return false;
    return true;
}

void RgFieldCropView::update(const Vector3& render_origin, const Vector3& camera) {
    if (!open_) return;
    terrain_ = live_terrain();
    if (terrain_ == nullptr) return;
    const double t0 = now_ms();
    step(render_origin, camera, config_.patches_per_frame, false);
    update_ms_last_ = now_ms() - t0;
    update_ms_[update_at_] = update_ms_last_;
    update_at_ = (update_at_ + 1) % update_ms_.size();
}

void RgFieldCropView::flush() {
    if (!open_) return;
    terrain_ = live_terrain();
    if (terrain_ == nullptr) return;
    for (auto& kv : patches_) kv.second.retry_ms = 0.0;
    step(origin_, camera_, 1 << 20, true);
}

void RgFieldCropView::set_band_mode(int mode) {
    if (RenderingServer* rs = RenderingServer::get_singleton()) rs->global_shader_parameter_set("field_band_mode", mode);
}

void RgFieldCropView::set_tufts_visible(bool on) { tufts_on_ = on; }

void RgFieldCropView::set_billboards_visible(bool on) { billboards_on_ = on; }

void RgFieldCropView::set_lid_visible(bool on) {
    lid_on_ = on;
    if (open_ && !on)
        if (RgTerrainView* t = live_terrain()) t->clear_lid();
    lid_ms_ = -1e30;
}

Dictionary RgFieldCropView::stats() const {
    Dictionary d;
    int tuft[2] = {0, 0}, clump[2] = {0, 0}, quarters = 0;
    for (const auto& kv : patches_) {
        const Patch& p = kv.second;
        if (!p.active || !p.placed) continue;
        if (kv.first.kind == 0) ++tuft[p.density == 0 ? 0 : 1];
        else if (kv.first.kind == 1) ++clump[p.density == 0 ? 0 : 1];
        else ++quarters;
    }
    d["tuft_patches_full"] = tuft[0];
    d["tuft_patches_quarter"] = tuft[1];
    d["billboard_patches_small"] = clump[0];
    d["billboard_patches_big"] = clump[1];
    d["billboard_quarters"] = quarters;   // quarter patches standing in for a billboard patch the plane could not follow
    d["held"] = static_cast<int64_t>(patches_.size());
    d["idle"] = static_cast<int64_t>(idle_.size());
    const RgTerrainView* t = live_terrain();
    d["lid_chunks"] = t != nullptr ? t->lid_chunk_count() : static_cast<int64_t>(0);
    // Over the patches placed now: the worst misfit of the ones drawn, and the ones withheld (count, worst).
    double drawn_max[2] = {0.0, 0.0}, withheld_max[2] = {0.0, 0.0};
    std::int64_t withheld[2] = {0, 0}, split = 0;
    for (const auto& kv : patches_) {
        const Patch& p = kv.second;
        if (!p.active || !p.placed) continue;
        const int k = kv.first.kind == 0 ? 0 : 1;
        if (p.withheld && kv.first.kind == 1) {
            ++split;   // withheld whole, drawn as four quarters
        } else if (p.withheld) {
            ++withheld[k];
            withheld_max[k] = std::max(withheld_max[k], p.misfit_m);
        } else {
            drawn_max[k] = std::max(drawn_max[k], p.misfit_m);
        }
    }
    d["misfit_max_m"] = drawn_max[0];
    d["withheld"] = withheld[0];
    d["withheld_misfit_max_m"] = withheld_max[0];
    d["billboard_misfit_max_m"] = drawn_max[1];
    d["billboard_split"] = split;
    d["billboard_withheld"] = withheld[1];   // quarters the plane still cannot follow
    d["billboard_withheld_misfit_max_m"] = withheld_max[1];
    d["update_ms_last"] = update_ms_last_;
    std::vector<double> c;
    for (double x : update_ms_)
        if (x > 0.0) c.push_back(x);
    std::sort(c.begin(), c.end());
    d["update_ms_p99"] = c.empty() ? 0.0 : c[std::min(c.size() - 1, static_cast<std::size_t>(0.99 * static_cast<double>(c.size())))];
    d["update_ms_max"] = c.empty() ? 0.0 : c.back();
    d["crop_on"] = crop_on_;
    d["tier"] = String::utf8(tier_.id.c_str());
    d["band_start_m"] = band_start_m_;  // the handover band field_crop_band carries (start, end), for tools
    d["band_end_m"] = band_end_m_;
    return d;
}

} // namespace rg_godot
