#include "rg_terrain_view.h"

#include "frame_convert.h"
#include "rg_simulation.h"

#include "ps/math/pose.h"
#include "ps/math/quat.h"
#include "ps/math/vec3.h"
#include "ps/types.h"

#include "g2m/world/height_sampler.h"
#include "g2m/world/building_mesh.h"
#include "g2m/world/road_paint.h"
#include "rg/crop_looks.h"
#include "rg/climate.h"
#include "rg/crops.h"
#include "rg/field_looks.h"
#include "rg/field_weather_trend.h"
#include "rg/flat_tangent.h"

#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_color_array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

using godot::D_METHOD;
using godot::String;

namespace rg_godot {

namespace {

std::string to_std_string(const String& s) { return std::string(s.utf8().get_data()); }

// Streamer options. initial_build_threads: the cold initial build is IO/derive bound (every chunk blocks on
// gather_window), so it is not capped at 8 like the geo2map default; RG_VIEW_INITIAL_THREADS overrides for A/B runs.
// build_threads: the world config's view_stream.build_threads (0 = the streamer's own default, the synthetic view).
rg::TerrainViewStreamer::Options view_streamer_options(unsigned build_threads = 0) {
    rg::TerrainViewStreamer::Options o{};
    if (build_threads > 0) o.build_threads = build_threads;
    const char* env = std::getenv("RG_VIEW_INITIAL_THREADS");
    const long v = env != nullptr ? std::strtol(env, nullptr, 10) : 0;
    if (v > 0) o.initial_build_threads = static_cast<unsigned>(v);
    // Measurement override of view_stream.build_threads (forward render corridor A/B runs).
    const char* bt = std::getenv("RG_VIEW_BUILD_THREADS");
    const long b = bt != nullptr ? std::strtol(bt, nullptr, 10) : 0;
    if (b > 0) o.build_threads = static_cast<unsigned>(b);
    return o;
}

} // namespace

godot::Dictionary RgTerrainView::get_road_lod() const {
    // world_config "view_stream.road_lod": steps = coarse steps in use (0 = off), the per-step distances, hysteresis.
    godot::Dictionary out;out["steps"]=0;out["step_distance_m"]=godot::PackedFloat64Array();out["hysteresis_m"]=0.0;out["road_threads"]=terrain_?static_cast<int64_t>(terrain_->view_stream().road_threads):1;
    if(!terrain_||terrain_->road_lod_steps()==0)return out;
    const auto& vs=terrain_->view_stream();godot::PackedFloat64Array distances;
    for(const double d:vs.road_lod_step_distance_m)distances.push_back(d);
    out["steps"]=static_cast<int64_t>(vs.road_lod_step_distance_m.size());out["step_distance_m"]=distances;out["hysteresis_m"]=vs.road_lod_hysteresis_m;
    return out;
}
bool RgTerrainView::get_drone_lead() const {
    return terrain_ ? terrain_->view_stream().drone_lead : rg::WorldConfig::ViewStream{}.drone_lead;
}

RgTerrainView::~RgTerrainView() {
    if (owns_terrain_ && terrain_) terrain_->cancel_waits(); // the joins below must not sit out a tile derive
    stop_fields(); // its fetch holds terrain_
    join_preview();
    reset_packing(); // pack_job_ is declared before chunks_, which its worker reads
    cancel_heal_rebuild();
    streamer_.reset(); // cancel + join the worker before anything else goes
    free_all_uploaded();
}

void RgTerrainView::reset_chunks() {
    reset_packing(); // the worker reads chunks_
    free_all_uploaded();
    chunks_.clear();
    index_of_.clear();
    next_upload_index_ = 0;
    field_stamp_.clear();
    ++field_set_serial_;
    field_sweeping_ = false;
    bulk_loading_ = false;
    diff_in_progress_ = false;
    diff_serial_ = 0;
    diff_removed_.clear();
    diff_replaced_.clear();
    diff_remove_next_ = 0;
    last_diff_added_ = 0;
    last_diff_removed_ = 0;
    last_remove_ms_ = 0.0;
    diffs_applied_ = 0;
    diff_errors_ = 0;
}

void RgTerrainView::join_preview() {
    // build_initial cannot be cancelled: wait for it (it reads terrain_ and owns streamer_'s build).
    if (preview_future_.valid()) preview_future_.wait();
    preview_future_ = std::future<void>();
    preview_chunks_.clear();
    preview_state_ = PreviewState::Idle;
}

void RgTerrainView::teardown_terrain() {
    if (owns_terrain_ && terrain_) terrain_->cancel_waits(); // the joins below must not sit out a tile derive
    stop_fields(); // before terrain_: its fetch and the board belong to the terrain
    join_preview();
    cancel_heal_rebuild();
    if (heal_future_.valid()) heal_future_.wait(); // the re-carve thread reads terrain_
    streamer_.reset(); // before terrain_: its TerrainViewSource points into it
    reset_chunks();
    terrain_.reset();
    owns_terrain_ = false;
    synthetic_.reset();
    spawn_x_session_ = 0.0;
    spawn_y_session_ = 0.0;
}

bool RgTerrainView::initialize(const String& world_config_absolute_path) {
    teardown_terrain();

    std::string err;
    auto config = rg::load_world_config(to_std_string(world_config_absolute_path), &err);
    if (!config.has_value()) {
        last_error_ = String(err.c_str());
        return false;
    }

    std::string open_err;
    terrain_ = rg::WorldTerrain::open(*config, &open_err); // unique_ptr -> shared_ptr (refcount 1)
    if (terrain_ == nullptr) {
        last_error_ = String(open_err.c_str());
        return false;
    }
    owns_terrain_ = true;

    spawn_x_session_ = config->spawn.e - config->session_origin_utm.e0;
    spawn_y_session_ = config->spawn.n - config->session_origin_utm.n0;

    last_error_ = String();
    return true;
}

bool RgTerrainView::initialize_shared(RgSimulation* sim) {
    teardown_terrain();

    if (sim == nullptr) {
        last_error_ = String("RgTerrainView::initialize_shared: null RgSimulation");
        return false;
    }
    std::shared_ptr<rg::WorldTerrain> shared = sim->shared_world_terrain();
    if (shared == nullptr) {
        last_error_ = String("RgTerrainView::initialize_shared: RgSimulation has no terrain-mode Session");
        return false;
    }
    terrain_ = std::move(shared); // shares ownership with the Session's TerrainModeConfig - no second decode

    last_error_ = String();
    return true;
}

void RgTerrainView::release() {
    teardown_terrain();
    last_error_ = String();
}

bool RgTerrainView::load_preview(float spawn_x, float spawn_y) {
    if (terrain_ == nullptr) {
        last_error_ = String("RgTerrainView::load_preview: initialize() was not called successfully first");
        return false;
    }

    join_preview();

    cancel_heal_rebuild();
    streamer_.reset();
    reset_chunks();
    total_upload_time_ms_ = 0.0;

    apply_view_lod_to_terrain();
    // R8: the preview's own chunk set is the streamer's initial selection
    // (TerrainViewStreamer::build_initial == build_static_view for the same
    // point, same chunk order), so update_focus() can stream from here on.
    streamer_ = std::make_unique<rg::TerrainViewStreamer>(terrain_->view_source(),
                                                          view_streamer_options(terrain_->view_stream().build_threads));
    const auto start = std::chrono::steady_clock::now();
    streamer_->build_initial(static_cast<double>(spawn_x), static_cast<double>(spawn_y), chunks_);
    const auto end = std::chrono::steady_clock::now();
    last_build_time_ms_ = std::chrono::duration<double, std::milli>(end - start).count();
    for (std::size_t i = 0; i < chunks_.size(); ++i) {
        index_of_[chunks_[i].key] = i;
    }
    bulk_loading_ = true;
    start_packing(0);

    mesh_rids_.reserve(chunks_.size());
    instance_rids_.reserve(chunks_.size());
    last_error_ = String();
    return true;
}

bool RgTerrainView::begin_preview(float spawn_x, float spawn_y) {
    if (terrain_ == nullptr) {
        last_error_ = String("RgTerrainView::begin_preview: initialize() was not called successfully first");
        return false;
    }
    join_preview();
    cancel_heal_rebuild();
    streamer_.reset();
    reset_chunks();
    total_upload_time_ms_ = 0.0;

    apply_view_lod_to_terrain();
    preview_progress_ = std::make_shared<rg::ViewBuildProgress>();
    rg::TerrainViewSource source = terrain_->view_source();
    rg::announce_view_build_total(source, static_cast<double>(spawn_x), static_cast<double>(spawn_y), *preview_progress_);
    rg::attach_view_build_progress(source, preview_progress_);
    streamer_ = std::make_unique<rg::TerrainViewStreamer>(std::move(source),
                                                          view_streamer_options(terrain_->view_stream().build_threads));
    preview_started_ = std::chrono::steady_clock::now();
    preview_state_ = PreviewState::Building;
    rg::TerrainViewStreamer* streamer = streamer_.get();
    const double x = static_cast<double>(spawn_x), y = static_cast<double>(spawn_y);
    preview_future_ = std::async(std::launch::async, [this, streamer, x, y]() {
        streamer->build_initial(x, y, preview_chunks_);
    });
    last_error_ = String();
    return true;
}

godot::Dictionary RgTerrainView::poll_preview() {
    godot::Dictionary d;
    if (preview_state_ == PreviewState::Building && preview_future_.valid() &&
        preview_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
            preview_future_.get();
            last_build_time_ms_ =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - preview_started_).count();
            chunks_ = std::move(preview_chunks_);
            preview_chunks_.clear();
            for (std::size_t i = 0; i < chunks_.size(); ++i) index_of_[chunks_[i].key] = i;
            bulk_loading_ = true;
            start_packing(0);
            mesh_rids_.reserve(chunks_.size());
            instance_rids_.reserve(chunks_.size());
            preview_state_ = PreviewState::Ready;
        } catch (const std::exception& e) {
            last_error_ = String(e.what());
            preview_state_ = PreviewState::Failed;
        }
        preview_future_ = std::future<void>();
    }
    const char* name = "idle";
    switch (preview_state_) {
        case PreviewState::Building: name = "building"; break;
        case PreviewState::Ready: name = "ready"; break;
        case PreviewState::Failed: name = "error"; break;
        case PreviewState::Idle: break;
    }
    d["state"] = String(name);
    d["done"] = preview_progress_ ? static_cast<int64_t>(preview_progress_->done.load(std::memory_order_relaxed)) : 0;
    d["total"] = preview_progress_ ? static_cast<int64_t>(preview_progress_->total.load(std::memory_order_relaxed)) : 0;
    d["message"] = last_error_;
    return d;
}

bool RgTerrainView::load_synthetic_preview(double spawn_x, double spawn_y, double max_distance_m) {
    teardown_terrain();
    total_upload_time_ms_ = 0.0;
    synthetic_ = std::make_unique<rg::SyntheticTerrain>(464000.0, 5559000.0);
    g2m::mesh::LodParams params;
    if (max_distance_m > 0.0) params.max_distance_m = max_distance_m;
    streamer_ = std::make_unique<rg::TerrainViewStreamer>(synthetic_->view_source(params), view_streamer_options());
    const auto start = std::chrono::steady_clock::now();
    streamer_->build_initial(spawn_x, spawn_y, chunks_);
    last_build_time_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    for (std::size_t i = 0; i < chunks_.size(); ++i) index_of_[chunks_[i].key] = i;
    bulk_loading_ = true;
    start_packing(0);
    last_error_ = String();
    return true;
}

godot::Dictionary RgTerrainView::get_road_visual_tile(int x,int y,double lift,double line_width_m,int lod_step) {
    godot::Dictionary out;if(!terrain_)return out;
    lod_step=std::clamp(lod_step,0,terrain_->road_lod_steps());out["lod_step"]=lod_step;
    const g2m::TileKey key{terrain_->frame().zone(),2,x,y};rg::WorldTerrain::RoadTileTimes times;const auto shared=terrain_->road_visual_tile_shared(key,0.0,lod_step,&times);
    out["t_fetch_us"]=static_cast<int64_t>(times.fetch_us);out["t_build_us"]=static_cast<int64_t>(times.build_us);out["t_convert_us"]=static_cast<int64_t>(0);
    if(!shared)return out;
    const auto convert_started=std::chrono::steady_clock::now();
    // Render-only explicit paint; do not enlarge the physics/cache route mesh.
    g2m::world::RoadPaintOptions paint_options;paint_options.line_width_m=line_width_m;
    const auto paint=g2m::world::build_road_paint(*shared,paint_options);
    const auto& mesh=paint.mesh;
    out["native_paint_complete"]=paint.complete;out["paint_triangles"]=static_cast<int64_t>(paint.paint_triangles);
    godot::PackedVector3Array points,normals;godot::PackedVector2Array uv,uv2;godot::PackedColorArray colours;godot::PackedInt32Array indices;
    // Road clearing tier -> ARRAY_CUSTOM0 (one float per vertex, game/scripts/road_stream.gd declares the format). Every
    // other per-vertex channel is taken: COLOR is 4 x 8 bit (lanes, forward lanes, the flag bytes), UV/UV2 are (u, v) and
    // (width, fade), NORMAL is a constant up vector the shader reads as geometry. Encoded tier + 1, so a surface built
    // without the array (a debug script) reads 0 = no tier, the same as RoadRibbonVertex::road_tier 255 (g2m::kNoRoadTier).
    godot::PackedFloat32Array tiers;
    // One resize per array, then direct writes: per-element append() was a GDExtension call plus a possible
    // reallocation per vertex and per array (about 300 ms per tile, and the one stage that slowed with more road threads).
    const std::int64_t vertex_count=static_cast<std::int64_t>(mesh.vertices.size());
    tiers.resize(vertex_count);points.resize(vertex_count);normals.resize(vertex_count);uv.resize(vertex_count);uv2.resize(vertex_count);colours.resize(vertex_count);
    indices.resize(static_cast<std::int64_t>(mesh.indices.size()));
    {
        float* tier_out=tiers.ptrw();godot::Vector3* point_out=points.ptrw();godot::Vector3* normal_out=normals.ptrw();
        godot::Vector2* uv_out=uv.ptrw();godot::Vector2* uv2_out=uv2.ptrw();godot::Color* colour_out=colours.ptrw();
        const float lift_f=static_cast<float>(lift);
        for(std::int64_t i=0;i<vertex_count;++i){
            const auto& v=mesh.vertices[static_cast<std::size_t>(i)];
            tier_out[i]=v.road_tier>=0.f&&v.road_tier<6.f?v.road_tier+1.f:0.f;
            point_out[i]=godot::Vector3(-v.y,v.z+lift_f,-v.x);normal_out[i]=godot::Vector3(0,1,0);
            uv_out[i]=godot::Vector2(v.u,v.v);uv2_out[i]=godot::Vector2(v.width,v.fade);
            const int flags=static_cast<int>(v.flags)|(v.verge>.5f?256:0);
            colour_out[i]=godot::Color(v.lanes/32,v.forward/32,static_cast<float>(flags&255)/255,static_cast<float>(flags>>8)/255);
        }
        std::int32_t* index_out=indices.ptrw();
        for(std::size_t i=0;i<mesh.indices.size();++i)index_out[i]=static_cast<std::int32_t>(mesh.indices[i]);
    }
    out["vertices"]=points;out["normals"]=normals;out["uv"]=uv;out["uv2"]=uv2;out["colours"]=colours;out["indices"]=indices;out["tiers"]=tiers;
    out["t_convert_us"]=static_cast<int64_t>(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-convert_started).count());
    out["origin_session"]=godot::Vector3(static_cast<double>(x)*1024-terrain_->frame().e0_m(),static_cast<double>(y)*1024-terrain_->frame().n0_m(),0);return out;
}

godot::Dictionary RgTerrainView::get_rail_info() const {
    godot::Dictionary out;
    const auto config=terrain_?terrain_->rail_config():nullptr;
    out["enabled"]=terrain_&&terrain_->has_rail_layer()&&config;
    out["view_distance_m"]=config?config->view_distance_m:0.0;
    return out;
}

godot::Dictionary RgTerrainView::get_rail_tile(int x,int y) {
    godot::Dictionary out;if(!terrain_||!terrain_->has_rail_layer())return out;
    const auto config=terrain_->rail_config();if(!config)return out;
    const g2m::TileKey key{terrain_->frame().zone(),2,x,y};
    const auto tile=terrain_->rail_tile(key,g2m::world::Priority::Render);
    if(!tile||tile->pieces.empty())return out;
    const rg::RailTileMesh built=rg::build_rail_tile_mesh(*tile,*config);
    const auto& mesh=built.mesh;if(mesh.empty())return out;
    // (east, north, up) -> Godot (-north, up, -east) is a proper rotation, so the builder's counter-clockwise triangles
    // stay counter-clockwise; Godot's front faces are clockwise, so the indices are reversed here.
    godot::PackedVector3Array points,normals;godot::PackedColorArray colours;godot::PackedInt32Array indices;
    const std::size_t count=mesh.vertex_count();points.resize(static_cast<int64_t>(count));normals.resize(static_cast<int64_t>(count));colours.resize(static_cast<int64_t>(count));
    for(std::size_t i=0;i<count;++i){
        points.set(static_cast<int64_t>(i),{-mesh.positions[3*i+1],mesh.positions[3*i+2],-mesh.positions[3*i]});
        normals.set(static_cast<int64_t>(i),{-mesh.normals[3*i+1],mesh.normals[3*i+2],-mesh.normals[3*i]});
        colours.set(static_cast<int64_t>(i),godot::Color(mesh.colours[3*i],mesh.colours[3*i+1],mesh.colours[3*i+2]));
    }
    indices.resize(static_cast<int64_t>(mesh.indices.size()));
    for(std::size_t t=0;t+2<mesh.indices.size();t+=3){
        indices.set(static_cast<int64_t>(t),static_cast<int32_t>(mesh.indices[t]));
        indices.set(static_cast<int64_t>(t+1),static_cast<int32_t>(mesh.indices[t+2]));
        indices.set(static_cast<int64_t>(t+2),static_cast<int32_t>(mesh.indices[t+1]));
    }
    out["vertices"]=points;out["normals"]=normals;out["colours"]=colours;out["indices"]=indices;
    out["origin_session"]=godot::Vector3(static_cast<double>(x)*1024-terrain_->frame().e0_m(),static_cast<double>(y)*1024-terrain_->frame().n0_m(),0);
    return out;
}

godot::Dictionary RgTerrainView::get_building_tile(int x,int y,double min_height,double fallback,double storey) {
    godot::Dictionary output;godot::Array buildings;if(!terrain_)return output;
    const g2m::TileKey key{terrain_->frame().zone(),2,x,y};
    for(const auto& b:terrain_->buildings_tile(key,min_height,fallback,storey)) {
        godot::Dictionary item;item["id"]=b.id;item["relation"]=b.relation;item["height"]=b.height;item["base"]=b.base;item["bottom"]=b.bottom;
        item["type"]=godot::String(b.type.c_str());item["min_height"]=b.min_height;
        item["height_source"]=godot::String(b.height_source.c_str());item["colour"]=godot::String(b.colour.c_str());
        item["roof_shape"]=godot::String(b.roof_shape.c_str());item["roof_direction"]=godot::String(b.roof_direction.c_str());item["roof_orientation"]=godot::String(b.roof_orientation.c_str());
        godot::Array outer,inner;
        const auto rings=[&](const auto& source,godot::Array& target){for(const auto& ring:source){godot::PackedVector2Array points;for(auto p:ring)points.append({static_cast<float>(p.e-x*1024),static_cast<float>(p.n-y*1024)});target.append(points);}};
        rings(b.outers,outer);rings(b.inners,inner);item["outers"]=outer;item["inners"]=inner;buildings.append(item);
    }
    output["buildings"]=buildings;output["origin_session"]=godot::Vector3(static_cast<double>(x)*1024-terrain_->frame().e0_m(),static_cast<double>(y)*1024-terrain_->frame().n0_m(),0);
    return output;
}

godot::Dictionary RgTerrainView::get_building_mesh_tile(int x,int y,double min_height,double fallback,double storey,double skyline) {
    godot::Dictionary out;if(!terrain_)return out;
    const g2m::TileKey key{terrain_->frame().zone(),2,x,y};
    godot::PackedVector3Array points[2][8],normals[2][8];godot::PackedColorArray colours[2][8];godot::PackedVector2Array uv[2][8];std::vector<float> tangents[2][8];
    std::int64_t unsupported=0,window_count=0,building_count=0,doors=0,chimneys=0,pitched=0,directed=0,directed_supported=0;
    g2m::world::BuildingMeshOptions options;options.origin_e=static_cast<double>(x)*1024;options.origin_n=static_cast<double>(y)*1024;options.storey_height_m=storey;
    for(const auto& b:terrain_->buildings_tile(key,min_height,fallback,storey)) {
        const int tier=b.height>=skyline?1:0;options.facade_detail=tier==0;
        const auto mesh=g2m::world::build_building_mesh(b,options);unsupported+=mesh.unsupported_roof;window_count+=mesh.windows;doors+=mesh.doors;chimneys+=mesh.chimneys;pitched+=mesh.roof!=g2m::world::RoofForm::Flat;++building_count;
        if(!b.roof_direction.empty()){++directed;if(!mesh.unsupported_roof&&mesh.roof!=g2m::world::RoofForm::Flat)++directed_supported;}
        // Native CCW -> Godot clockwise; E/N/up -> -N/up/-E.
        const auto to_godot=[](const std::array<float,3>& p){return std::array<float,3>{-p[1],p[2],-p[0]};};
        for(std::size_t i=0;i+2<mesh.vertices.size();i+=3){
            const auto& a=mesh.vertices[i];const auto& b=mesh.vertices[i+2];const auto& c=mesh.vertices[i+1];
            const rg::UvGradient gradient=rg::triangle_uv_gradient(to_godot(a.position),to_godot(b.position),to_godot(c.position),a.uv,b.uv,c.uv);
            for(const auto* vertex:{&a,&b,&c}){
                const auto& v=*vertex;const auto material=static_cast<unsigned>(v.material);
                const auto p=to_godot(v.position);const auto n=to_godot(v.normal);
                points[tier][material].append({p[0],p[1],p[2]});
                normals[tier][material].append({n[0],n[1],n[2]});colours[tier][material].append({v.colour[0],v.colour[1],v.colour[2]});
                uv[tier][material].append({v.uv[0],v.uv[1]});
                const rg::VertexTangent tangent=rg::vertex_tangent(gradient,n);
                tangents[tier][material].insert(tangents[tier][material].end(),{tangent.tangent[0],tangent.tangent[1],tangent.tangent[2],tangent.sign});
            }
        }
    }
    for(int tier=0;tier<2;++tier){godot::Array surfaces;
        for(int material=0;material<8;++material){if(points[tier][material].is_empty())continue;
            godot::PackedFloat32Array packed_tangents;packed_tangents.resize(static_cast<std::int64_t>(tangents[tier][material].size()));
            std::memcpy(packed_tangents.ptrw(),tangents[tier][material].data(),tangents[tier][material].size()*sizeof(float));
            godot::Array arrays;arrays.append(points[tier][material]);arrays.append(normals[tier][material]);arrays.append(colours[tier][material]);arrays.append(uv[tier][material]);arrays.append(packed_tangents);
            godot::Dictionary surface;surface["material"]=material;surface["arrays"]=arrays;surfaces.append(surface);}
        out[tier==0?"near":"tall"]=surfaces;}
    out["origin_session"]=godot::Vector3(options.origin_e-terrain_->frame().e0_m(),options.origin_n-terrain_->frame().n0_m(),0);
    out["doors"]=doors;out["chimneys"]=chimneys;out["pitched_roofs"]=pitched;
    out["mapped_roof_directions"]=directed;out["supported_roof_directions"]=directed_supported;
    out["unsupported_roofs"]=unsupported;out["windows"]=window_count;out["building_count"]=building_count;return out;
}

void RgTerrainView::set_render_origin(godot::Vector3 session_origin) {
    render_origin_session_ = session_origin;
    field_raster_origin_globals();
    for(const auto& [id,deck]:deck_instances_) {
        (void)id;godot::RenderingServer::get_singleton()->instance_set_transform(deck.instance,chunk_instance_transform(deck.chunk));
    }
    // Re-transform every ALREADY UPLOADED instance in place (a chunk not yet
    // uploaded picks up the new render_origin_session_ naturally when
    // upload_one_chunk eventually builds its transform - no separate
    // bookkeeping needed there).
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    for (std::size_t i = 0; i < instance_rids_.size(); ++i) {
        rs->instance_set_transform(instance_rids_[i], chunk_instance_transform(chunks_[i]));
    }
    const ps::Vec3 render_origin{static_cast<ps::real>(render_origin_session_.x), static_cast<ps::real>(render_origin_session_.y),
                                 static_cast<ps::real>(render_origin_session_.z)};
    for (const auto& kv : lid_)
        rs->instance_set_transform(kv.second.instance, iso_to_godot_transform(ps::Pose{ps::Vec3{kv.second.origin[0], kv.second.origin[1], kv.second.origin[2]}}, render_origin));
}

// The crop lid (see the header): the chunk's own mesh drawn again with the lid material. The chunk list is index-aligned with the RID
// lists, so a chunk is "uploaded" exactly when its index is below mesh_rids_.size(); a lid whose chunk was replaced (another mesh RID)
// is made again, one whose chunk left was freed with it (free_lid_of).
void RgTerrainView::sync_lid(const godot::RID& material, double camera_x, double camera_y, double range_m,
                             const std::function<bool(double, double, double, double)>& wanted) {
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs == nullptr || !is_inside_tree()) return;
    const godot::RID scenario = get_world_3d()->get_scenario();
    std::map<g2m::mesh::ChunkKey, LidInstance> kept;
    const std::size_t n = std::min({chunks_.size(), instance_rids_.size(), mesh_rids_.size()});
    const double size = static_cast<double>(g2m::mesh::kChunkQuads); // an L0 chunk: 64 quads of 1 m
    for (std::size_t i = 0; i < n; ++i) {
        const rg::RenderChunk& c = chunks_[i];
        if (c.key.level != 0 || !mesh_rids_[i].is_valid() || c.mesh.indices.empty()) continue;
        const double x0 = c.origin_session[0], y0 = c.origin_session[1];
        const double dx = std::max({x0 - camera_x, 0.0, camera_x - x0 - size}), dy = std::max({y0 - camera_y, 0.0, camera_y - y0 - size});
        if (dx * dx + dy * dy > range_m * range_m) continue;
        if (!wanted(x0, y0, x0 + size, y0 + size)) continue;
        auto it = lid_.find(c.key);
        if (it != lid_.end() && it->second.mesh == mesh_rids_[i]) {
            kept[c.key] = it->second;
            lid_.erase(it);
            continue;
        }
        if (it != lid_.end()) {
            rs->free_rid(it->second.instance);
            lid_.erase(it);
        }
        LidInstance l;
        l.mesh = mesh_rids_[i];
        for (int k = 0; k < 3; ++k) l.origin[k] = c.origin_session[k];
        l.instance = rs->instance_create2(l.mesh, scenario);
        rs->instance_geometry_set_material_override(l.instance, material);
        rs->instance_geometry_set_cast_shadows_setting(l.instance, godot::RenderingServer::SHADOW_CASTING_SETTING_OFF);
        rs->instance_set_extra_visibility_margin(l.instance, 4.0f); // the lid stands up to the crop's height over the chunk's bounds
        rs->instance_set_transform(l.instance, chunk_instance_transform(c));
        kept[c.key] = l;
    }
    for (const auto& kv : lid_) rs->free_rid(kv.second.instance);
    lid_ = std::move(kept);
}

void RgTerrainView::clear_lid() {
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs != nullptr)
        for (const auto& kv : lid_) rs->free_rid(kv.second.instance);
    lid_.clear();
}

void RgTerrainView::free_lid_of(const g2m::mesh::ChunkKey& key) {
    const auto it = lid_.find(key);
    if (it == lid_.end()) return;
    if (godot::RenderingServer* rs = godot::RenderingServer::get_singleton()) rs->free_rid(it->second.instance);
    lid_.erase(it);
}

double RgTerrainView::session_e0_m() const { return terrain_ != nullptr ? static_cast<double>(terrain_->frame().e0_m()) : 0.0; }
double RgTerrainView::session_n0_m() const { return terrain_ != nullptr ? static_cast<double>(terrain_->frame().n0_m()) : 0.0; }

std::optional<double> RgTerrainView::ground_height_session(double session_x, double session_y) const {
    if (terrain_ == nullptr) return std::nullopt;
    const auto& wt = terrain_;
    return g2m::world::sample_height_bilinear([&wt](const auto& key) { return wt->cached_height_tile(key); }, wt->frame().zone(), wt->frame().e0_m(),
                                              wt->frame().n0_m(), session_x, session_y);
}

void RgTerrainView::set_material(const godot::RID& material_rid) {
    material_rid_ = material_rid;
    // Re-tag every ALREADY UPLOADED mesh's surface 0 in place - a chunk not
    // yet uploaded picks up material_rid_ naturally when upload_one_chunk
    // eventually builds it (same "now and later" contract as
    // set_render_origin above).
    if (!material_rid_.is_valid()) {
        return;
    }
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    for (const godot::RID& mesh_rid : mesh_rids_) {
        rs->mesh_surface_set_material(mesh_rid, 0, material_rid_);
    }
}

std::int64_t RgTerrainView::get_total_vertex_count() const {
    std::int64_t total = 0;
    for (const rg::RenderChunk& chunk : chunks_) {
        total += static_cast<std::int64_t>(chunk.mesh.positions.size() / 3);
    }
    return total;
}

void RgTerrainView::set_upload_budget_per_frame(std::int64_t chunks_per_frame) {
    upload_budget_per_frame_ = chunks_per_frame > 0 ? chunks_per_frame : 1;
}

void RgTerrainView::set_upload_budget_ms(double budget_ms) { upload_budget_ms_ = budget_ms > 0.0 ? budget_ms : 0.0; }

void RgTerrainView::update_focus(double session_x, double session_y) {
    focus_vx_ = 0.0;
    focus_vy_ = 0.0;
    field_focus_ = std::make_pair(session_x, session_y);
    feed_field_focus();
    if (streamer_ != nullptr && preview_state_ != PreviewState::Building) {
        streamer_->update_focus(session_x, session_y);
    }
}

void RgTerrainView::update_focus_moving(double session_x, double session_y, double vx, double vy, double ref_x,
                                        double ref_y) {
    focus_vx_ = vx;
    focus_vy_ = vy;
    field_focus_ = std::make_pair(session_x, session_y);
    feed_field_focus();
    if (streamer_ != nullptr && preview_state_ != PreviewState::Building) {
        streamer_->update_focus(session_x, session_y, vx, vy, ref_x, ref_y);
    }
}

void RgTerrainView::set_view_lod(const godot::Dictionary& choice) {
    rg::LodChoice c;
    c.view_distance_m = static_cast<double>(choice.get("view_distance_m", 0.0));
    c.terrain_detail = static_cast<double>(choice.get("terrain_detail", 1.0));
    c.road_detail = godot::String(choice.get("road_detail", godot::String())).utf8().get_data();
    c.map_detail = static_cast<double>(choice.get("map_detail", 1.0));
    const bool changed = !has_lod_choice_ || !(c == lod_choice_);
    lod_choice_ = c;
    has_lod_choice_ = true;
    if (!changed || terrain_ == nullptr) return;
    apply_view_lod_to_terrain();
    if (streamer_ != nullptr) {
        cancel_heal_rebuild(); // a heal batch built with the old road policy must not be swapped in
        streamer_->set_source(terrain_->view_source());
    }
}

void RgTerrainView::apply_view_lod_to_terrain() {
    if (terrain_ == nullptr || !has_lod_choice_) return;
    terrain_->set_lod_params(rg::terrain_lod_params(terrain_->world_lod_params(), lod_choice_));
    const std::shared_ptr<const rg::LodSettingsSpec> spec = rg::active_lod_settings();
    terrain_->set_render_road_lod(rg::road_lod_for(spec.get(), lod_choice_.road_detail));
}

void RgTerrainView::set_carve_max_level(std::int64_t level) {
    if (terrain_) terrain_->set_carve_max_level(static_cast<int>(level));
}

std::int64_t RgTerrainView::get_carve_max_level() const { return terrain_ ? terrain_->carve_max_level() : 0; }

void RgTerrainView::set_upload_budget_max_ms(double budget_ms) {
    upload_budget_max_ms_ = budget_ms > 0.0 ? budget_ms : 0.0;
}

godot::Dictionary RgTerrainView::get_lod_coverage(double px, double py, double dx, double dy) const {
    godot::Dictionary d;
    if (!terrain_) return d;
    std::vector<g2m::mesh::ChunkKey> visible;
    visible.reserve(next_upload_index_);
    for (std::size_t i = 0; i < next_upload_index_ && i < chunks_.size(); ++i) visible.push_back(chunks_[i].key);
    const rg::LodCoverage c = rg::lod_coverage_ahead(visible, static_cast<double>(terrain_->frame().e0_m()),
                                                     static_cast<double>(terrain_->frame().n0_m()), px, py, dx, dy);
    for (int k = 0; k < 4; ++k) {
        d[godot::String("l") + godot::String::num_int64(k) + "_ahead_m"] = c.ahead_m[static_cast<std::size_t>(k)];
    }
    return d;
}

godot::Dictionary RgTerrainView::get_ground_check(double px, double py, double dx, double dy) {
    godot::Dictionary d;
    d["visible_above_m"] = -1000.0;
    d["at_offset_m"] = 0.0;
    d["visible_level"] = static_cast<std::int64_t>(-1);
    d["samples"] = static_cast<std::int64_t>(0);
    d["far_above_m"] = -1000.0;
    d["far_samples"] = static_cast<std::int64_t>(0);
    d["max_since_reset_m"] = ground_check_max_m_;
    if (!terrain_) return d;
    const double e0 = static_cast<double>(terrain_->frame().e0_m());
    const double n0 = static_cast<double>(terrain_->frame().n0_m());
    const double len = std::hypot(dx, dy);
    const double ux = len > 1e-9 ? dx / len : 0.0;
    const double uy = len > 1e-9 ? dy / len : 0.0;
    const auto zone = terrain_->frame().zone();
    const auto lookup = [this](const g2m::TileKey& key) { return terrain_->cached_height_tile(key); };
    double best = -1000.0;
    double best_offset = 0.0;
    int best_level = -1;
    std::int64_t samples = 0;
    double far_best = -1000.0;
    std::int64_t far_samples = 0;
    // 0/5/20/60 m: where the wheels are now and in the next ~1 s at 60 m/s; 150/300 m: the ground the car reaches
    // in ~1-2 s at 160 m/s (physics resident only as far as the sim's interest set reaches - missing tiles skip).
    for (const double offset : {0.0, 5.0, 20.0, 60.0, 150.0, 300.0}) {
        if (offset > 0.0 && len <= 1e-9) break;
        const double x = px + ux * offset;
        const double y = py + uy * offset;
        double visible = -1.0e9;
        int level = -1;
        for (std::size_t i = 0; i < next_upload_index_ && i < chunks_.size(); ++i) {
            double z = 0.0;
            if (rg::chunk_surface_height(chunks_[i], x + e0, y + n0, z) && z > visible) {
                visible = z;
                level = chunks_[i].key.level;
            }
        }
        if (level < 0) continue;
        const auto physics = g2m::world::sample_height_exact(lookup, zone, terrain_->frame().e0_m(),
                                                              terrain_->frame().n0_m(), x, y);
        if (!physics) continue;
        const double above = visible - *physics;
        if (offset >= 100.0) {
            ++far_samples;
            far_best = std::max(far_best, above);
            continue;
        }
        ++samples;
        if (above > best) {
            best = above;
            best_offset = offset;
            best_level = level;
        }
    }
    if (samples > 0) {
        ground_check_max_m_ = std::max(ground_check_max_m_, best);
        d["visible_above_m"] = best;
        d["at_offset_m"] = best_offset;
        d["visible_level"] = static_cast<std::int64_t>(best_level);
        d["samples"] = samples;
        d["max_since_reset_m"] = ground_check_max_m_;
    }
    d["far_above_m"] = far_best;
    d["far_samples"] = far_samples;
    return d;
}

godot::Dictionary RgTerrainView::get_bed_check(double px, double py, double dx, double dy, double ahead_m, std::int64_t max_samples) {
    godot::Dictionary d;
    d["samples"] = static_cast<std::int64_t>(0);
    d["above_max_m"] = -1000.0;
    d["above_p95_m"] = -1000.0;
    d["above_tolerance"] = static_cast<std::int64_t>(0);
    d["worst_level"] = static_cast<std::int64_t>(-1);
    d["worst_carve"] = static_cast<std::int64_t>(0);
    if (!terrain_) return d;
    const double e0 = static_cast<double>(terrain_->frame().e0_m());
    const double n0 = static_cast<double>(terrain_->frame().n0_m());
    const double len = std::hypot(dx, dy);
    const double ux = len > 1e-9 ? dx / len : 0.0;
    const double uy = len > 1e-9 ? dy / len : 0.0;
    const double r = std::max(ahead_m, 150.0);
    std::vector<std::array<double, 3>> all;
    terrain_->road_bed_points(px + e0 - r, px + e0 + r, py + n0 - r, py + n0 + r, 6, all);
    std::vector<std::array<double, 3>> beds;
    beds.reserve(all.size());
    for (const auto& p : all) {
        const double along = (p[0] - e0 - px) * ux + (p[1] - n0 - py) * uy;
        if (along >= -100.0 && along <= ahead_m) beds.push_back(p);
    }
    // Diagnostic probe on the main thread: keep a uniform subsample (statistics over a few hundred points are as good
    // as over thousands, and the cost stays at about a millisecond).
    if (max_samples > 0 && beds.size() > static_cast<std::size_t>(max_samples)) {
        std::vector<std::array<double, 3>> thinned;
        thinned.reserve(static_cast<std::size_t>(max_samples));
        const double step = static_cast<double>(beds.size()) / static_cast<double>(max_samples);
        for (std::int64_t k = 0; k < max_samples; ++k) thinned.push_back(beds[static_cast<std::size_t>(static_cast<double>(k) * step)]);
        beds.swap(thinned);
    }
    const rg::BedCheck c = rg::rendered_vs_bed(chunks_, next_upload_index_, beds);
    d["samples"] = static_cast<std::int64_t>(c.samples);
    d["above_max_m"] = c.above_max_m;
    d["above_p95_m"] = c.above_p95_m;
    d["above_tolerance"] = static_cast<std::int64_t>(c.above_tolerance);
    d["worst_level"] = static_cast<std::int64_t>(c.worst_level);
    d["worst_carve"] = static_cast<std::int64_t>(c.worst_carve);
    d["worst_x"] = c.worst_e - e0;
    d["worst_y"] = c.worst_n - n0;
    for (int k = 0; k < 4; ++k) {
        d[godot::String("l") + godot::String::num_int64(k) + "_above_max_m"] = c.above_max_by_level[static_cast<std::size_t>(k)];
        d[godot::String("l") + godot::String::num_int64(k) + "_samples"] = static_cast<std::int64_t>(c.samples_by_level[static_cast<std::size_t>(k)]);
    }
    return d;
}

void RgTerrainView::set_terrain_visible(bool visible) {
    terrain_visible_ = visible;
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs == nullptr) return;
    for (const godot::RID& rid : instance_rids_) {
        if (rid.is_valid()) rs->instance_set_visible(rid, visible);
    }
}

void RgTerrainView::set_cast_shadows(bool on) {
    cast_shadows_ = on;
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs == nullptr) return;
    const auto setting = on ? godot::RenderingServer::SHADOW_CASTING_SETTING_ON : godot::RenderingServer::SHADOW_CASTING_SETTING_OFF;
    for (const godot::RID& rid : instance_rids_) {
        if (rid.is_valid()) rs->instance_geometry_set_cast_shadows_setting(rid, setting);
    }
}

// Main-thread cost of this node's last _process, split into its three parts (RG_FRAME_SPIKE line in main.gd).
godot::Dictionary RgTerrainView::get_frame_costs() const {
    godot::Dictionary d;
    d["upload_ms"] = upload_ms_this_frame_;
    d["heal_ms"] = heal_ms_this_frame_;
    d["decks_ms"] = decks_ms_this_frame_;
    d["uploads_total"] = uploads_total_;
    d["upload_pack_ms_total"] = upload_pack_ms_total_;       // main thread: building the surface arrays
    d["upload_surface_ms_total"] = upload_surface_ms_total_; // main thread: mesh_add_surface_from_arrays + material
    d["upload_instance_ms_total"] = upload_instance_ms_total_; // main thread: instance create + transform
    d["pending_work"] = static_cast<std::int64_t>((chunks_.size() - std::min(next_upload_index_, chunks_.size())) +
                                                  (diff_removed_.size() - std::min(diff_remove_next_, diff_removed_.size())));
    return d;
}

godot::Dictionary RgTerrainView::take_report_stats() {
    godot::Dictionary d;
    d["upload_ms_avg"] = upload_ms_window_.mean();
    d["upload_ms_max"] = upload_ms_window_.max();
    d["frames"] = static_cast<std::int64_t>(upload_ms_window_.count());
    d["chunks_uploaded"] = chunks_uploaded_window_;
    d["chunks_uploaded_total"] = chunks_uploaded_total_;
    d["chunk_latency_p95_ms"] = latency_ms_window_.percentile(0.95);
    d["chunk_latency_max_ms"] = latency_ms_window_.max();
    d["budget_ms_avg"] = budget_ms_window_.mean();
    upload_ms_window_.clear();
    latency_ms_window_.clear();
    budget_ms_window_.clear();
    chunks_uploaded_window_ = 0;
    return d;
}

godot::Vector3 RgTerrainView::godot_to_session(godot::Vector3 godot_pos) const {
    const ps::Vec3 render_origin_session{static_cast<ps::real>(render_origin_session_.x),
                                         static_cast<ps::real>(render_origin_session_.y),
                                         static_cast<ps::real>(render_origin_session_.z)};
    const ps::Vec3 session = godot_to_iso(godot_pos, render_origin_session);
    return godot::Vector3(static_cast<float>(session.x), static_cast<float>(session.y), static_cast<float>(session.z));
}

bool RgTerrainView::is_stream_idle() const {
    return is_fully_uploaded() &&
           (streamer_ == nullptr || streamer_->phase() == rg::TerrainViewStreamer::Phase::Idle);
}

godot::Dictionary RgTerrainView::get_stream_stats() const {
    godot::Dictionary d;
    d["pending_adds"] = static_cast<std::int64_t>(chunks_.size() - next_upload_index_);
    d["pending_removals"] = static_cast<std::int64_t>(diff_removed_.size() - diff_remove_next_);
    d["last_diff_added"] = last_diff_added_;
    d["last_diff_removed"] = last_diff_removed_;
    d["upload_ms_this_frame"] = upload_ms_this_frame_;
    d["last_remove_ms"] = last_remove_ms_;
    d["diffs_applied"] = diffs_applied_;
    d["diff_errors"] = diff_errors_;
    d["resident_chunks"] = static_cast<std::int64_t>(chunks_.size());
    {
        std::int64_t fallback_chunks = 0;
        for (std::size_t i = 0; i < next_upload_index_ && i < chunks_.size(); ++i) {
            if (chunks_[i].carve == rg::ChunkCarve::Fallback) ++fallback_chunks;
        }
        d["fallback_chunks"] = fallback_chunks;
        d["healed_tiles_total"] = healed_tiles_total_;
        d["rebuilt_chunks_total"] = rebuilt_chunks_total_;
        d["lod_rebuilt_chunks_total"] = lod_rebuilt_chunks_total_;
        d["pending_replacements"] = static_cast<std::int64_t>(diff_replaced_.size());
        d["fallback_tiles"] = terrain_ ? static_cast<std::int64_t>(terrain_->fallback_tile_count()) : 0;
    }
    d["upload_budget_ms"] = current_budget_ms_;
    d["focus_speed_mps"] = std::hypot(focus_vx_, focus_vy_);
    if (streamer_ != nullptr) {
        const rg::TerrainViewStreamer::Stats st = streamer_->stats();
        d["selections_started"] = static_cast<std::int64_t>(st.selections_started);
        d["last_build_ms"] = st.last_build_ms;
        d["streamer_phase"] = static_cast<std::int64_t>(streamer_->phase());
    } else {
        d["selections_started"] = static_cast<std::int64_t>(0);
        d["last_build_ms"] = 0.0;
        d["streamer_phase"] = static_cast<std::int64_t>(0);
    }
    return d;
}

godot::Transform3D RgTerrainView::chunk_instance_transform(const rg::RenderChunk& chunk) const {
    // Both sides of this subtraction are session-local (east, north, up)
    // triples reinterpreted, unchanged, as a ps::Vec3 (Z-up, matching
    // TerrainChunkMesh::origin's own documented axes exactly) - iso_to_godot_
    // transform then applies the SAME fixed Z-up -> Y-up permutation this
    // adapter already uses for the chassis/ground (rg_simulation.cpp), so a
    // future milestone rendering both terrain and a vehicle in the same
    // scene sees them in one consistent, mutually-correct rotated frame
    // (PLAN.md R2.1: "Instance transform = the Z-up to Y-up basis from
    // frame_convert.h (exact permutation)").
    const ps::Vec3 chunk_origin_session{chunk.origin_session[0], chunk.origin_session[1], chunk.origin_session[2]};
    const ps::Vec3 render_origin_session{static_cast<ps::real>(render_origin_session_.x),
                                         static_cast<ps::real>(render_origin_session_.y),
                                         static_cast<ps::real>(render_origin_session_.z)};
    return iso_to_godot_transform(ps::Pose{chunk_origin_session}, render_origin_session);
}

void RgTerrainView::upload_one_chunk(const rg::RenderChunk& chunk, godot::Array* prepacked) {
    const auto start = std::chrono::steady_clock::now();

    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    const godot::RID mesh_rid = rs->mesh_create();

    // The surface arrays (terrain_surface_pack.h): normally built on the pack worker (pack_job_), else here. A chunk at
    // the imported region's coverage edge can have vertices but zero triangles (g2m::mesh::build_chunk leaves `indices`
    // empty where gather_window found nothing to triangulate - 24 of 488 chunks of the real home-r1 data at 20 km):
    // its arrays are empty and it gets no surface, because an EMPTY ARRAY_INDEX still sets Godot's ARRAY_FORMAT_INDEX
    // bit and then fails RenderingServer's surface validation ("index_array_len==NO_INDEX_ARRAY"). The mesh/instance RID
    // pair is still created either way - upload_one_chunk always appends exactly one entry to mesh_rids_/instance_rids_
    // per call, and set_render_origin()/chunk_instance_transform() index chunks_ and instance_rids_ in lockstep.
    godot::Array arrays = prepacked != nullptr ? std::move(*prepacked) : pack_chunk_surface(chunk);
    const auto packed_at = std::chrono::steady_clock::now();
    if (!arrays.is_empty()) {
        rs->mesh_add_surface_from_arrays(mesh_rid, godot::RenderingServer::PRIMITIVE_TRIANGLES, arrays);
        if (material_rid_.is_valid()) {
            rs->mesh_surface_set_material(mesh_rid, 0, material_rid_);
        }
    }
    const auto surface_at = std::chrono::steady_clock::now();

    const godot::RID scenario = get_world_3d().is_valid() ? get_world_3d()->get_scenario() : godot::RID();
    const godot::RID instance_rid = rs->instance_create2(mesh_rid, scenario);
    if (!terrain_visible_) rs->instance_set_visible(instance_rid, false);
    if (!cast_shadows_) rs->instance_geometry_set_cast_shadows_setting(instance_rid, godot::RenderingServer::SHADOW_CASTING_SETTING_OFF);
    rs->instance_set_transform(instance_rid, chunk_instance_transform(chunk));

    mesh_rids_.push_back(mesh_rid);
    instance_rids_.push_back(instance_rid);
    ++field_set_serial_;

    const auto end = std::chrono::steady_clock::now();
    total_upload_time_ms_ += std::chrono::duration<double, std::milli>(end - start).count();
    const auto ms = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    upload_pack_ms_total_ += ms(start, packed_at);
    upload_surface_ms_total_ += ms(packed_at, surface_at);
    upload_instance_ms_total_ += ms(surface_at, end);
    ++uploads_total_;
}

// Moves the surfaces the pack worker has finished into surfaces_ (main thread). Once a job's last chunk is taken its
// thread is joined (it only has its timing store left), so chunks_ may move again.
void RgTerrainView::drain_packed() {
    while (pack_taken_ < pack_job_.count() && pack_taken_ < pack_job_.packed()) {
        surfaces_.push_back(pack_job_.take(pack_taken_++));
    }
    if (pack_taken_ == pack_job_.count()) pack_job_.cancel_and_join();
}

bool RgTerrainView::pack_idle() {
    drain_packed();
    return pack_taken_ == pack_job_.count();
}

// Packs chunks_[first, chunks_.size()) on the worker. Every chunk ever appended to chunks_ goes through here, so the
// chunks waiting for upload are exactly surfaces_ (in order) followed by the job's range.
void RgTerrainView::start_packing(std::size_t first) {
    pack_job_.start(chunks_.data() + first, chunks_.size() - first);
    pack_taken_ = 0;
}

void RgTerrainView::reset_packing() {
    pack_job_.cancel_and_join();
    pack_job_.start(nullptr, 0);
    pack_taken_ = 0;
    surfaces_.clear();
}

// Uploads chunks_[next_upload_index_] if its surface is packed; false (nothing done) while the worker is still on it.
bool RgTerrainView::upload_next_chunk() {
    drain_packed();
    if (surfaces_.empty()) return false;
    godot::Array arrays = std::move(surfaces_.front());
    surfaces_.pop_front();
    upload_one_chunk(chunks_[next_upload_index_], &arrays);
    ++next_upload_index_;
    return true;
}

void RgTerrainView::sync_road_decks() {
    if(!terrain_) return;
    int uploaded=0;
    for(const auto& deck:terrain_->road_decks()) {
        const auto id=std::tuple{deck->way_id,static_cast<int>(std::round(deck->start_station)),static_cast<int>(std::round(deck->end_station))};
        if(deck_instances_.contains(id)) continue;
        DeckInstance instance;instance.chunk.mesh=deck->mesh;
        instance.chunk.origin_session[0]=deck->mesh.origin[0]-terrain_->frame().e0_m();
        instance.chunk.origin_session[1]=deck->mesh.origin[1]-terrain_->frame().n0_m();
        instance.chunk.rgba.assign(deck->mesh.positions.size()/3,deck->land_class==g2m::LandClass::PavedRoad?0x4c4c5200u:0x5c472900u);
        // Appearance is generated on geo2map's structure worker. Only the
        // rendering copy is extended; physics still consumes deck->mesh alone.
        const auto& visual=deck->appearance.mesh;
        const auto base=instance.chunk.mesh.positions.size()/3;
        if(!visual.positions.empty() && base+visual.positions.size()/3<65536){
            auto& mesh=instance.chunk.mesh;
            mesh.positions.insert(mesh.positions.end(),visual.positions.begin(),visual.positions.end());
            mesh.normals.insert(mesh.normals.end(),visual.normals.begin(),visual.normals.end());
            mesh.land_class.insert(mesh.land_class.end(),visual.land_class.begin(),visual.land_class.end());
            for(auto i:visual.indices)mesh.indices.push_back(static_cast<std::uint16_t>(base+i));
            instance.chunk.rgba.insert(instance.chunk.rgba.end(),visual.positions.size()/3,deck->appearance.rgba);
        }
        upload_one_chunk(instance.chunk);
        instance.mesh=mesh_rids_.back();instance.instance=instance_rids_.back();
        mesh_rids_.pop_back();instance_rids_.pop_back();
        deck_instances_.emplace(id,std::move(instance));
        if(++uploaded>=2) break;
    }
}

void RgTerrainView::free_all_uploaded() {
    clear_lid(); // before the meshes it draws
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs != nullptr) {
        for (const godot::RID& rid : instance_rids_) {
            if (rid.is_valid()) rs->free_rid(rid);
        }
        for (const godot::RID& rid : mesh_rids_) {
            if (rid.is_valid()) rs->free_rid(rid);
        }
    }
    if(rs) for(const auto& [id,deck]:deck_instances_) {
        (void)id;rs->free_rid(deck.instance);rs->free_rid(deck.mesh);
    }
    deck_instances_.clear();
    instance_rids_.clear();
    mesh_rids_.clear();
}

namespace {
std::uint8_t carve_of_tile(void* ctx, const g2m::TileKey& key) {
    return static_cast<std::uint8_t>(static_cast<rg::WorldTerrain*>(ctx)->tile_carve(key));
}
} // namespace

// Replaces the uploaded chunk at `index` by `fresh` (same key) without a hole: the new mesh is uploaded first, then the
// old RIDs are freed. mesh_rids_/instance_rids_/chunks_ stay index-aligned; next_upload_index_ and index_of_ are unchanged.
void RgTerrainView::replace_chunk_at(std::size_t index, rg::RenderChunk&& fresh) {
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    free_lid_of(chunks_[index].key); // its mesh goes; the next sync_lid draws the fresh one
    upload_one_chunk(fresh); // appends one RID pair at the back
    if (instance_rids_[index].is_valid()) rs->free_rid(instance_rids_[index]);
    if (mesh_rids_[index].is_valid()) rs->free_rid(mesh_rids_[index]);
    mesh_rids_[index] = mesh_rids_.back();
    instance_rids_[index] = instance_rids_.back();
    mesh_rids_.pop_back();
    instance_rids_.pop_back();
    field_stamp_.erase(fresh.key);
    chunks_[index] = std::move(fresh);
}

// Gray-patch fix (2026-10-13): a coarse (L1/L2) chunk built while the road surface was missing is an uncarved Fallback
// chunk - ground above the physics road bed, hiding the ribbons - and the streamer never rebuilds a key it already
// holds. Every 2 s, while the terrain reports Fallback tiles, they are re-carved on a background thread
// (WorldTerrain::heal_fallback_tiles); the resident chunks built from them (stale_fallback_chunks) are then rebuilt, at
// most 2 per frame, and swapped in place. A deterministic failure stays a Fallback and is retried only every 2 s.
void RgTerrainView::cancel_heal_rebuild() {
    heal_job_.cancel_and_join();
    heal_ready_.clear();
}

void RgTerrainView::heal_tick() {
    heal_swap_ms_ = 0.0;
    if (!terrain_) return;
    static const bool no_heal = std::getenv("RG_TERRAIN_NO_HEAL") != nullptr; // A/B aid for the gray-patch diagnosis
    if (no_heal) return;
    if (heal_future_.valid()) {
        if (heal_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) healed_tiles_total_ += static_cast<std::int64_t>(heal_future_.get());
    } else {
        const double now_s = static_cast<double>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()) / 1000.0;
        if (now_s >= heal_next_check_s_ && terrain_->fallback_tile_count() > 0) {
            heal_next_check_s_ = now_s + 2.0;
            rg::WorldTerrain* wt = terrain_.get();
            heal_future_ = std::async(std::launch::async, [wt]() { return wt->heal_fallback_tiles(); });
        }
    }
    // Rebuilds run on a worker (the tile lookups can block on a derivation); the frame only swaps finished chunks in.
    const auto swap_start = std::chrono::steady_clock::now();
    if (heal_ready_.empty()) heal_job_.take(heal_ready_);
    std::size_t swapped = 0;
    while (!heal_ready_.empty() && swapped < kHealSwapsPerFrame) {
        rg::RenderChunk fresh = std::move(heal_ready_.back());
        heal_ready_.pop_back();
        const auto it = index_of_.find(fresh.key);
        // Gone since the batch started, not uploaded yet, or already healed some other way: drop it.
        if (it == index_of_.end() || it->second >= next_upload_index_ || chunks_[it->second].carve != rg::ChunkCarve::Fallback) continue;
        replace_chunk_at(it->second, std::move(fresh));
        ++rebuilt_chunks_total_;
        ++swapped;
    }
    heal_swap_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - swap_start).count();
    if (!heal_ready_.empty() || heal_job_.busy()) return;

    rg::WorldTerrain* wt = terrain_.get();
    const auto stale = rg::stale_fallback_chunks(chunks_, next_upload_index_, [wt](const g2m::mesh::ChunkKey& key) {
        return rg::chunk_window_carve(key, wt, &carve_of_tile);
    });
    if (stale.empty()) return;
    std::vector<g2m::mesh::ChunkKey> keys;
    for (const std::size_t index : stale) {
        if (keys.size() >= kHealBatch) break;
        keys.push_back(chunks_[index].key);
    }
    const rg::TerrainViewSource source = terrain_->view_source();
    heal_job_.start(std::move(keys), [source](const std::vector<g2m::mesh::ChunkKey>& k, std::vector<rg::RenderChunk>& out,
                                              const std::atomic<bool>* cancel) {
        return g2m::world::build_view_chunks(k, source, 1, out, cancel);
    });
}

void RgTerrainView::remove_chunk_at(std::size_t index) {
    // Only called with the whole queue uploaded, so all three arrays have the
    // same length and swap-remove keeps them index-aligned.
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    free_lid_of(chunks_[index].key);
    if (instance_rids_[index].is_valid()) rs->free_rid(instance_rids_[index]);
    if (mesh_rids_[index].is_valid()) rs->free_rid(mesh_rids_[index]);
    index_of_.erase(chunks_[index].key);
    field_stamp_.erase(chunks_[index].key);
    ++field_set_serial_;
    const std::size_t last = chunks_.size() - 1;
    if (index != last) {
        chunks_[index] = std::move(chunks_[last]);
        mesh_rids_[index] = mesh_rids_[last];
        instance_rids_[index] = instance_rids_[last];
        index_of_[chunks_[index].key] = index;
    }
    chunks_.pop_back();
    mesh_rids_.pop_back();
    instance_rids_.pop_back();
    next_upload_index_ = chunks_.size();
}

void RgTerrainView::apply_diff(std::chrono::steady_clock::time_point frame_start) {
    // 1. Take a ready diff (only one in progress at a time - the streamer
    //    itself never has more than one). Its adds join the upload queue.
    // A new diff is taken only while the pack worker is idle: appending its adds may move chunks_, which the worker reads.
    if (!diff_in_progress_ && streamer_ != nullptr && preview_state_ != PreviewState::Building && pack_idle()) {
        rg::TerrainViewDiff diff;
        if (streamer_->poll(diff)) {
            diff_in_progress_ = true;
            diff_serial_ = diff.serial;
            diff_selected_at_ = diff.selected_at;
            diff_removed_ = std::move(diff.removed);
            diff_replaced_ = std::move(diff.replaced);
            diff_remove_next_ = 0;
            last_remove_ms_ = 0.0;
            last_diff_added_ = static_cast<std::int64_t>(diff.added.size());
            last_diff_removed_ = static_cast<std::int64_t>(diff_removed_.size());
            const std::size_t first_add = chunks_.size();
            chunks_.reserve(chunks_.size() + diff.added.size());
            for (rg::RenderChunk& chunk : diff.added) {
                index_of_[chunk.key] = chunks_.size();
                chunks_.push_back(std::move(chunk));
            }
            start_packing(first_add); // the surface arrays are built on the pack worker, uploaded below as they finish
        }
    }

    // 2. Upload. The initial preview load is a loading phase (count budget);
    //    streamed adds get the steady-clock time budget. `work` counts this
    //    frame's uploads + removals: the first one always runs, so a diff
    //    always makes progress.
    int work = 0;
    const std::size_t pending_work = (chunks_.size() - next_upload_index_) + (diff_removed_.size() - diff_remove_next_);
    double budget_ms = upload_budget_ms_;
    if (upload_adaptive_ && !bulk_loading_) {
        rg::UploadBudgetParams budget_params;
        budget_params.base_ms = upload_budget_ms_;
        budget_params.max_ms = std::max(upload_budget_ms_, upload_budget_max_ms_);
        budget_ms = rg::adaptive_upload_budget_ms(pending_work, std::hypot(focus_vx_, focus_vy_), budget_params);
    }
    current_budget_ms_ = budget_ms;
    const auto over_budget = [&]() {
        return work > 0 &&
               std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - frame_start).count() >=
                   budget_ms;
    };
    if (bulk_loading_) {
        const std::size_t end_index =
            std::min(chunks_.size(), next_upload_index_ + static_cast<std::size_t>(upload_budget_per_frame_));
        while (next_upload_index_ < end_index && upload_next_chunk()) {
            ++work;
        }
        if (next_upload_index_ >= chunks_.size()) {
            bulk_loading_ = false;
        }
    } else {
        while (next_upload_index_ < chunks_.size() && !over_budget()) {
            if (!upload_next_chunk()) break; // the next surface is still being packed: next frame
            ++work;
            ++chunks_uploaded_window_;
            ++chunks_uploaded_total_;
            if (diff_in_progress_) {
                latency_ms_window_.add(
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - diff_selected_at_).count());
            }
        }
    }

    // 3. Every add of the diff is uploaded: only now free the removed chunks
    //    (no holes - their replacements are already up), within the same
    //    frame budget, possibly over several frames (overlap, never a hole).
    if (diff_in_progress_ && next_upload_index_ >= chunks_.size()) {
        // Road LOD rebuilds: each replaces the resident chunk with its key in place (upload, then free the old).
        while (!diff_replaced_.empty() && !over_budget()) {
            rg::RenderChunk fresh = std::move(diff_replaced_.back());
            diff_replaced_.pop_back();
            ++work;
            const auto it = index_of_.find(fresh.key);
            if (it == index_of_.end()) continue; // not resident any more (cannot happen: replaced keys stay selected)
            replace_chunk_at(it->second, std::move(fresh));
            ++lod_rebuilt_chunks_total_;
        }
        const auto remove_start = std::chrono::steady_clock::now();
        while (diff_replaced_.empty() && diff_remove_next_ < diff_removed_.size() && !over_budget()) {
            const g2m::mesh::ChunkKey key = diff_removed_[diff_remove_next_++];
            ++work;
            auto it = index_of_.find(key);
            if (it == index_of_.end()) {
                ++diff_errors_;
                godot::UtilityFunctions::push_error("RgTerrainView: streamed diff removes a chunk that is not resident");
                continue;
            }
            remove_chunk_at(it->second);
        }
        last_remove_ms_ +=
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - remove_start).count();
    }

    // 4. Every add uploaded and every removal freed: commit.
    if (diff_in_progress_ && next_upload_index_ >= chunks_.size() && diff_replaced_.empty() &&
        diff_remove_next_ >= diff_removed_.size()) {
        diff_removed_.clear();
        diff_remove_next_ = 0;
        diff_in_progress_ = false;
        ++diffs_applied_;
        streamer_->commit(diff_serial_); // may start the next selection at once (coalesced focus)
    }
}

void RgTerrainView::_process(double /*delta*/) {
    const auto ms_since = [](std::chrono::steady_clock::time_point t) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
    };
    const auto decks_start = std::chrono::steady_clock::now();
    sync_road_decks();
    decks_ms_this_frame_ = ms_since(decks_start);
    const auto heal_start = std::chrono::steady_clock::now();
    heal_tick();
    heal_ms_this_frame_ = heal_swap_ms_; // main-thread swap time only (the rebuild is on a worker)
    (void)heal_start;
    const auto frame_start = std::chrono::steady_clock::now();
    apply_diff(frame_start);
    upload_ms_this_frame_ =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - frame_start).count();
    upload_ms_window_.add(upload_ms_this_frame_);
    budget_ms_window_.add(current_budget_ms_);
    field_recolour_tick(frame_start);
    field_raster_tick(frame_start);
}

// ---- Field colours (fields plan F3) ----

namespace {

// F3b: the weather trend of climate.json (beside crop_looks.json) at the session origin, or null with the reason in
// `why` (a missing weather_statistics block is not an error: the fields keep their plain season colours).
std::shared_ptr<const rg::FieldWeatherTrend> make_field_trend(const std::string& looks_path, const rg::CropLooks& looks,
                                                               const g2m::geo::SessionFrame& frame, std::string& why) {
    if (!looks.weather_trend) {
        why = "crop_looks.json has no weather_trend block";
        return nullptr;
    }
    const auto slash = looks_path.find_last_of("/\\");
    const std::string climate_path = looks_path.substr(0, slash == std::string::npos ? 0 : slash + 1) + "climate.json";
    std::string err;
    const auto cfg = rg::load_climate_config(climate_path, &err);
    if (!cfg) {
        why = err;
        return nullptr;
    }
    const auto origin = frame.to_geodetic(g2m::geo::LocalXY{0.0, 0.0});
    const auto climate = rg::make_trend_climate(*cfg, origin.lat, origin.lon, &err);
    if (!climate) {
        why = err;
        return nullptr;
    }
    // The normal cache key: FNV-1a over the climate file's bytes and the origin (the same key = the same climate).
    std::ifstream in(climate_path, std::ios::binary);
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    std::uint64_t key = 0xcbf29ce484222325ull;
    const auto mix = [&key](const void* data, std::size_t n) {
        const auto* p = static_cast<const unsigned char*>(data);
        for (std::size_t i = 0; i < n; ++i) key = (key ^ p[i]) * 0x100000001b3ull;
    };
    mix(bytes.data(), bytes.size());
    mix(&origin.lat, sizeof origin.lat);
    mix(&origin.lon, sizeof origin.lon);
    auto trend = rg::FieldWeatherTrend::create(*climate, key, cfg->seed, *looks.weather_trend, &err);
    if (trend == nullptr) why = err;
    return trend;
}

} // namespace


bool RgTerrainView::enable_fields(const String& crops_path, const String& looks_path) {
    if (field_streamer_ != nullptr) {
        field_streamer_->set_enabled(true);
        fields_on_ = true;
        return true;
    }
    if (terrain_ == nullptr) {
        last_error_ = String("RgTerrainView::enable_fields: no terrain (initialize / initialize_shared first)");
        return false;
    }
    if (!terrain_->has_fields_layer() || terrain_->field_colour_board() == nullptr) {
        last_error_ = String("RgTerrainView::enable_fields: the release has no fields layer (world_config \"fields\": true)");
        return false;
    }
    std::string err;
    auto crops = rg::load_crop_config(to_std_string(crops_path), &err);
    if (!crops) {
        last_error_ = String(("RgTerrainView::enable_fields: " + err).c_str());
        return false;
    }
    auto looks = rg::load_crop_looks(to_std_string(looks_path), &err);
    if (!looks) {
        last_error_ = String(("RgTerrainView::enable_fields: " + err).c_str());
        return false;
    }
    const auto crops_p = std::make_shared<const rg::CropConfig>(std::move(*crops));
    const auto looks_p = std::make_shared<const rg::CropLooks>(std::move(*looks));
    field_looks_ = looks_p;
    std::string trend_why;
    auto trend = make_field_trend(to_std_string(looks_path), *looks_p, terrain_->frame(), trend_why);
    if (trend == nullptr)
        godot::UtilityFunctions::print(godot::String::utf8(("fields: no weather trend (" + trend_why + "), plain season colours").c_str()));
    auto source = rg::DefaultFieldLooks::create(crops_p, looks_p, &err, trend);
    if (source == nullptr) {
        last_error_ = String(("RgTerrainView::enable_fields: " + err).c_str());
        return false;
    }
    auto chain = std::make_shared<rg::FieldLookChain>();
    chain->push_back(std::move(source));
    std::shared_ptr<rg::WorldTerrain> terrain = terrain_;
    rg::FieldTileFetch fetch = [terrain](const g2m::TileKey& key) -> std::shared_ptr<const g2m::FieldTile> {
        try {
            return terrain->field_tile(key, g2m::world::Priority::Prefetch);
        } catch (...) {
            return nullptr; // retried after FieldStreamerConfig::retry_s
        }
    };
    rg::FieldStreamerConfig streamer_config;
    streamer_config.trend = trend;
    field_streamer_ = std::make_unique<rg::FieldStreamer>(streamer_config, terrain_->frame().zone(), std::move(fetch),
                                                          std::move(chain), looks_p, terrain_->field_colour_board());
    if (field_day_) field_streamer_->set_day(*field_day_);
    feed_field_focus();
    field_streamer_->start();
    fields_on_ = true;
    last_error_ = String();
    return true;
}

void RgTerrainView::disable_fields() {
    stop_field_raster();
    if (field_streamer_ != nullptr) field_streamer_->set_enabled(false);
    fields_on_ = false;
}

void RgTerrainView::stop_fields() {
    stop_field_raster(); // before the field streamer: it reads its table
    field_streamer_.reset(); // stops and joins the worker
    field_looks_.reset();
    fields_on_ = false;
    field_hook_ = nullptr;
    field_sweeping_ = false;
}

void RgTerrainView::set_field_date(std::int64_t year, std::int64_t month, std::int64_t day) {
    rg::CivilDate d;
    d.year = static_cast<int>(year);
    d.month = static_cast<int>(month);
    d.day = static_cast<int>(day);
    field_day_ = d;
    if (field_streamer_ != nullptr) field_streamer_->set_day(d);
}

void RgTerrainView::feed_field_focus() {
    if (raster_streamer_ != nullptr && terrain_ != nullptr && field_focus_) {
        const auto& frame = terrain_->frame();
        raster_streamer_->set_camera(static_cast<double>(frame.e0_m()) + field_focus_->first, static_cast<double>(frame.n0_m()) + field_focus_->second);
    }
    if (field_streamer_ == nullptr || terrain_ == nullptr || !field_focus_) return;
    const auto& frame = terrain_->frame();
    field_streamer_->set_focus(static_cast<double>(frame.e0_m()) + field_focus_->first,
                               static_cast<double>(frame.n0_m()) + field_focus_->second);
}

// The recolour pass: a new board version (or a changed set of uploaded chunks) starts a sweep over the uploaded chunks;
// each chunk whose stamp is not the board's version and that field_colours_may_change re-runs the terrain's colour hook
// on the main thread, and changed colours go to the GPU. Within the frame's remaining upload budget (at least 0.25 ms),
// resumed next frame. A chunk swap-removed during a sweep bumps the serial, so a chunk skipped by the move is caught by
// the next sweep.
void RgTerrainView::field_recolour_tick(std::chrono::steady_clock::time_point frame_start) {
    field_recolour_ms_last_ = 0.0;
    if (terrain_ == nullptr) return;
    const auto board = terrain_->field_colour_board();
    if (board == nullptr) return;
    const std::uint64_t v = board->version();
    if (v == 0) return; // nothing was ever published, so no chunk carries a field colour
    // F3b: the terrain grass layer's dryness, one global per published snapshot (the empty board of a disabled layer
    // carries 0).
    if (v != field_dryness_version_) {
        field_dryness_version_ = v;
        const double dry = board->current()->grass_dryness;
        if (dry != field_dryness_) {
            field_dryness_ = dry;
            godot::RenderingServer::get_singleton()->global_shader_parameter_set("rg_grass_dryness", dry);
        }
    }
    if (!field_sweeping_) {
        if (v == field_swept_version_ && field_set_serial_ == field_swept_serial_) return;
        field_sweeping_ = true;
        field_cursor_ = 0;
        field_swept_version_ = v;
        field_swept_serial_ = field_set_serial_;
        field_hook_ = terrain_->view_source().colour;
        field_hook_ms_max_ = 0.0;
        field_upload_ms_max_ = 0.0;
        field_hook_max_vertices_ = 0;
        field_hook_ms_sum_ = field_upload_ms_sum_ = 0.0;
        field_hook_count_ = field_upload_count_ = 0;
    }
    const auto ms = [](std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    const auto t0 = std::chrono::steady_clock::now();
    const double budget = std::max(0.25, current_budget_ms_ - ms(frame_start, t0));
    const auto snap = board->current();
    const std::size_t limit = std::min({next_upload_index_, chunks_.size(), mesh_rids_.size()});
    while (field_cursor_ < limit) {
        if (ms(t0, std::chrono::steady_clock::now()) >= budget) break;
        const std::size_t i = field_cursor_++;
        std::uint64_t& stamp = field_stamp_[chunks_[i].key];
        if (stamp == snap->version) continue;
        ++field_chunks_checked_;
        if (field_hook_ && rg::field_colours_may_change(chunks_[i], *snap)) recolour_chunk_at(i);
        stamp = snap->version; // a newer snapshot the hook may already have used is re-checked by the next sweep
    }
    if (field_cursor_ >= limit) field_sweeping_ = false;
    field_recolour_ms_last_ = ms(t0, std::chrono::steady_clock::now());
}

namespace {
godot::PackedByteArray rgba8_bytes(const std::vector<std::uint32_t>& rgba) {
    godot::PackedByteArray b;
    b.resize(static_cast<std::int64_t>(rgba.size() * 4));
    std::uint8_t* w = b.ptrw();
    for (std::size_t k = 0; k < rgba.size(); ++k) {
        const std::uint32_t p = rgba[k];
        w[4 * k] = static_cast<std::uint8_t>(p >> 24);
        w[4 * k + 1] = static_cast<std::uint8_t>(p >> 16);
        w[4 * k + 2] = static_cast<std::uint8_t>(p >> 8);
        w[4 * k + 3] = static_cast<std::uint8_t>(p);
    }
    return b;
}
} // namespace

void RgTerrainView::recolour_chunk_at(std::size_t index) {
    rg::RenderChunk& chunk = chunks_[index];
    field_before_.assign(chunk.rgba.begin(), chunk.rgba.end());
    const auto h0 = std::chrono::steady_clock::now();
    field_hook_(chunk);
    const double hook_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - h0).count();
    field_hook_ms_sum_ += hook_ms;
    ++field_hook_count_;
    if (hook_ms > field_hook_ms_max_) {
        field_hook_ms_max_ = hook_ms;
        field_hook_max_vertices_ = static_cast<std::int64_t>(chunk.rgba.size());
    }
    if (chunk.rgba == field_before_) return;
    ++field_chunks_recoloured_;
    if (!mesh_rids_[index].is_valid() || chunk.mesh.indices.empty()) return; // no surface (see upload_one_chunk)
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    const godot::RID mesh = mesh_rids_[index];
    if (field_attribute_update_ < 0) {
        // Once: the colour-only attribute buffer must be RGBA8 per vertex, byte for byte what pack_chunk_surface
        // uploaded (read back from this chunk), else every recolour re-uploads the whole surface.
        const auto format = godot::BitField<godot::RenderingServer::ArrayFormat>(
            godot::RenderingServer::ARRAY_FORMAT_VERTEX | godot::RenderingServer::ARRAY_FORMAT_NORMAL |
            godot::RenderingServer::ARRAY_FORMAT_COLOR | godot::RenderingServer::ARRAY_FORMAT_INDEX);
        bool ok = rs->mesh_surface_get_format_attribute_stride(format, static_cast<std::int32_t>(chunk.rgba.size())) == 4;
        if (ok) {
            const godot::Dictionary surface = rs->mesh_get_surface(mesh, 0);
            const godot::PackedByteArray on_gpu = surface.get("attribute_data", godot::PackedByteArray());
            ok = on_gpu == rgba8_bytes(field_before_);
        }
        field_attribute_update_ = ok ? 1 : 0;
        godot::UtilityFunctions::print(ok ? "RG_FIELDS recolour: attribute region updates"
                                          : "RG_FIELDS recolour: attribute layout differs, full surface re-uploads");
    }
    if (field_attribute_update_ == 1) {
        const auto u0 = std::chrono::steady_clock::now();
        rs->mesh_surface_update_attribute_region(mesh, 0, 0, rgba8_bytes(chunk.rgba));
        const double upload_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - u0).count();
        field_upload_ms_max_ = std::max(field_upload_ms_max_, upload_ms);
        field_upload_ms_sum_ += upload_ms;
        ++field_upload_count_;
        return;
    }
    rs->mesh_clear(mesh);
    const godot::Array arrays = pack_chunk_surface(chunk);
    if (!arrays.is_empty()) {
        rs->mesh_add_surface_from_arrays(mesh, godot::RenderingServer::PRIMITIVE_TRIANGLES, arrays);
        if (material_rid_.is_valid()) rs->mesh_surface_set_material(mesh, 0, material_rid_);
    }
    ++field_full_uploads_;
}

godot::Dictionary RgTerrainView::get_field_stats() const {
    godot::Dictionary d;
    d["enabled"] = fields_on_;
    if (field_streamer_ != nullptr) {
        const auto s = field_streamer_->stats();
        d["tiles_wanted"] = static_cast<std::int64_t>(s.tiles_wanted);
        d["tiles_resident"] = static_cast<std::int64_t>(s.tiles_resident);
        d["tiles_failed"] = static_cast<std::int64_t>(s.tiles_failed);
        d["fields"] = static_cast<std::int64_t>(s.fields);
        d["coloured"] = static_cast<std::int64_t>(s.coloured);
        d["overflow"] = static_cast<std::int64_t>(s.overflow);
        d["fetches"] = static_cast<std::int64_t>(s.fetches);
        d["publishes"] = static_cast<std::int64_t>(s.publishes);
        d["board_version"] = static_cast<std::int64_t>(s.board_version);
        d["last_step_ms"] = s.last_step_ms;
        d["weather_trend"] = field_streamer_->config().trend != nullptr;
    }
    if (terrain_ != nullptr && terrain_->field_colour_board() != nullptr) {
        const auto snap = terrain_->field_colour_board()->current();
        d["grass_dryness"] = snap->grass_dryness;
        d["trend_shift_days"] = snap->trend_shift_days;
        d["trend_water30_index"] = snap->trend_water30_index;
        d["trend_water90_index"] = snap->trend_water90_index;
    }
    d["swept_version"] = static_cast<std::int64_t>(field_swept_version_);
    d["sweeping"] = field_sweeping_;
    d["chunks_checked"] = field_chunks_checked_;
    d["chunks_recoloured"] = field_chunks_recoloured_;
    d["full_uploads"] = field_full_uploads_;
    d["attribute_update"] = field_attribute_update_;
    d["recolour_ms_last"] = field_recolour_ms_last_;
    d["hook_ms_max"] = field_hook_ms_max_;
    d["hook_max_vertices"] = field_hook_max_vertices_;
    d["upload_ms_max"] = field_upload_ms_max_;
    d["hook_ms_mean"] = field_hook_count_ > 0 ? field_hook_ms_sum_ / static_cast<double>(field_hook_count_) : 0.0;
    d["upload_ms_mean"] = field_upload_count_ > 0 ? field_upload_ms_sum_ / static_cast<double>(field_upload_count_) : 0.0;
    d["hooks"] = field_hook_count_;
    d["raster_enabled"] = raster_streamer_ != nullptr;
    if (raster_streamer_ != nullptr) {
        const rg::FieldRasterStats rs = raster_streamer_->stats();
        d["raster_wanted"] = static_cast<std::int64_t>(rs.wanted);
        d["raster_resident"] = static_cast<std::int64_t>(rs.resident);
        d["raster_pending"] = static_cast<std::int64_t>(rs.pending);
        d["raster_mailbox"] = static_cast<std::int64_t>(rs.mailbox);
        d["raster_pages_built"] = static_cast<std::int64_t>(rs.rasters);
        d["raster_skipped_same_signature"] = static_cast<std::int64_t>(rs.skipped_same_signature);
        d["raster_geometries"] = static_cast<std::int64_t>(rs.geometries);
        d["raster_ms_near_mean"] = rs.level[0].raster_ms_mean;
        d["raster_ms_near_max"] = rs.level[0].raster_ms_max;
        d["raster_ms_far_mean"] = rs.level[1].raster_ms_mean;
        d["raster_ms_far_max"] = rs.level[1].raster_ms_max;
        d["raster_near_pages_built"] = static_cast<std::int64_t>(rs.level[0].rasters);
        d["raster_far_pages_built"] = static_cast<std::int64_t>(rs.level[1].rasters);
        d["raster_geometry_fields"] = raster_geometry_ ? static_cast<std::int64_t>(raster_geometry_->size()) : 0;
        d["raster_geometry_skipped_no_slot"] = raster_geometry_ ? static_cast<std::int64_t>(raster_geometry_->skipped_no_slot()) : 0;
        d["id_installs"] = raster_id_installs_;
        d["id_install_ms_mean"] = raster_id_installs_ > 0 ? raster_id_ms_sum_ / static_cast<double>(raster_id_installs_) : 0.0;
        d["id_install_ms_max"] = raster_id_ms_max_;
        d["id_install_ms_last"] = raster_id_ms_last_;
        d["id_page_ms_mean"] = raster_id_installs_ > 0 ? raster_id_page_ms_sum_ / static_cast<double>(raster_id_installs_) : 0.0;
        d["id_page_ms_max"] = raster_id_page_ms_max_;
        d["id_slot_ms_mean"] = raster_id_installs_ > 0 ? raster_slot_ms_sum_ / static_cast<double>(raster_id_installs_) : 0.0;
        d["id_slot_ms_max"] = raster_slot_ms_max_;
        d["table_installs"] = raster_table_installs_;
        d["table_install_ms_mean"] = raster_table_installs_ > 0 ? raster_table_ms_sum_ / static_cast<double>(raster_table_installs_) : 0.0;
        d["table_install_ms_max"] = raster_table_ms_max_;
        d["table_install_ms_last"] = raster_table_ms_last_;
        d["raster_tick_ms_last"] = raster_tick_ms_last_;
        d["raster_tick_ms_max"] = raster_tick_ms_max_;
        d["raster_vram_bytes"] = raster_vram_bytes_;
        d["raster_settled"] = is_field_raster_settled();
    }
    return d;
}

// ---- Low field tier (fields plan F4) ----

namespace {

godot::PackedByteArray raster_packed(const std::uint8_t* data, std::size_t n) {
    godot::PackedByteArray a;
    a.resize(static_cast<std::int64_t>(n));
    std::memcpy(a.ptrw(), data, n);
    return a;
}

double raster_ms(std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}

} // namespace

bool RgTerrainView::enable_field_raster(const String& render_json) {
    if (raster_streamer_ != nullptr) return true;
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (field_streamer_ == nullptr || terrain_ == nullptr || rs == nullptr) {
        last_error_ = String("RgTerrainView::enable_field_raster: the field colours are off (enable_fields first)");
        return false;
    }
    std::string err;
    auto loaded = rg::load_field_raster_config(to_std_string(render_json), &err);
    if (!loaded) {
        last_error_ = String(("RgTerrainView::enable_field_raster: " + err).c_str());
        return false;
    }
    raster_config_ = *loaded;
    raster_table_config_ = field_streamer_->config().table;
    const rg::FieldRasterConfig& c = *raster_config_;
    const rg::FieldTableConfig& t = raster_table_config_;
    const int total = c.id_layers_total();

    godot::Ref<godot::Image> blank = godot::Image::create_empty(c.id_texels, c.id_texels, false, godot::Image::FORMAT_RGBA8);
    godot::TypedArray<godot::Image> arr;
    for (int i = 0; i < total; ++i) arr.push_back(blank);
    raster_ids_tex_ = rs->texture_2d_layered_create(arr, godot::RenderingServer::TEXTURE_LAYERED_2D_ARRAY);
    raster_slots_cpu_.assign(static_cast<std::size_t>(total) * 4, 255);
    raster_slots_tex_ = rs->texture_2d_create(godot::Image::create_from_data(total, 1, false, godot::Image::FORMAT_RGBA8,
                                                                            raster_packed(raster_slots_cpu_.data(), raster_slots_cpu_.size())));
    godot::Ref<godot::Image> tblank = godot::Image::create_empty(t.width, t.height, false, godot::Image::FORMAT_RGBA8);
    godot::TypedArray<godot::Image> tarr;
    for (int i = 0; i < t.layers; ++i) tarr.push_back(tblank);
    raster_table_tex_ = rs->texture_2d_layered_create(tarr, godot::RenderingServer::TEXTURE_LAYERED_2D_ARRAY);
    raster_vram_bytes_ = static_cast<std::int64_t>(total) * c.id_texels * c.id_texels * 4 + static_cast<std::int64_t>(t.layers) * t.width * t.height * 4 +
                         static_cast<std::int64_t>(total) * 4;

    rs->global_shader_parameter_set("field_ids", raster_ids_tex_);
    rs->global_shader_parameter_set("field_id_slots", raster_slots_tex_);
    rs->global_shader_parameter_set("field_table", raster_table_tex_);
    const rg::FieldIdLevel& l0 = c.levels[0];
    const rg::FieldIdLevel& l1 = c.levels[1];
    rs->global_shader_parameter_set("field_region_geom", godot::Vector4(static_cast<real_t>(l0.texel_mm / 1000.0), static_cast<real_t>(l1.texel_mm / 1000.0),
                                                                        static_cast<real_t>(c.page_mm(0) / 1000.0), static_cast<real_t>(c.page_mm(1) / 1000.0)));
    rs->global_shader_parameter_set("field_region_layout", godot::Vector4i(c.id_texels, l0.toroid, l1.toroid, t.fields_per_layer()));
    rs->global_shader_parameter_set("field_region_layout2", godot::Vector4i(t.width / 4, c.level_first_layer(1), c.sd_range_texels, 0));
    rs->global_shader_parameter_set("field_region_reach", godot::Vector2(static_cast<real_t>(l0.reach_m), 0.0f));
    rs->global_shader_parameter_set("field_region_fade", godot::Vector2(static_cast<real_t>(c.fade_m[0]), static_cast<real_t>(c.fade_m[1])));
    rs->global_shader_parameter_set("field_region_soil_range", static_cast<real_t>(raster_soil_tex_.is_valid() ? c.soil_range_m : 0.0));

    raster_table_held_.assign(static_cast<std::size_t>(t.layers), ~0ull);
    raster_table_next_ = 0;
    raster_feed_.reset();
    raster_geometry_.reset();
    raster_geometry_version_ = 0;
    raster_slots_dirty_ = false;
    raster_id_installs_ = raster_table_installs_ = 0;
    raster_id_ms_sum_ = raster_id_ms_max_ = raster_id_ms_last_ = 0.0;
    raster_id_page_ms_sum_ = raster_id_page_ms_max_ = raster_slot_ms_sum_ = raster_slot_ms_max_ = 0.0;
    raster_table_ms_sum_ = raster_table_ms_max_ = raster_table_ms_last_ = 0.0;
    raster_tick_ms_last_ = raster_tick_ms_max_ = 0.0;

    raster_streamer_ = std::make_unique<rg::FieldRasterStreamer>(c);
    feed_field_focus();
    raster_streamer_->start();
    field_raster_origin_globals();
    rs->global_shader_parameter_set("field_region_on", 1);
    last_error_ = String();
    return true;
}

void RgTerrainView::stop_field_raster() {
    if (raster_streamer_ == nullptr && !raster_ids_tex_.is_valid()) return;
    raster_streamer_.reset(); // stops and joins the worker
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs != nullptr) {
        rs->global_shader_parameter_set("field_region_on", 0);
        rs->global_shader_parameter_set("field_ids", godot::RID());
        rs->global_shader_parameter_set("field_id_slots", godot::RID());
        rs->global_shader_parameter_set("field_table", godot::RID());
        for (godot::RID* r : {&raster_ids_tex_, &raster_slots_tex_, &raster_table_tex_}) {
            if (r->is_valid()) rs->free_rid(*r);
            *r = godot::RID();
        }
    }
    raster_feed_.reset();
    raster_geometry_.reset();
    raster_geometry_version_ = 0;
    raster_vram_bytes_ = 0;
}

void RgTerrainView::disable_field_raster() { stop_field_raster(); }

void RgTerrainView::set_field_soil_texture(const godot::RID& texture_rid) {
    raster_soil_tex_ = texture_rid;
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs == nullptr) return;
    rs->global_shader_parameter_set("field_soil_albedo", texture_rid);
    if (raster_config_ && raster_streamer_ != nullptr)
        rs->global_shader_parameter_set("field_region_soil_range", static_cast<real_t>(texture_rid.is_valid() ? raster_config_->soil_range_m : 0.0));
}

// The 64 m tile and the metres within it of the render origin in absolute UTM: no large coordinate reaches a float in the shader.
void RgTerrainView::field_raster_origin_globals() {
    if (raster_streamer_ == nullptr || terrain_ == nullptr) return;
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs == nullptr) return;
    const auto& frame = terrain_->frame();
    const double total_e = static_cast<double>(frame.e0_m()) + static_cast<double>(render_origin_session_.x);
    const double total_n = static_cast<double>(frame.n0_m()) + static_cast<double>(render_origin_session_.y);
    const double te = std::floor(total_e / 64.0), tn = std::floor(total_n / 64.0);
    rs->global_shader_parameter_set("field_region_origin_tile", godot::Vector2i(static_cast<int32_t>(te), static_cast<int32_t>(tn)));
    rs->global_shader_parameter_set("field_region_origin_local",
                                    godot::Vector2(static_cast<real_t>(total_e - te * 64.0), static_cast<real_t>(total_n - tn * 64.0)));
}

// One frame of the low tier: a new published geometry goes to the raster worker, finished id pages and changed table layers
// are installed within the config's per-frame budgets (one page and two layers by default).
void RgTerrainView::field_raster_tick(std::chrono::steady_clock::time_point /*frame_start*/) {
    raster_tick_ms_last_ = 0.0;
    if (raster_streamer_ == nullptr || terrain_ == nullptr || !raster_config_) return;
    godot::RenderingServer* rs = godot::RenderingServer::get_singleton();
    if (rs == nullptr) return;
    const auto t_tick = std::chrono::steady_clock::now();
    const rg::FieldRasterConfig& c = *raster_config_;

    if (const auto board = terrain_->field_colour_board(); board != nullptr && board->version() != 0 && board->version() != raster_geometry_version_) {
        const auto snap = board->current();
        raster_geometry_ = snap->geometry;
        raster_geometry_version_ = snap->version;
        raster_streamer_->set_geometry(raster_geometry_);
    }

    // The id pages.
    raster_pages_.clear();
    raster_streamer_->take_pages(static_cast<std::size_t>(std::max(1, c.id_layers_per_frame)), raster_pages_);
    if (!raster_pages_.empty()) {
        const int n = c.id_texels;
        double page_ms = 0.0;
        for (const rg::FieldRasterPage& p : raster_pages_) {
            const auto t0 = std::chrono::steady_clock::now();
            godot::Ref<godot::Image> img = godot::Image::create_from_data(n, n, false, godot::Image::FORMAT_RGBA8, raster_packed(p.bytes.data(), p.bytes.size()));
            rs->texture_2d_update(raster_ids_tex_, img, p.layer);
            const double ms = raster_ms(t0, std::chrono::steady_clock::now());
            page_ms += ms;
            raster_id_page_ms_sum_ += ms;
            raster_id_page_ms_max_ = std::max(raster_id_page_ms_max_, ms);
            const auto texel = rg::id_slot_texel(p.key);
            std::memcpy(&raster_slots_cpu_[static_cast<std::size_t>(p.layer) * 4], texel.data(), 4);
            raster_slots_dirty_ = true;
        }
        const auto t1 = std::chrono::steady_clock::now();
        godot::Ref<godot::Image> simg = godot::Image::create_from_data(static_cast<int>(raster_slots_cpu_.size() / 4), 1, false, godot::Image::FORMAT_RGBA8,
                                                                       raster_packed(raster_slots_cpu_.data(), raster_slots_cpu_.size()));
        rs->texture_2d_update(raster_slots_tex_, simg, 0);
        raster_slots_dirty_ = false;
        const double slot_ms = raster_ms(t1, std::chrono::steady_clock::now());
        const double per_page_slot = slot_ms / static_cast<double>(raster_pages_.size());
        for (std::size_t i = 0; i < raster_pages_.size(); ++i) {
            raster_slot_ms_sum_ += per_page_slot;
            raster_slot_ms_max_ = std::max(raster_slot_ms_max_, per_page_slot);
            const double each = page_ms / static_cast<double>(raster_pages_.size()) + per_page_slot; // the install of one page: its bytes and its slot texel
            raster_id_ms_sum_ += each;
            raster_id_ms_max_ = std::max(raster_id_ms_max_, each);
            raster_id_ms_last_ = each;
            ++raster_id_installs_;
        }
    }

    // The field table: the layers whose feed version moved.
    if (field_streamer_ != nullptr) {
        const auto feed = field_streamer_->table_feed();
        if (feed != raster_feed_) {
            raster_feed_ = feed;
            std::fill(raster_table_held_.begin(), raster_table_held_.end(), ~0ull);
        }
    }
    if (raster_feed_ != nullptr) {
        const rg::FieldTableConfig& t = raster_table_config_;
        const std::size_t count = raster_table_held_.size();
        int done = 0;
        for (std::size_t k = 0; k < count && done < c.table_layers_per_frame; ++k) {
            const std::size_t layer = (raster_table_next_ + k) % count;
            if (raster_feed_->layer_version(static_cast<std::int32_t>(layer)) == raster_table_held_[layer]) continue;
            const auto t0 = std::chrono::steady_clock::now();
            const std::uint64_t v = raster_feed_->copy_layer(static_cast<std::int32_t>(layer), raster_layer_bytes_);
            godot::Ref<godot::Image> img = godot::Image::create_from_data(t.width, t.height, false, godot::Image::FORMAT_RGBA8,
                                                                         raster_packed(raster_layer_bytes_.data(), raster_layer_bytes_.size()));
            rs->texture_2d_update(raster_table_tex_, img, static_cast<int>(layer));
            const double ms = raster_ms(t0, std::chrono::steady_clock::now());
            raster_table_held_[layer] = v;
            raster_table_ms_sum_ += ms;
            raster_table_ms_max_ = std::max(raster_table_ms_max_, ms);
            raster_table_ms_last_ = ms;
            ++raster_table_installs_;
            ++done;
            raster_table_next_ = (layer + 1) % count;
        }
    }
    raster_tick_ms_last_ = raster_ms(t_tick, std::chrono::steady_clock::now());
    raster_tick_ms_max_ = std::max(raster_tick_ms_max_, raster_tick_ms_last_);
}

bool RgTerrainView::is_field_raster_settled() const {
    if (raster_streamer_ == nullptr || terrain_ == nullptr) return false;
    if (const auto board = terrain_->field_colour_board(); board == nullptr || board->version() != raster_geometry_version_) return false;
    const rg::FieldRasterStats s = raster_streamer_->stats();
    if (s.pending > 0 || s.mailbox > 0 || s.wanted == 0 || s.resident != s.wanted) return false;
    if (raster_streamer_->pending()) return false;
    if (raster_feed_ != nullptr) {
        for (std::size_t l = 0; l < raster_table_held_.size(); ++l)
            if (raster_feed_->layer_version(static_cast<std::int32_t>(l)) != raster_table_held_[l]) return false;
    }
    return true;
}

godot::Dictionary RgTerrainView::get_field_raster_census(std::int64_t samples, std::int64_t seed, double corner_texels) {
    godot::Dictionary d;
    d["ok"] = false;
    if (!raster_config_ || terrain_ == nullptr || !field_focus_) {
        d["error"] = String("no field raster config or focus (enable_field_raster, update_focus first)");
        return d;
    }
    std::shared_ptr<const rg::FieldGeometry> g = raster_geometry_;
    if (!g && terrain_->field_colour_board() != nullptr) g = terrain_->field_colour_board()->current()->geometry;
    if (!g) {
        d["error"] = String("no published field geometry yet");
        return d;
    }
    const auto& frame = terrain_->frame();
    const double e = static_cast<double>(frame.e0_m()) + field_focus_->first, n = static_cast<double>(frame.n0_m()) + field_focus_->second;
    const auto t0 = std::chrono::steady_clock::now();
    const rg::FieldCensus r = rg::field_raster_census(*raster_config_, g, e, n, static_cast<std::int32_t>(samples), static_cast<std::uint64_t>(seed), corner_texels);
    const auto level = [&](const char* prefix, const rg::FieldCensusLevel& l) {
        const std::string p(prefix);
        d[String((p + "_checked").c_str())] = static_cast<std::int64_t>(l.checked);
        d[String((p + "_wrong").c_str())] = static_cast<std::int64_t>(l.wrong);
        d[String((p + "_measured").c_str())] = static_cast<std::int64_t>(l.measured);
        d[String((p + "_p50").c_str())] = l.p50;
        d[String((p + "_p99").c_str())] = l.p99;
        d[String((p + "_max").c_str())] = l.max;
        d[String((p + "_measured_long").c_str())] = static_cast<std::int64_t>(l.measured_long);
        d[String((p + "_p99_long").c_str())] = l.p99_long;
        d[String((p + "_wrong_share").c_str())] = l.wrong_share();
    };
    level("near", r.near_level);
    level("far", r.far_level);
    d["agree_checked"] = static_cast<std::int64_t>(r.agree_checked);
    d["agree_same"] = static_cast<std::int64_t>(r.agree_same);
    d["agree_near_wrong"] = static_cast<std::int64_t>(r.agree_near_wrong);
    d["agree_far_wrong"] = static_cast<std::int64_t>(r.agree_far_wrong);
    d["agreement"] = r.agreement();
    d["pages"] = static_cast<std::int64_t>(r.pages_rasterised);
    d["raster_ms_mean"] = r.raster_ms_mean;
    d["raster_ms_max"] = r.raster_ms_max;
    d["fields_in_range"] = static_cast<std::int64_t>(r.fields_in_range);
    d["geometry_fields"] = static_cast<std::int64_t>(g->size());
    d["census_ms"] = raster_ms(t0, std::chrono::steady_clock::now());
    d["ok"] = true;
    return d;
}

godot::Array RgTerrainView::get_field_edge_views(std::int64_t count, double min_m, double max_m, double min_length_m) {
    godot::Array out;
    if (terrain_ == nullptr || !field_focus_) return out;
    std::shared_ptr<const rg::FieldGeometry> g = raster_geometry_;
    if (!g && terrain_->field_colour_board() != nullptr) g = terrain_->field_colour_board()->current()->geometry;
    if (!g) return out;
    const auto& frame = terrain_->frame();
    const double e0 = static_cast<double>(frame.e0_m()), n0 = static_cast<double>(frame.n0_m());
    const auto edges = rg::field_long_edges(*g, e0 + field_focus_->first, n0 + field_focus_->second, min_m, max_m, min_length_m,
                                            static_cast<std::size_t>(std::max<std::int64_t>(count, 0)));
    for (const rg::FieldEdgeView& e : edges) {
        godot::Dictionary d;
        d["id"] = static_cast<std::int64_t>(e.id);
        d["x"] = e.mid_east_m - e0; // session metres, the frame update_focus takes
        d["y"] = e.mid_north_m - n0;
        d["in_x"] = e.in_x;
        d["in_y"] = e.in_y;
        d["length"] = e.length_m;
        out.push_back(d);
    }
    return out;
}

void RgTerrainView::_bind_methods() {
    godot::ClassDB::bind_method(D_METHOD("initialize", "world_config_absolute_path"), &RgTerrainView::initialize);
    godot::ClassDB::bind_method(D_METHOD("get_road_visual_tile", "x", "y", "lift_m", "line_width_m", "lod_step"), &RgTerrainView::get_road_visual_tile, DEFVAL(0.15), DEFVAL(0));
    godot::ClassDB::bind_method(D_METHOD("get_road_lod"), &RgTerrainView::get_road_lod);
    godot::ClassDB::bind_method(D_METHOD("get_rail_tile", "x", "y"), &RgTerrainView::get_rail_tile);
    godot::ClassDB::bind_method(D_METHOD("get_rail_info"), &RgTerrainView::get_rail_info);
    godot::ClassDB::bind_method(D_METHOD("get_building_tile", "x", "y", "min_height", "fallback_height", "storey_height"), &RgTerrainView::get_building_tile);
    godot::ClassDB::bind_method(D_METHOD("get_building_mesh_tile", "x", "y", "min_height", "fallback_height", "storey_height", "skyline_height"), &RgTerrainView::get_building_mesh_tile);
    godot::ClassDB::bind_method(D_METHOD("initialize_shared", "sim"), &RgTerrainView::initialize_shared);
    godot::ClassDB::bind_method(D_METHOD("release"), &RgTerrainView::release);
    godot::ClassDB::bind_method(D_METHOD("load_synthetic_preview", "spawn_x", "spawn_y", "max_distance_m"), &RgTerrainView::load_synthetic_preview);
    godot::ClassDB::bind_method(D_METHOD("get_spawn_x"), &RgTerrainView::get_spawn_x);
    godot::ClassDB::bind_method(D_METHOD("get_spawn_y"), &RgTerrainView::get_spawn_y);
    godot::ClassDB::bind_method(D_METHOD("load_preview", "spawn_x", "spawn_y"), &RgTerrainView::load_preview);
    godot::ClassDB::bind_method(D_METHOD("begin_preview", "spawn_x", "spawn_y"), &RgTerrainView::begin_preview);
    godot::ClassDB::bind_method(D_METHOD("poll_preview"), &RgTerrainView::poll_preview);
    godot::ClassDB::bind_method(D_METHOD("set_render_origin", "session_origin"), &RgTerrainView::set_render_origin);
    godot::ClassDB::bind_method(D_METHOD("set_material", "material_rid"), &RgTerrainView::set_material);
    godot::ClassDB::bind_method(D_METHOD("enable_fields", "crops_path", "looks_path"), &RgTerrainView::enable_fields);
    godot::ClassDB::bind_method(D_METHOD("disable_fields"), &RgTerrainView::disable_fields);
    godot::ClassDB::bind_method(D_METHOD("get_fields_enabled"), &RgTerrainView::get_fields_enabled);
    godot::ClassDB::bind_method(D_METHOD("set_field_date", "year", "month", "day"), &RgTerrainView::set_field_date);
    godot::ClassDB::bind_method(D_METHOD("get_field_stats"), &RgTerrainView::get_field_stats);
    godot::ClassDB::bind_method(D_METHOD("enable_field_raster", "render_json"), &RgTerrainView::enable_field_raster);
    godot::ClassDB::bind_method(D_METHOD("disable_field_raster"), &RgTerrainView::disable_field_raster);
    godot::ClassDB::bind_method(D_METHOD("get_field_raster_enabled"), &RgTerrainView::get_field_raster_enabled);
    godot::ClassDB::bind_method(D_METHOD("set_field_soil_texture", "texture_rid"), &RgTerrainView::set_field_soil_texture);
    godot::ClassDB::bind_method(D_METHOD("get_field_raster_census", "samples", "seed", "corner_texels"), &RgTerrainView::get_field_raster_census, DEFVAL(1), DEFVAL(1.5));
    godot::ClassDB::bind_method(D_METHOD("is_field_raster_settled"), &RgTerrainView::is_field_raster_settled);
    godot::ClassDB::bind_method(D_METHOD("get_field_edge_views", "count", "min_m", "max_m", "min_length_m"), &RgTerrainView::get_field_edge_views);
    godot::ClassDB::bind_method(D_METHOD("get_last_error"), &RgTerrainView::get_last_error);
    godot::ClassDB::bind_method(D_METHOD("get_drone_lead"), &RgTerrainView::get_drone_lead);
    godot::ClassDB::bind_method(D_METHOD("get_chunk_count"), &RgTerrainView::get_chunk_count);
    godot::ClassDB::bind_method(D_METHOD("get_uploaded_chunk_count"), &RgTerrainView::get_uploaded_chunk_count);
    godot::ClassDB::bind_method(D_METHOD("is_fully_uploaded"), &RgTerrainView::is_fully_uploaded);
    godot::ClassDB::bind_method(D_METHOD("get_total_vertex_count"), &RgTerrainView::get_total_vertex_count);
    godot::ClassDB::bind_method(D_METHOD("get_last_build_time_ms"), &RgTerrainView::get_last_build_time_ms);
    godot::ClassDB::bind_method(D_METHOD("get_total_upload_time_ms"), &RgTerrainView::get_total_upload_time_ms);
    godot::ClassDB::bind_method(D_METHOD("set_upload_budget_per_frame", "chunks_per_frame"),
                                &RgTerrainView::set_upload_budget_per_frame);
    godot::ClassDB::bind_method(D_METHOD("get_upload_budget_per_frame"), &RgTerrainView::get_upload_budget_per_frame);
    godot::ClassDB::bind_method(D_METHOD("set_upload_budget_ms", "budget_ms"), &RgTerrainView::set_upload_budget_ms);
    godot::ClassDB::bind_method(D_METHOD("get_upload_budget_ms"), &RgTerrainView::get_upload_budget_ms);
    godot::ClassDB::bind_method(D_METHOD("update_focus", "session_x", "session_y"), &RgTerrainView::update_focus);
    godot::ClassDB::bind_method(D_METHOD("update_focus_moving", "session_x", "session_y", "vx", "vy", "ref_x", "ref_y"),
                                &RgTerrainView::update_focus_moving);
    godot::ClassDB::bind_method(D_METHOD("set_view_lod", "choice"), &RgTerrainView::set_view_lod);
    godot::ClassDB::bind_method(D_METHOD("set_upload_adaptive", "enabled"), &RgTerrainView::set_upload_adaptive);
    godot::ClassDB::bind_method(D_METHOD("get_upload_adaptive"), &RgTerrainView::get_upload_adaptive);
    godot::ClassDB::bind_method(D_METHOD("set_upload_budget_max_ms", "budget_ms"), &RgTerrainView::set_upload_budget_max_ms);
    godot::ClassDB::bind_method(D_METHOD("get_upload_budget_max_ms"), &RgTerrainView::get_upload_budget_max_ms);
    godot::ClassDB::bind_method(D_METHOD("set_carve_max_level", "level"), &RgTerrainView::set_carve_max_level);
    godot::ClassDB::bind_method(D_METHOD("get_carve_max_level"), &RgTerrainView::get_carve_max_level);
    godot::ClassDB::bind_method(D_METHOD("get_lod_coverage", "px", "py", "dx", "dy"), &RgTerrainView::get_lod_coverage);
    godot::ClassDB::bind_method(D_METHOD("get_ground_check", "px", "py", "dx", "dy"), &RgTerrainView::get_ground_check);
    godot::ClassDB::bind_method(D_METHOD("get_bed_check", "px", "py", "dx", "dy", "ahead_m", "max_samples"), &RgTerrainView::get_bed_check, DEFVAL(800));
    godot::ClassDB::bind_method(D_METHOD("set_terrain_visible", "visible"), &RgTerrainView::set_terrain_visible);
    godot::ClassDB::bind_method(D_METHOD("get_terrain_visible"), &RgTerrainView::get_terrain_visible);
    godot::ClassDB::bind_method(D_METHOD("set_cast_shadows", "on"), &RgTerrainView::set_cast_shadows);
    godot::ClassDB::bind_method(D_METHOD("get_cast_shadows"), &RgTerrainView::get_cast_shadows);
    godot::ClassDB::bind_method(D_METHOD("take_report_stats"), &RgTerrainView::take_report_stats);
    godot::ClassDB::bind_method(D_METHOD("get_frame_costs"), &RgTerrainView::get_frame_costs);
    godot::ClassDB::bind_method(D_METHOD("godot_to_session", "godot_pos"), &RgTerrainView::godot_to_session);
    godot::ClassDB::bind_method(D_METHOD("is_stream_idle"), &RgTerrainView::is_stream_idle);
    godot::ClassDB::bind_method(D_METHOD("get_stream_stats"), &RgTerrainView::get_stream_stats);
}

} // namespace rg_godot
