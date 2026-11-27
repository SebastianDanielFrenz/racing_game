#define _CRT_SECURE_NO_WARNINGS
#include "rg/road_surface.h"
#include "ps/world/world.h"
#include "rg/world_terrain.h"
#include "rg/route_check.h"
#include "g2m/world/height_sampler.h"
#include "g2m/world/road_ribbons.h"
#include <filesystem>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <algorithm>
#include <string>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
namespace {
g2m::RoadGeomTile geometry(bool bridge=false) {
    g2m::RoadGeomTile tile;
    g2m::RoadProfile p;
    p.attributes.width_mm=10000; p.attributes.shoulder_mm=1000;
    p.attributes.blend_mm=5000; p.attributes.crown_per_mille=0;
    p.attributes.land_class=g2m::LandClass::PavedRoad; p.attributes.bridge=bridge;
    p.reference.length_m=512;
    g2m::RoadReferenceSegment s; s.curve={0,128.5,0,512,0,0};
    p.reference.segments.push_back(s);
    p.vertical.segments.push_back({0,512,100,125.6,.05,.05});
    tile.entries.push_back({1,{0,1},std::move(p),{},{},{}});
    return tile;
}
std::unique_ptr<g2m::HeightTile> terrain(int x) {
    auto t=std::make_unique<g2m::HeightTile>();t->key={{32},0,x,0};t->h.fill(90*256);return t;
}
}
TEST_CASE("Accepted road profiles remove depressions while preserving grade and tile seams", "[road_surface]") {
    const rg::RoadSurfacePatch patch(geometry());
    auto left=terrain(0),right=terrain(1);
    left->h[128*256+90]=g2m::kHeightNoData;
    REQUIRE(patch.apply(*left)>0); REQUIRE(patch.apply(*right)>0);
    CHECK(left->h[128*256+90]==g2m::kHeightNoData);
    CHECK(left->h[0]==90*256);
    for(int x=1;x<256;++x) {
        if(x==90 || x==91) continue;
        CHECK(std::abs((left->h[128*256+x]-left->h[128*256+x-1])/256.0-.05)<.004);
    }
    CHECK((right->h[128*256]-left->h[128*256+255])/256.0==Catch::Approx(.05).margin(.004));
    CHECK(left->h[128*256+20]/256.0==Catch::Approx(101.025).margin(.004));
}
TEST_CASE("Raised carriageway verge leaves the driving surface unchanged", "[road_surface]") {
    const rg::RoadSurfacePatch flat(geometry(),0),raised(geometry(),.06);
    auto a=terrain(0),b=terrain(0);flat.apply(*a);raised.apply(*b);
    for(int y=124;y<=133;++y)for(int x=1;x<255;++x)CHECK(a->h[y*256+x]==b->h[y*256+x]);
    CHECK((a->h[134*256+100]-b->h[134*256+100])/256.0==Catch::Approx(.06).margin(.004));
    CHECK(a->h[150*256+100]==b->h[150*256+100]);
    const rg::RoadSurfacePatch bridge(geometry(true),.06);auto t=terrain(0);CHECK(bridge.apply(*t)==0);
}
TEST_CASE("Terrain cannot protrude through a bridge collision slab", "[road_surface]") {
    auto t=terrain(0);t->h.fill(130*256);t->h[128*256+90]=g2m::kHeightNoData;
    const rg::RoadSurfacePatch bridge(geometry(true));REQUIRE(bridge.apply(*t)>0);
    CHECK(t->h[128*256+100]/256.0==Catch::Approx(104.475).margin(.004));
    CHECK(t->h[128*256+90]==g2m::kHeightNoData);CHECK(t->h[0]==130*256);
}
TEST_CASE("Grade-separated road profiles never fill the ground underneath", "[road_surface]") {
    const rg::RoadSurfacePatch bridge(geometry(true));auto t=terrain(0);
    CHECK(bridge.separated==1); CHECK(bridge.apply(*t)==0);
}
namespace {
// An approach of `length` m ending at a bridge deck end at station `length`: the served profile there IS the deck end height.
g2m::RoadGeomTile approach(g2m::LandClass land,double length=256) {
    g2m::RoadGeomTile tile;
    g2m::RoadProfile p;
    p.attributes.width_mm=3000; p.attributes.shoulder_mm=500;
    p.attributes.blend_mm=3000; p.attributes.crown_per_mille=0;
    p.attributes.land_class=land;
    p.reference.length_m=length;
    g2m::RoadReferenceSegment s; s.curve={0,128.5,0,length,0,0};
    p.reference.segments.push_back(s);
    p.vertical.segments.push_back({0,length,100,100+.05*length,.05,.05});
    tile.entries.push_back({1,{0,1},std::move(p),{},{},{}});
    return tile;
}
// A DEM that is tilted 0.3 m per metre across the way and sags 3.8 m under the approach's last 40 m (the bare 1 m DEM beside a bridge).
std::unique_ptr<g2m::HeightTile> tilted_sagging_terrain() {
    auto t=std::make_unique<g2m::HeightTile>();t->key={{32},0,0,0};
    for(int y=0;y<256;++y)for(int x=0;x<256;++x){
        const double sag=x>=216&&x<256?3.8:0;
        t->h[static_cast<std::size_t>(y)*256+x]=static_cast<std::int32_t>(std::llround((90+.3*(y-128)-sag)*256));
    }
    return t;
}
}
TEST_CASE("Unpaved ways are levelled across their width and meet a bridge deck end without a step", "[road_surface][unpaved]") {
    const rg::RoadSurfacePatch unpaved(approach(g2m::LandClass::UnpavedRoad));
    auto carved=tilted_sagging_terrain();REQUIRE(unpaved.apply(*carved)>0);
    // Deck end at station 256 has the profile height 112.8 m; the last cell centres lie at 255.5 (profile 112.775) and 250.5.
    for(const int x:{255,250,230,220}) {
        const double profile=100+.05*(x+.5);
        for(int y=126;y<=130;++y) CHECK(std::abs(carved->h[y*256+x]/256.0-profile)<=.01);   // flat across the 3 m way plus its 0.5 m shoulder (core +-2 m, crown 0)
    }
    // Cross-section: no DEM cross tilt left inside the way.
    for(int y=127;y<=129;++y) CHECK(carved->h[y*256+100]==carved->h[128*256+100]);
    // Negative control and recorded sabotage: with the old paved-only skip the same input keeps the DEM sag (3.8 m) and tilt.
    const rg::RoadSurfacePatch old_behaviour(approach(g2m::LandClass::UnpavedRoad),0,{},false);
    auto raw=tilted_sagging_terrain();CHECK(old_behaviour.apply(*raw)==0);
    CHECK(std::abs(raw->h[128*256+255]/256.0-(100+.05*255.5))>3);
    CHECK(raw->h[129*256+100]-raw->h[127*256+100]>100);
}
TEST_CASE("Carving unpaved ways leaves paved roads bit-identical", "[road_surface][unpaved]") {
    const rg::RoadSurfacePatch with(approach(g2m::LandClass::PavedRoad),0.06,{},true),without(approach(g2m::LandClass::PavedRoad),0.06,{},false);
    auto a=tilted_sagging_terrain(),b=tilted_sagging_terrain();
    CHECK(with.apply(*a)==without.apply(*b));CHECK(a->h==b->h);
}
namespace {
// A declined (profile-less) 3-node track along northing 128.5 over a DEM tilted across it and rough along it.
g2m::RoadGeomTile declined_track(const char* highway) {
    g2m::RoadGeomTile tile;tile.source.key={{32},0,0,0};
    auto& g=tile.source.graph;
    g.nodes={{1,{20000,128500}},{2,{140000,128500}},{3,{250000,128500}}};
    g2m::RoadGraphWay w;w.osm_id=7;w.rank=1;w.node_ids={1,2,3};w.tags={{"highway",highway}};g.ways.push_back(w);
    tile.entries.push_back({7,{0,2},std::nullopt,std::nullopt,std::nullopt,std::nullopt});
    return tile;
}
std::unique_ptr<g2m::HeightTile> rough_tilted_terrain() {
    auto t=std::make_unique<g2m::HeightTile>();t->key={{32},0,0,0};
    for(int y=0;y<256;++y)for(int x=0;x<256;++x)
        t->h[static_cast<std::size_t>(y)*256+x]=static_cast<std::int32_t>(std::llround((90+.3*(y-128)+.04*(x-20)+(x%2?.4:-.4))*256));
    return t;
}
}
TEST_CASE("An unpaved way with no served profile is levelled from its own polyline and the DEM", "[road_surface][unpaved]") {
    const auto tile=declined_track("track");auto base=rough_tilted_terrain();
    const g2m::HeightTile* dem_tiles[]={base.get()};auto dem=g2m::RoadDemSampler::make(dem_tiles);REQUIRE(dem.ok());
    const auto levelled=rg::level_declined_unpaved(tile,dem.value());REQUIRE(levelled.size()==1);
    const rg::RoadSurfacePatch patch(tile,0,{},true,&levelled);CHECK(patch.levelled_ways==1);
    auto carved=rough_tilted_terrain();REQUIRE(patch.apply(*carved)>0);
    // Level across: the 3 m way (core +-1.5 m) is within its crown (2 cm) per column, the DEM tilt (0.3 m/m) is gone.
    for(int x=40;x<240;x+=7) for(int y=127;y<=129;++y) CHECK(std::abs(carved->h[y*256+x]-carved->h[128*256+x])<=6);   // the way's own crown only (<= 2 cm)
    // Smooth along: the DEM's +-0.4 m column sawtooth (0.8 m between neighbours) is smoothed to centimetres per metre.
    double worst=0;for(int x=40;x<239;++x) worst=std::max(worst,std::abs(carved->h[128*256+x+1]-carved->h[128*256+x])/256.0);
    CHECK(worst<0.06);   // the DEM's own 0.04 m/m trend stays, so ~0.055 is the smooth line
    // Paved class and the switch: no fallback for a paved way, nothing carved with carve_unpaved off.
    CHECK(rg::level_declined_unpaved(declined_track("residential"),dem.value()).empty());
    const rg::RoadSurfacePatch off(tile,0,{},false,&levelled);auto raw=rough_tilted_terrain();CHECK(off.apply(*raw)==0);
    // Recorded sabotage: without the fallback (levelled == nullptr) the way keeps the DEM tilt across and the sawtooth along.
    const rg::RoadSurfacePatch without(tile,0,{},true,nullptr);auto left=rough_tilted_terrain();CHECK(without.apply(*left)==0);
    CHECK(left->h[129*256+100]-left->h[127*256+100]>100);
}
namespace {
const g2m::RoadGraphWay* graph_way(const g2m::RoadGraph& g,std::int64_t id){for(const auto& w:g.ways)if(w.osm_id==id)return &w;return nullptr;}
std::string declined_class(const g2m::RoadGraph& g,std::int64_t id){const auto* w=graph_way(g,id);if(!w)return "?";auto a=g2m::resolve_road_attributes(*w);if(!a)return "unresolved";
    return std::string(a->land_class==g2m::LandClass::UnpavedRoad?"unpaved":"paved")+(a->bridge?"+bridge":"")+(a->tunnel?"+tunnel":"");}
std::string declined_tags(const g2m::RoadGraph& g,std::int64_t id){std::string r;if(const auto* w=graph_way(g,id))for(const auto& [k,v]:w->tags)r+=k+"="+v+";";return r;}
}
// Measurement for the unpaved-ways change at the owner's mark (bridge way 27014103, approaches 27014116/178/210): the step
// between the way's own served profile and the terrain a car drives on, cross slope on the approaches, and the cost of the patch.
TEST_CASE("Unpaved carve at the owner's bridge mark", "[.][realdata][unpaved_carve]") {
    if(!std::getenv("RG_G2M_HOME")) SKIP("Set RG_G2M_HOME for the local store");
    std::string error;
    auto config=rg::load_world_config(std::string(RG_SOURCE_DIR)+"/data/world/world_config.json",&error);REQUIRE(config);
    auto open=[&](bool carve,bool roads){auto c=*config;c.road_carve_unpaved=carve;c.physics.road_surfaces.enabled=roads;c.terrain_smoothing.enabled=roads?c.terrain_smoothing.enabled:false;if(!roads)c.physics.road_surfaces.tiers.clear();
        std::string err;auto t=rg::WorldTerrain::open(c,&err);INFO(err);REQUIRE(t);return t;};
    auto carved=open(true,true),old=open(false,true),raw=open(false,false);
    const double E0=475858.645,N0=5562332.275;
    auto sample=[&](rg::WorldTerrain& t,double e,double n){
        auto lookup=[&](const g2m::TileKey& key){return t.height_tile(key);};
        auto h=g2m::world::sample_height_bilinear(lookup,{32},0,0,e,n);REQUIRE(h.has_value());return *h;};
    auto geometry=carved->road_geometry_at(E0,N0);REQUIRE(geometry);
    std::size_t unpaved_profiled=0,paved_profiled=0;
    for(const auto& e:geometry->entries) if(e.profile) (e.profile->attributes.land_class==g2m::LandClass::UnpavedRoad?unpaved_profiled:paved_profiled)++;
    std::printf("UNPAVED_CENSUS entries=%zu profiled_unpaved=%zu profiled_paved=%zu declined=%zu\n",geometry->entries.size(),unpaved_profiled,paved_profiled,geometry->entries.size()-unpaved_profiled-paved_profiled);
    for(const auto& e:geometry->entries) {
        if(!e.profile||(e.way_id!=27014116&&e.way_id!=27014178&&e.way_id!=27014210)) continue;
        const auto& p=*e.profile;const double len=p.reference.length_m;
        double best=1e18;double s_end=0;
        for(const double s:{0.0,len}) {auto r=p.reference.at(s);REQUIRE(r.ok());const double d=std::hypot(r.value().x-E0,r.value().y-N0);if(d<best){best=d;s_end=s;}}
        const double dir=s_end==0?1:-1;
        const double deck_z=p.at(s_end).value().height_m;
        for(const double inset:{0.5,1.5}) {
            const double s=s_end+dir*inset;auto r=p.reference.at(s);REQUIRE(r.ok());const double z=p.at(s).value().height_m;
            std::printf("BRIDGE_END way=%lld end_dist_to_mark=%.2f inset=%.1f deck_z=%.3f profile_z=%.3f raw-profile=%.3f old-profile=%.3f carved-profile=%.3f carved-deck=%.3f\n",
                static_cast<long long>(e.way_id),best,inset,deck_z,z,sample(*raw,r.value().x,r.value().y)-z,sample(*old,r.value().x,r.value().y)-z,sample(*carved,r.value().x,r.value().y)-z,sample(*carved,r.value().x,r.value().y)-deck_z);
        }
        // Cross slope 15 m in from the end (or mid-way on a short approach), +-1 m across (the track is 3 m wide).
        const double s=s_end+dir*std::min(15.0,len*.5);auto r=p.reference.at(s);REQUIRE(r.ok());
        const double nx=-std::sin(r.value().heading),ny=std::cos(r.value().heading);
        auto slope=[&](rg::WorldTerrain& t){return (sample(t,r.value().x+nx,r.value().y+ny)-sample(t,r.value().x-nx,r.value().y-ny))/2;};
        std::printf("CROSS_SLOPE way=%lld raw=%.4f old=%.4f carved=%.4f\n",static_cast<long long>(e.way_id),slope(*raw),slope(*old),slope(*carved));
    }
    // Declined entries: why, and how the levelled fallback leaves them (cross slope +-1 m, worst 1 m step along the polyline).
    const g2m::TileKey key{{32},0,static_cast<std::int32_t>(std::floor(E0/256)),static_cast<std::int32_t>(std::floor(N0/256))};
    std::vector<const g2m::HeightTile*> dem_tiles;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){g2m::TileKey k=key;k.x+=dx;k.y+=dy;if(const auto* t=raw->height_tile(k))dem_tiles.push_back(t);}
    auto dem=g2m::RoadDemSampler::make(dem_tiles);REQUIRE(dem.ok());
    const auto levelled=rg::level_declined_unpaved(*geometry,dem.value());
    for(const auto& e:geometry->entries) if(!e.profile) std::printf("DECLINED way=%lld refs=%u:%u reason=%s class=%s tags=%s\n",static_cast<long long>(e.way_id),e.stretch.start_ref,e.stretch.end_ref,e.decline?e.decline->message.c_str():"(none)",declined_class(geometry->source.graph,e.way_id).c_str(),declined_tags(geometry->source.graph,e.way_id).c_str());
    for(const auto& w:levelled) {
        double worst_step=0,worst_cross_raw=0,worst_cross_old=0,worst_cross=0;double pz=0;bool first=true;
        for(std::size_t i=1;i<w.points.size();++i) {
            const auto& a=w.points[i-1];const auto& b=w.points[i];const double len=std::hypot(b[0]-a[0],b[1]-a[1]);
            const double nx=-(b[1]-a[1])/len,ny=(b[0]-a[0])/len;
            for(double d=0;d<len;d+=1) {
                const double x=a[0]+(b[0]-a[0])*d/len,y=a[1]+(b[1]-a[1])*d/len;
                const double z=sample(*carved,x,y);if(!first)worst_step=std::max(worst_step,std::abs(z-pz));pz=z;first=false;
                worst_cross=std::max(worst_cross,std::abs(sample(*carved,x+nx,y+ny)-sample(*carved,x-nx,y-ny))/2);
                worst_cross_old=std::max(worst_cross_old,std::abs(sample(*old,x+nx,y+ny)-sample(*old,x-nx,y-ny))/2);
            }
        }
        (void)worst_cross_raw;
        std::printf("LEVELLED way=%lld points=%zu max_step_1m(carved)=%.3f max_cross_slope carved=%.4f old=%.4f\n",static_cast<long long>(w.way),w.points.size(),worst_step,worst_cross,worst_cross_old);
    }
    // Cost: patch construction and apply on the mark's level-0 tile, carve_unpaved off (paved only) vs on.
    const g2m::HeightTile* base=raw->height_tile(key);REQUIRE(base);
    for(const int mode:{0,1,2}) {   // 0 paved only, 1 + profiled unpaved (758a1d4), 2 + levelled fallback
        const bool carve=mode>0;
        using clock=std::chrono::steady_clock;const int reps=20;double build=0,apply=0;std::size_t segs=0;
        for(int i=0;i<reps;++i) {
            const auto a=clock::now();if(mode==2)(void)rg::level_declined_unpaved(*geometry,dem.value());rg::RoadSurfacePatch patch(*geometry,config->road_verge_drop_m,rg::RoadSeparation{},carve,mode==2?&levelled:nullptr);const auto b=clock::now();
            g2m::HeightTile copy=*base;patch.apply(copy);const auto c=clock::now();
            build+=std::chrono::duration<double,std::milli>(b-a).count();apply+=std::chrono::duration<double,std::milli>(c-b).count();segs=patch.accepted;
        }
        std::printf("PATCH_COST carve_unpaved=%d build_ms=%.3f apply_ms=%.3f accepted_entries=%zu\n",carve,build/reps,apply/reps,segs);
    }
}
TEST_CASE("B8 real-data road-profile roughness comparison", "[.][realdata][road_surface]") {
    if(!std::getenv("RG_G2M_HOME")) { SKIP("Set RG_G2M_HOME for the local B8 store"); }
    std::string error;
    auto config=rg::load_world_config(std::string(RG_SOURCE_DIR)+"/data/world/world_config.json",&error);
    REQUIRE(config.has_value());
    auto route=rg::load_route(std::string(RG_SOURCE_DIR)+"/data/routes/home_r1_drive.json",&error);
    REQUIRE(route.has_value());
    auto paved=rg::WorldTerrain::open(*config,&error);REQUIRE(paved);
    config->physics.road_surfaces.enabled=false;
    config->terrain_smoothing.enabled=false;
    auto raw=rg::WorldTerrain::open(*config,&error);REQUIRE(raw);
    double raw_rough=0,paved_rough=0;std::size_t count=0,changed=0;
    // Compare the complete B8 route, including its tagged and inferred spans.
    double previous_raw=0,previous_paved=0,previous_grade_raw=0,previous_grade_paved=0,length=0;
    auto* csv=std::fopen((std::string(RG_SOURCE_DIR)+"/out/b8_surface_comparison.csv").c_str(),"w");
    REQUIRE(csv);std::fputs("easting,northing,raw_height,road_height\n",csv);
    for(std::size_t i=0;i<route->waypoints.size();++i) {
        const auto& point=route->waypoints[i];
        const double e=point.x+config->session_origin_utm.e0,n=point.y+config->session_origin_utm.n0;
        auto lookup_raw=[&](const g2m::TileKey& key){return raw->height_tile(key);};
        auto lookup_paved=[&](const g2m::TileKey& key){return paved->height_tile(key);};
        auto a=g2m::world::sample_height_bilinear(lookup_raw,{32},0,0,e,n);
        auto b=g2m::world::sample_height_bilinear(lookup_paved,{32},0,0,e,n);
        REQUIRE(a.has_value()); REQUIRE(b.has_value());
        // Ground remains underneath a bridge. Follow only decks aligned with
        // this road, so an overhead crossing does not become the route height.
        const auto& next=route->waypoints[std::min(i+1,route->waypoints.size()-1)];
        const auto& prev=route->waypoints[i==0?0:i-1];
        const double rx=next.x-prev.x,ry=next.y-prev.y,rlen=std::hypot(rx,ry);
        for(const auto& d:paved->road_decks()) {
            const auto& m=d->mesh;const auto rows=m.positions.size()/3/10;
            for(std::size_t row=0;row+1<rows;++row) {
                const double dx=m.positions[(row+1)*15+6]-m.positions[row*15+6],dy=m.positions[(row+1)*15+7]-m.positions[row*15+7];
                if(rlen<.001||std::abs(dx*rx+dy*ry)<.8*rlen*std::hypot(dx,dy)) continue;
                for(std::size_t t=row*24;t<row*24+24;t+=3) {
                    const auto ia=static_cast<std::size_t>(m.indices[t])*3,ib=static_cast<std::size_t>(m.indices[t+1])*3,ic=static_cast<std::size_t>(m.indices[t+2])*3;
                    const double ax=m.origin[0]+m.positions[ia],ay=m.origin[1]+m.positions[ia+1];
                    const double bx=m.origin[0]+m.positions[ib],by=m.origin[1]+m.positions[ib+1];
                    const double cx=m.origin[0]+m.positions[ic],cy=m.origin[1]+m.positions[ic+1];
                    const double det=(by-cy)*(ax-cx)+(cx-bx)*(ay-cy);if(std::abs(det)<1e-9) continue;
                    const double u=((by-cy)*(e-cx)+(cx-bx)*(n-cy))/det,v=((cy-ay)*(e-cx)+(ax-cx)*(n-cy))/det;
                    if(u>=0&&v>=0&&u+v<=1) *b=std::max(*b,u*m.positions[ia+2]+v*m.positions[ib+2]+(1-u-v)*m.positions[ic+2]);
                }
            }
        }
        std::fprintf(csv,"%.3f,%.3f,%.4f,%.4f\n",e,n,*a,*b);
        if(std::abs(*a-*b)>.01) ++changed;
        if(i>0) {
            const auto& q=route->waypoints[i-1];const double ds=std::hypot(point.x-q.x,point.y-q.y);length+=ds;
            if(ds>.01) {
                const double ga=(*a-previous_raw)/ds,gb=(*b-previous_paved)/ds;
                if(count>0) {raw_rough+=std::abs(ga-previous_grade_raw);paved_rough+=std::abs(gb-previous_grade_paved);}
                previous_grade_raw=ga;previous_grade_paved=gb;++count;
            }
        }
        previous_raw=*a;previous_paved=*b;if(length>10000) break;
    }
    std::fclose(csv);
    std::printf("B8_SURFACE length_m=%.1f changed=%zu samples=%zu raw_roughness=%.6f road_roughness=%.6f\n",length,changed,count,raw_rough,paved_rough);
    CHECK(changed>0);CHECK(paved_rough<raw_rough*.8);
}

TEST_CASE("Inspect reported B8 structures", "[.][realdata][structures]") {
    if(!std::getenv("RG_G2M_HOME")) SKIP("Local source store required");
    std::string error;auto config=rg::load_world_config(std::string(RG_SOURCE_DIR)+"/data/world/world_config.json",&error);REQUIRE(config);
    auto terrain=rg::WorldTerrain::open(*config,&error);REQUIRE(terrain);
    const double points[][2]={{50.121806,8.524495},{50.123512,8.515598},{50.126719,8.502332},{50.130483,8.491895},{50.135940,8.486279},{50.141900,8.479882},{50.149487,8.466567}};
    g2m::geo::Utm utm;
    for(const auto& point:points) {
        const auto p=utm.forward({32},point[0],point[1]);
        std::printf("STRUCTURE_POINT lat=%.6f lon=%.6f E=%.3f N=%.3f\n",point[0],point[1],p.easting,p.northing);
        auto geometry=terrain->road_geometry_at(p.easting,p.northing);REQUIRE(geometry);
        const auto decks=terrain->road_decks();
        const std::vector<std::vector<std::int64_t>> expected{{8099864,8099866},{5558250},{1096866567,1096866569},{14799333},{23384258,5217272,319863002},{23091108,5217272,319863002},{32275368}};
        const auto index=static_cast<std::size_t>(&point-points);
        for(const auto id:expected[index]) {
            INFO("Required structure way "<<id);
            CHECK(std::any_of(decks.begin(),decks.end(),[&](const auto& d){return d->way_id==id;}));
        }
        double nearest=1e9;std::shared_ptr<const rg::RoadDeck> nearest_deck;
        for(const auto& d:decks) for(std::size_t v=0;v<d->mesh.positions.size();v+=3) {
            const double distance=std::hypot(d->mesh.origin[0]+d->mesh.positions[v]-p.easting,d->mesh.origin[1]+d->mesh.positions[v+1]-p.northing);
            if(distance<nearest) {nearest=distance;nearest_deck=d;}
        }
        INFO("Reported crossing "<<point[0]<<","<<point[1]<<" nearest deck="<<nearest);
        REQUIRE(nearest<40);REQUIRE(nearest_deck);
        ps::WorldConfig wc;wc.job_workers=1;ps::World world(wc);
        ps::MeshShape shape;const auto& mesh=nearest_deck->mesh;
        for(std::size_t v=0;v<mesh.positions.size();v+=3) shape.vertices.push_back({mesh.positions[v],mesh.positions[v+1],mesh.positions[v+2]});
        shape.indices.assign(mesh.indices.begin(),mesh.indices.end());
        ps::BodyDesc body;body.motion=ps::BodyMotionType::Static;body.shape=std::move(shape);world.create_body(body);
        // A point inside the first deck quad verifies actual engine collision
        // winding, not only that a render mesh was generated.
        const ps::Vec3 test_point{(mesh.positions[6]+mesh.positions[21])/2.0,(mesh.positions[7]+mesh.positions[22])/2.0,(mesh.positions[8]+mesh.positions[23])/2.0};
        const auto hit=world.backend().ray_cast(test_point+ps::Vec3{0,0,2},{0,0,-1},4);
        CHECK(hit.hit);CHECK(hit.point.z==Catch::Approx(test_point.z).margin(.05)); const auto contact=world.backend().shape_cast(ps::SphereShape{.1},ps::Pose{test_point+ps::Vec3{0,0,2}},{0,0,-1},4); CHECK(contact.hit);CHECK(contact.normal.z>.95);
        for(const auto& way:geometry->source.graph.ways) {
            double distance=1e9;
            for(std::size_t i=1;i<way.node_ids.size();++i) {
                const auto node=[&](auto id){return std::lower_bound(geometry->source.graph.nodes.begin(),geometry->source.graph.nodes.end(),id,[](const auto& n,auto value){return n.osm_id<value;})->position;};
                const auto a=node(way.node_ids[i-1]),b=node(way.node_ids[i]);
                const double dx=(b.x-a.x)/1000.0,dy=(b.y-a.y)/1000.0;
                const double x=p.easting-a.x/1000.0,y=p.northing-a.y/1000.0;
                const double t=std::clamp((x*dx+y*dy)/std::max(1e-9,dx*dx+dy*dy),0.0,1.0);
                distance=std::min(distance,std::hypot(x-t*dx,y-t*dy));
            }
            if(distance>45) continue;
            std::printf("STRUCTURE_WAY id=%lld distance=%.1f refs=%zu",static_cast<long long>(way.osm_id),distance,way.node_ids.size());
            for(const auto& tag:way.tags) if(tag.first=="highway"||tag.first=="bridge"||tag.first=="tunnel"||tag.first=="layer"||tag.first=="ref"||tag.first=="name") std::printf(" %s=%s",tag.first.c_str(),tag.second.c_str());
            std::puts("");
            for(const auto& entry:geometry->entries) if(entry.way_id==way.osm_id) std::printf("STRUCTURE_PROFILE refs=%u:%u accepted=%d reason=%s\n",entry.stretch.start_ref,entry.stretch.end_ref,entry.profile.has_value(),entry.decline?entry.decline->message.c_str():"ok");
        }
    }
}


TEST_CASE("Owner B8 crossing has no terrain protruding through its roof", "[.][realdata][owner_impact]") {
 if(!std::getenv("RG_G2M_HOME"))SKIP("Local source store required");std::string error;
 auto config=rg::load_world_config(std::string(RG_SOURCE_DIR)+"/data/world/world_config.json",&error);REQUIRE(config);
 auto terrain=rg::WorldTerrain::open(*config,&error);REQUIRE(terrain);
 auto geometry=terrain->road_geometry_at(463270.877,5553889.740);REQUIRE(geometry);
 const auto decks=terrain->road_decks();auto found=std::find_if(decks.begin(),decks.end(),[](const auto& d){return d->way_id==5217272&&d->inferred;});REQUIRE(found!=decks.end());
 const auto& deck=**found;const auto& mesh=deck.mesh;const auto rows=mesh.positions.size()/30;
 const auto sample=[&](double e,double n){return g2m::world::sample_height_bilinear([&](const auto& k){return terrain->height_tile_shared(k).tile.get();},{32},0,0,e,n);};
 for(std::size_t i=6;i+6<rows;++i) {
  const auto a=i*15+6,b=(i+1)*15+6;const double dx=mesh.positions[b]-mesh.positions[a],dy=mesh.positions[b+1]-mesh.positions[a+1],length=std::hypot(dx,dy);
  const double station=deck.start_station+(deck.end_station-deck.start_station)*i/(rows-1);
  for(double lateral:{-1.,0.,1.}) {
   const double e=mesh.origin[0]+mesh.positions[a]-dy/length*lateral,n=mesh.origin[1]+mesh.positions[a+1]+dx/length*lateral;
   const auto ground=sample(e,n),top=rg::road_deck_height(deck,station,lateral);REQUIRE(ground);REQUIRE(top);
   INFO("roof station="<<station<<" lateral="<<lateral<<" ground="<<*ground<<" top="<<*top);
   CHECK(*ground<=*top-.45);
  }
 }
 for(const auto& entry:geometry->entries)if(entry.way_id==deck.way_id&&entry.profile) {
  auto start=entry.profile->at(deck.start_station),end=entry.profile->at(deck.end_station);REQUIRE(start);REQUIRE(end);
  auto roof_start=deck.vertical.front().at(deck.start_station),roof_end=deck.vertical.back().at(deck.end_station);REQUIRE(roof_start);REQUIRE(roof_end);
  CHECK(roof_start->grade==Catch::Approx(start->grade).margin(1e-8));CHECK(roof_end->grade==Catch::Approx(end->grade).margin(1e-8));
 }
}

TEST_CASE("Bridge decks keep their last station whatever the span length", "[road_surface][deck]") {
    // The deck mesh samples stations from+(to-from)*i/count. That value can sit one ulp past the profile end,
    // which a served profile rejects ("station outside profile"); the deck then vanished (way 32275368 at 072a321).
    int checked=0;
    for(int k=0;k<400;++k) {
        const double length=20+0.3731*k+1e-7*k;
        auto tile=geometry(true);
        auto& p=*tile.entries[0].profile;
        p.reference.length_m=length;p.reference.segments[0].curve.length=length;
        p.vertical.segments[0].length_m=length;
        const auto decks=rg::build_road_decks(tile);
        INFO("span length "<<length);
        REQUIRE(decks.size()==1);
        ++checked;
    }
    CHECK(checked==400);
}

TEST_CASE("A66 Unterliederbach approach has a full-width collider and no road ribbon on the retaining slope", "[.][realdata][a66_bridge]") {
    std::string error;
    auto config=rg::load_world_config(std::string(RG_SOURCE_DIR)+"/data/world/world_config_rhein_main_corridor.json",&error);
    REQUIRE(config);
    if(!std::filesystem::exists(config->source_store.dir)) SKIP("Local corridor source store required");
    config->derived_store.dir=std::string(RG_SOURCE_DIR)+"/out/a66-bridge-regression-derived";
    auto terrain=rg::WorldTerrain::open(*config,&error);INFO(error);REQUIRE(terrain);
    const auto geometry=terrain->road_geometry_at(466651.65,5551546.78);REQUIRE(geometry);
    const auto entry=std::find_if(geometry->entries.begin(),geometry->entries.end(),[](const auto& e){return e.way_id==23658591;});
    REQUIRE(entry!=geometry->entries.end());REQUIRE(entry->profile);REQUIRE(entry->cross_section);
    const auto& profile=*entry->profile;
    const auto decks=terrain->road_decks();
    const auto found=std::find_if(decks.begin(),decks.end(),[](const auto& d){return d->way_id==23658591&&d->inferred;});
    REQUIRE(found!=decks.end());const auto& deck=**found;
    // The lower slip road is still separated after the old fixed 60 m support cap. Infer to actual overlap's end.
    CHECK(deck.start_station==0);CHECK(deck.end_station>120);CHECK(deck.end_station<=150);
    const auto key=g2m::tile_key_at({32},2,466651.65,5551546.78);REQUIRE(key);
    const auto ribbons=terrain->road_visual_tile(*key,.018);
    std::size_t checked=0;double worst=0;
    for(const auto& v:ribbons.vertices) {
        if(v.lanes!=4||v.verge>.5f||(static_cast<int>(v.flags)&(16|32))!=0||v.v<20||v.v>120)continue;
        const auto p=profile.reference.at(v.v);if(!p)continue;
        const double dx=static_cast<double>(key->min_easting())+v.x-p->x,dy=static_cast<double>(key->min_northing())+v.y-p->y;
        if(std::abs(dx*std::cos(p->heading)+dy*std::sin(p->heading))>.01)continue;
        const double t=-dx*std::sin(p->heading)+dy*std::cos(p->heading);
        const auto f=g2m::carve_footprint(*entry->cross_section,v.v);
        if(t<f.roadbed_right-.01||t>f.roadbed_left+.01)continue;
        const auto top=rg::road_deck_height(deck,v.v,t);REQUIRE(top);
        worst=std::max(worst,std::abs(v.z-.018-*top));++checked;
    }
    INFO("ribbon samples="<<checked<<" maximum slab mismatch="<<worst);
    CHECK(checked>1000);CHECK(worst<.002);
    // Physics collision at the asymmetric paved shoulders, which used to overhang a slab only 13 m wide.
    ps::WorldConfig wc;wc.job_workers=1;ps::World world(wc);
    ps::MeshShape shape;const auto& mesh=deck.mesh;
    for(std::size_t i=0;i<mesh.positions.size();i+=3)shape.vertices.push_back({mesh.positions[i],mesh.positions[i+1],mesh.positions[i+2]});
    shape.indices.assign(mesh.indices.begin(),mesh.indices.end());
    ps::BodyDesc body;body.motion=ps::BodyMotionType::Static;body.shape=std::move(shape);world.create_body(body);
    for(double station:{20.,70.,120.}) {
        const auto p=profile.reference.at(station);REQUIRE(p);
        const auto f=g2m::carve_footprint(*entry->cross_section,station);
        for(double t:{f.roadbed_right+.2,f.roadbed_left-.2}) {
            const auto top=rg::road_deck_height(deck,station,t);REQUIRE(top);
            const ps::Vec3 point{static_cast<ps::real>(p->x-std::sin(p->heading)*t-mesh.origin[0]),
                static_cast<ps::real>(p->y+std::cos(p->heading)*t-mesh.origin[1]),static_cast<ps::real>(*top)};
            const auto hit=world.backend().ray_cast(point+ps::Vec3{0,0,2},{0,0,-1},4);
            CHECK(hit.hit);CHECK(hit.point.z==Catch::Approx(*top).margin(.02));
            const auto contact=world.backend().shape_cast(ps::SphereShape{.05},ps::Pose{point+ps::Vec3{0,0,2}},{0,0,-1},4);
            CHECK(contact.hit);CHECK(contact.normal.z>.95);
        }
    }
    const auto lower=g2m::world::sample_height_exact([&](const auto& k){return terrain->height_tile(k);},{32},0,0,466651.65,5551546.78);
    REQUIRE(lower);CHECK(*lower>108);CHECK(*lower<111); // B8 remains beneath the A66, with its measured floor.
}

namespace {
g2m::RoadProfile flat_road(double x0,double y0,double heading,double length,int width_mm,int shoulder_mm,int blend_mm,double height) {
    g2m::RoadProfile p;
    p.attributes.width_mm=width_mm; p.attributes.shoulder_mm=shoulder_mm;
    p.attributes.blend_mm=blend_mm; p.attributes.crown_per_mille=25;
    p.attributes.land_class=g2m::LandClass::PavedRoad;
    p.reference.length_m=length;
    g2m::RoadReferenceSegment s; s.curve={x0,y0,heading,length,0,0};
    p.reference.segments.push_back(s);
    p.vertical.segments.push_back({0,length,height,height,0,0});
    return p;
}
}
TEST_CASE("A side road meeting a crowned carriageway ties into its crossfall instead of humping the lanes", "[road_surface][junction]") {
    // Unterliederbach exit onto the B8 (owner report 2026-10-19): a 13 m four-lane street with 25 per mille crown, parking
    // aisles (4 m) leaving it at right angles from nodes on its centre line, both profiles anchored at the same node
    // height. The aisle's normalised score is small inside the main lanes, so it owned those cells with its own uncrowned
    // centre-line height: a 9-10 cm hump across the near-side lanes at every aisle.
    g2m::RoadGeomTile tile;
    tile.entries.push_back({1,{0,1},flat_road(0,128.5,0,256,13000,1500,10000,100),{},{},{}});
    tile.entries.push_back({2,{0,1},flat_road(100.5,128.5,-1.5707963267948966,60,4000,500,3000,100),{},{},{}});
    const rg::RoadSurfacePatch patch(tile);
    auto t=terrain(0);REQUIRE(patch.apply(*t)>0);
    const auto h=[&](int x,int y){return t->h[static_cast<std::size_t>(y)*256+x]/256.0;};
    // Cell row centres 4.0 m and 2.0 m to the aisle side of the main centre line: a driven wheel track. The main road's
    // own crossfall is constant along the row, so the row must stay flat across the aisle mouth (x 96..104).
    for(int y:{124,126}) {
        const double reference=h(60,y);double worst=0,worst_step=0;
        for(int x=61;x<=140;++x) {worst=std::max(worst,std::abs(h(x,y)-reference));worst_step=std::max(worst_step,std::abs(h(x,y)-h(x-1,y)));}
        INFO("row "<<y<<" reference "<<reference<<" worst deviation "<<worst<<" worst 1 m step "<<worst_step);
        CHECK(worst<.01);CHECK(worst_step<.005);
    }
    CHECK(h(60,124)==Catch::Approx(100-.025*(std::sqrt(16.25)-.5)).margin(.005));
    // Past the main road's shoulder plus the aisle's blend the aisle keeps its own profile. From the main carriageway
    // edge it climbs to it as a monotone ramp (no hump, no wall): the 15 cm between the main crossfall at the edge and the
    // aisle profile is spread over the shoulder plus blend (4.5 m), at most 6 cm per metre.
    CHECK(h(100,110)==Catch::Approx(100).margin(.005));
    for(int y=110;y<121;++y) {INFO("aisle axis y="<<y);CHECK(h(100,y)>=h(100,y+1)-.001);CHECK(h(100,y)-h(100,y+1)<.06);}
    // Row 121 lies in the main road's shoulder, where its verge drop takes part in the transition blend: a gutter-like
    // dip of a few millimetres against the lane edge (row 122), not a hump.
    CHECK(std::abs(h(100,121)-h(100,122))<.01);
}

// Lane-surface probe (headless, no Godot): carve footprint of the re-baked home tile around the A66 lane add with and
// without the section-9 lane record. Needs RG_G2M_HOME (source store) and RG_LANE_DERIVED (derived store dir, e.g. the
// scratch re-bake); run with `rg_unit_tests "[lane_probe]"`.
TEST_CASE("Lane records change the carve footprint at the A66 lane add", "[.][realdata][lane_probe]") {
    if(!std::getenv("RG_G2M_HOME")||!std::getenv("RG_LANE_DERIVED")) SKIP("Set RG_G2M_HOME and RG_LANE_DERIVED");
    std::string error;
    auto config=rg::load_world_config(std::string(RG_SOURCE_DIR)+"/data/world/world_config.json",&error);REQUIRE(config);
    auto c=*config;c.derived_store.dir=std::getenv("RG_LANE_DERIVED");
    auto terrain=rg::WorldTerrain::open(c,&error);INFO(error);REQUIRE(terrain);
    const double E=466815.024,N=5551674.976;
    auto geometry=terrain->road_geometry_at(E,N);REQUIRE(geometry);
    std::size_t with_lane=0;for(std::size_t i=0;i<geometry->entries.size();++i) if(g2m::lane_record_of(*geometry,i)) ++with_lane;
    std::printf("LANE_PROBE tile encoding=%u entries=%zu lane_records=%zu\n",static_cast<unsigned>(geometry->encoding),geometry->entries.size(),with_lane);
    struct Hit{std::size_t entry;double dist,s;};std::vector<Hit> hits;
    for(std::size_t i=0;i<geometry->entries.size();++i){
        const auto& e=geometry->entries[i];if(!e.profile||!e.cross_section) continue;
        double best=1e18,bs=0;for(double s=0;s<=e.profile->reference.length_m;s+=1){auto r=e.profile->reference.at(s);if(!r.ok())continue;const double d=std::hypot(r.value().x-E,r.value().y-N);if(d<best){best=d;bs=s;}}
        if(best<60) hits.push_back({i,best,bs});
    }
    std::sort(hits.begin(),hits.end(),[](const Hit& a,const Hit& b){return a.dist<b.dist;});
    std::printf("LANE_PROBE entries within 60 m of the A66 point: %zu\n",hits.size());
    std::size_t entries_shown=0,entries_differing=0;
    for(const auto& h:hits){
        if(entries_shown>=6) break;
        const auto& e=geometry->entries[h.entry];const auto* lane=g2m::lane_record_of(*geometry,h.entry);
        std::printf("LANE_PROBE entry=%zu way=%lld dist=%.1f s0=%.1f len=%.1f bands=%zu lane_record=%d\n",h.entry,static_cast<long long>(e.way_id),h.dist,h.s,e.profile->reference.length_m,e.cross_section->bands.size(),lane?1:0);
        if(!lane) continue;
        ++entries_shown;bool differs=false;
        std::printf("LANE_PROBE   station  | kind-0 (nullptr): carriageway L/R  roadbed L/R  paved L/R  outer L/R | with lane record: carriageway L/R  roadbed L/R  paved L/R  outer L/R | d_roadbed L/R\n");
        for(double ds=-80;ds<=80;ds+=20){
            const double s=h.s+ds;if(s<0||s>e.profile->reference.length_m) continue;
            const auto a=g2m::carve_footprint(*e.cross_section,s,nullptr),b=g2m::carve_footprint(*e.cross_section,s,lane);
            const double dl=b.roadbed_left-a.roadbed_left,dr=b.roadbed_right-a.roadbed_right;
            if(std::abs(dl)>1e-6||std::abs(dr)>1e-6||std::abs(a.outer_left-b.outer_left)>1e-6||std::abs(a.outer_right-b.outer_right)>1e-6||std::abs(a.carriageway_left-b.carriageway_left)>1e-6) differs=true;
            std::printf("LANE_PROBE   %+7.1f | %7.2f %7.2f  %7.2f %7.2f  %7.2f %7.2f  %7.2f %7.2f | %7.2f %7.2f  %7.2f %7.2f  %7.2f %7.2f  %7.2f %7.2f | %+6.2f %+6.2f\n",ds,
                a.carriageway_left,a.carriageway_right,a.roadbed_left,a.roadbed_right,a.paved_left,a.paved_right,a.outer_left,a.outer_right,
                b.carriageway_left,b.carriageway_right,b.roadbed_left,b.roadbed_right,b.paved_left,b.paved_right,b.outer_left,b.outer_right,dl,dr);
        }
        // Lateral scan: R = inside the roadbed (the cells geo2map's carve raster stamps RoadBed, physics road class),
        // v = inside the flat outer area but not the roadbed (shoulder/verge), . = beyond. t positive left.
        for(double ds:{0.0,40.0}){
            const double s=h.s+ds;if(s<0||s>e.profile->reference.length_m) continue;
            const auto a=g2m::carve_footprint(*e.cross_section,s,nullptr),b=g2m::carve_footprint(*e.cross_section,s,lane);
            std::string ra,rb;
            for(int t=-12;t<=10;++t){
                auto cls=[&](const g2m::CarveFootprint& f){return t>=f.roadbed_right&&t<=f.roadbed_left?'R':(t>=f.outer_right&&t<=f.outer_left?'v':'.');};
                ra+=cls(a);rb+=cls(b);
            }
            std::printf("LANE_PROBE   scan s=%+.0f t=-12..+10 step 1  kind-0: %s  with lane: %s\n",ds,ra.c_str(),rb.c_str());
        }
        if(differs) ++entries_differing;
    }
    std::printf("LANE_PROBE entries with lane record shown=%zu differing=%zu\n",entries_shown,entries_differing);
    CHECK(!hits.empty());
}
