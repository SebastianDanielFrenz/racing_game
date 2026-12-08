#define _CRT_SECURE_NO_WARNINGS
// Deck-end fill rule (geo2map ae4d97e, merge c6023db; racing_game never reads terrain.carved, it carves its own copy of
// terrain.height in RoadSurfacePatch): a ground road ending at a PROFILED bridge's node must not wrap its embankment on
// past the deck's end plane - the round cap (weight 1 within half_width + shoulder) and the blend used to fill the ground
// under whatever the deck spans (deck way 426853114: 418 cells with fill > 0.5 m in geo2map before, 0 after).
//
// Recorded sabotages (temporary edits, each reverted; results in report_carve.md):
//   1  rule off (rule() returns enabled=false)                                    -> "No fill under a short deck" fails
//   2  fade also applied to cuts (road_surface.cpp: drop the `z>raw/256.0` test)  -> "A cutting stays" fails
//   3  no protection of a road's own body (road_surface.cpp: on_road_body ignored) -> "A hairpin that returns" fails
//   4  fill_start_m 0 instead of 1.5 m (rule() below)                             -> "The approach keeps its road" fails
#include "rg/road_surface.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
namespace {
// Three ways in a row along northing 128.5, joined at OSM nodes 2 and 3: ground 1 (x 0..100), a 26 m profiled bridge 2
// (x 100..126), ground 3 (x 126..256). All carry a 10 m wide road, 1 m shoulder, 5 m blend; the road rises 3 %.
g2m::RoadGeomTile geometry(double deck_len=26,bool bridge_profiled=true,double heading_of_third=0) {
    g2m::RoadGeomTile tile;tile.source.key={{32},0,0,0};
    const double x1=100,x2=100+deck_len;
    auto& g=tile.source.graph;
    g.nodes={{1,{0,128500}},{2,{static_cast<std::int64_t>(x1*1000),128500}},{3,{static_cast<std::int64_t>(x2*1000),128500}},{4,{256000,128500}}};
    for(int w=1;w<=3;++w){g2m::RoadGraphWay way;way.osm_id=w;way.rank=1;way.node_ids={w,w+1};way.tags={{"highway","primary"}};
        if(w==2)way.tags.push_back({"bridge","yes"});g.ways.push_back(way);}
    const auto road=[&](std::int64_t way,double from,double to,bool bridge){
        g2m::RoadProfile p;p.attributes.width_mm=10000;p.attributes.shoulder_mm=1000;p.attributes.blend_mm=5000;p.attributes.crown_per_mille=0;
        p.attributes.land_class=g2m::LandClass::PavedRoad;p.attributes.bridge=bridge;
        p.reference.length_m=to-from;g2m::RoadReferenceSegment s;s.curve={from,128.5,heading_of_third*(way==3),to-from,0,0};p.reference.segments.push_back(s);
        p.vertical.segments.push_back({0,to-from,100+.03*from,100+.03*to,.03,.03});
        tile.entries.push_back({way,{0,1},std::move(p),{},{},{}});};
    road(1,0,x1,false);
    if(bridge_profiled) road(2,x1,x2,true);
    road(3,x2,256,false);
    return tile;
}
std::unique_ptr<g2m::HeightTile> terrain(double height_m) {
    auto t=std::make_unique<g2m::HeightTile>();t->key={{32},0,0,0};t->h.fill(static_cast<std::int32_t>(height_m*256));return t;
}
double at(const g2m::HeightTile& t,int x,int y) { return t.h[static_cast<std::size_t>(y)*256+x]/256.0; }
rg::DeckEndFill rule(){return rg::DeckEndFill{};}
// The brief's metric: cells more than 2.5 m past one end plane AND more than 2.5 m before the other, with fill > 0.5 m.
int under_deck_fill(const g2m::HeightTile& t,double dem,double x_lo,double x_hi,double* worst=nullptr){
    int count=0;double w=0;
    for(int y=0;y<256;++y)for(int x=0;x<256;++x){const double c=x+.5;if(c<=x_lo+2.5||c>=x_hi-2.5)continue;
        const double fill=at(t,x,y)-dem;if(fill>.5){++count;w=std::max(w,fill);}}
    if(worst)*worst=w;return count;
}
}
TEST_CASE("No fill under a short deck beyond 2.5 m of either end plane", "[road_surface][deck_end]") {
    const auto tile=geometry();
    const rg::RoadSurfacePatch old_rule(tile,0.06,{},true,nullptr,rg::DeckEndFill{false}),fixed(tile,0.06,{},true,nullptr,rule());
    auto a=terrain(90),b=terrain(90);REQUIRE(old_rule.apply(*a)>0);REQUIRE(fixed.apply(*b)>0);
    double worst_old=0,worst_new=0;
    const int before=under_deck_fill(*a,90,100,126,&worst_old),after=under_deck_fill(*b,90,100,126,&worst_new);
    INFO("before="<<before<<" worst "<<worst_old<<"  after="<<after<<" worst "<<worst_new);
    CHECK(before>100);   // the defect exists in the old rule: the caps and blends of both approaches wrap under the deck
    CHECK(after==0);
}
TEST_CASE("The approach keeps its road up to the deck end and past-plane columns beyond the fade are untouched", "[road_surface][deck_end]") {
    const auto tile=geometry();
    const rg::RoadSurfacePatch old_rule(tile,0.06,{},true,nullptr,rg::DeckEndFill{false}),fixed(tile,0.06,{},true,nullptr,rule());
    auto a=terrain(90),b=terrain(90);old_rule.apply(*a);fixed.apply(*b);
    // The road meets the deck end without a dip: columns up to 1.5 m past the plane (cell centre <= 101.5 and, mirrored, >= 124.5)
    // and everything far from the bridge are bit-identical to the old rule, the road surface included.
    for(int y=0;y<256;++y){
        for(int x=0;x<=100;++x){INFO("x="<<x<<" y="<<y);CHECK(a->h[y*256+x]==b->h[y*256+x]);}
        for(int x=125;x<256;++x){INFO("x="<<x<<" y="<<y);CHECK(a->h[y*256+x]==b->h[y*256+x]);}
    }
    for(int y=124;y<=133;++y) CHECK(at(*b,100,y)==Catch::Approx(100+.03*100).margin(.02));   // the road is still there at the plane (cap at the end point's height)
}
TEST_CASE("A cutting stays: where the road is below the terrain nothing fades", "[road_surface][deck_end]") {
    const auto tile=geometry();
    const rg::RoadSurfacePatch old_rule(tile,0.06,{},true,nullptr,rg::DeckEndFill{false}),fixed(tile,0.06,{},true,nullptr,rule());
    auto a=terrain(130),b=terrain(130);   // road at 100-108 m, terrain 130 m: the approach is a cutting
    old_rule.apply(*a);fixed.apply(*b);
    CHECK(a->h==b->h);
}
TEST_CASE("A deck too short to hold the far approach out: the far approach's own road is never faded", "[road_surface][deck_end]") {
    const auto tile=geometry(8);   // deck 100..108; the right approach's road body starts at 108
    const rg::RoadSurfacePatch fixed(tile,0.06,{},true,nullptr,rule());
    auto b=terrain(90);fixed.apply(*b);
    // 108.5..112 lies more than 1.5 m past the left plane (100) but is the right approach's own paved road (within 6 m of its
    // foot): it keeps the road surface (3 % rise, mirrored at the cap of the left one).
    for(int x=109;x<=125;++x) for(int y=126;y<=130;++y){INFO("x="<<x<<" y="<<y);CHECK(at(*b,x,y)==Catch::Approx(100+.03*(x+.5)).margin(.01));}
}
TEST_CASE("A hairpin that returns past the deck end keeps its own road body", "[road_surface][deck_end]") {
    // Way 4 leaves the bridge node (100, 128.5) away from the deck (west), turns through a 6 m radius U-turn and runs back east
    // along y = 116.5, so its road body lies past the deck's end plane. With a reach long enough for it to carry the plane it must
    // still keep its surface there: only the fill of the round cap past the plane may fade, never the road itself.
    auto tile=geometry();
    tile.source.graph.nodes.push_back({5,{300000,50000}});
    g2m::RoadGraphWay way;way.osm_id=4;way.rank=1;way.node_ids={2,5};way.tags={{"highway","primary"}};tile.source.graph.ways.push_back(way);
    g2m::RoadProfile p;p.attributes.width_mm=10000;p.attributes.shoulder_mm=1000;p.attributes.blend_mm=5000;p.attributes.crown_per_mille=0;
    p.attributes.land_class=g2m::LandClass::PavedRoad;
    const double pi=3.14159265358979323846,arc=pi*6;
    p.reference.length_m=10+arc+50;
    g2m::RoadReferenceSegment a,b,c;a.curve={100,128.5,pi,10,0,0};b.curve={90,128.5,pi,arc,1.0/6,1.0/6};c.curve={90,116.5,2*pi,50,0,0};
    b.station_m=10;c.station_m=10+arc;   // each piece starts where the previous one ends
    p.reference.segments={a,b,c};
    p.vertical.segments.push_back({0,p.reference.length_m,100,100,0,0});
    tile.entries.push_back({4,{0,1},std::move(p),{},{},{}});
    // The first approach must not make this a 'declined' tile; far ground (z 90) leaves 10 m of fill everywhere on the new road.
    rg::DeckEndFill wide;wide.reach_m=100;
    const rg::RoadSurfacePatch old_rule(tile,0,{},true,nullptr,rg::DeckEndFill{false}),fixed(tile,0,{},true,nullptr,wide);
    auto a_t=terrain(90),b_t=terrain(90);old_rule.apply(*a_t);fixed.apply(*b_t);
    int checked=0;
    for(int x=106;x<=135;++x) for(int y=114;y<=118;++y) {   // inside the return leg's road bed (y = 116.5, half width 5), 5 m to 34 m past the plane
        INFO("x="<<x<<" y="<<y);
        CHECK(at(*a_t,x,y)==Catch::Approx(100).margin(.01));
        CHECK(at(*b_t,x,y)==Catch::Approx(100).margin(.01));++checked;
    }
    CHECK(checked>100);
}
// ---- Deck strip (geo2map 8c20dcd, merge 0e8eb82): under a profiled deck the fill of a road not 2.5 m below it is faded out ----
// Recorded sabotages of the strip rule (temporary edits, reverted):
//   S1 strip never acts (strip_under returns 0)                          -> "Strip: a parallel road's fill" fails
//   S2 the strip may raise (no min(w0, ...) clamp: return w0+(shoulder-w0)*under)  -> "Strip: a road keeps a flat shoulder" fails (y 135 is 0.95 m higher with the strip). The shoulder term itself carries no `wall` factor: under the clamp it was unobservable, so it was dropped.
//   S3 no height test (a road 6 m below the deck is faded too)            -> "Strip: a road far below" fails
//   S4 no flat shoulder (shoulder = 0 beyond the core)                    -> "Strip: a road keeps a flat shoulder" fails
namespace {
// geometry() plus a ground way along northing y from x 0..256 (nodes 6, 7) at the profile height of the deck's road, `drop` m lower.
g2m::RoadGeomTile with_parallel_road(double y,double drop=0,double deck_len=60,double from=0,double to=256,int shoulder_mm=1000) {
    auto tile=geometry(deck_len);
    tile.source.graph.nodes.push_back({6,{static_cast<std::int64_t>(from*1000),static_cast<std::int64_t>(y*1000)}});
    tile.source.graph.nodes.push_back({7,{static_cast<std::int64_t>(to*1000),static_cast<std::int64_t>(y*1000)}});
    g2m::RoadGraphWay way;way.osm_id=5;way.rank=1;way.node_ids={6,7};way.tags={{"highway","primary"}};tile.source.graph.ways.push_back(way);
    g2m::RoadProfile p;p.attributes.width_mm=10000;p.attributes.shoulder_mm=shoulder_mm;p.attributes.blend_mm=5000;p.attributes.crown_per_mille=0;
    p.attributes.land_class=g2m::LandClass::PavedRoad;
    p.reference.length_m=to-from;g2m::RoadReferenceSegment s;s.curve={from,y,0,to-from,0,0};p.reference.segments.push_back(s);
    p.vertical.segments.push_back({0,to-from,100+.03*from-drop,100+.03*to-drop,.03,.03});
    tile.entries.push_back({5,{0,1},std::move(p),{},{},{}});
    return tile;
}
rg::DeckEndFill strip_rule(bool on=true){rg::DeckEndFill r;r.strip_enabled=on;return r;}
}
TEST_CASE("Strip: a parallel road's fill is removed under the deck's strip, its core and the ground outside stay", "[road_surface][deck_end][deck_strip]") {
    // Deck 100..160 at y 128.5 (paved half width 5, strip to 6, fade to 7); road C along y = 143 (core 6 m: 137..149, blend 5 m).
    const auto tile=with_parallel_road(143,0,60);
    const rg::RoadSurfacePatch off(tile,0,{},true,nullptr,strip_rule(false)),on(tile,0,{},true,nullptr,strip_rule());
    auto a=terrain(90),b=terrain(90);off.apply(*a);on.apply(*b);
    // Mid deck (x 120..140, well inside both ends): at y = 132..134 C's blend fill (above 90) is gone with the strip, not without it.
    for(int x=120;x<=140;++x) for(int y=132;y<=134;++y) {INFO("x="<<x<<" y="<<y);CHECK(at(*a,x,y)>90.3);CHECK(at(*b,x,y)==Catch::Approx(90).margin(.01));}
    // C's core and its flat shoulder (y 136.5..149.5) and everything beyond the strip's fade (y >= 136) are untouched.
    for(int x=100;x<=160;++x) for(int y=137;y<=150;++y) {INFO("x="<<x<<" y="<<y);CHECK(a->h[y*256+x]==b->h[y*256+x]);}
    // Outside the strip's length (the 1.5 m open ends and beyond) nothing differs.
    for(int y=0;y<256;++y) for(int x=0;x<=100;++x) CHECK(a->h[y*256+x]==b->h[y*256+x]);
    // The strip only removes fill: nowhere is a cell higher with it.
    for(std::size_t i=0;i<a->h.size();++i) CHECK(b->h[i]<=a->h[i]);
}
TEST_CASE("Strip: a road far below the deck keeps its fill", "[road_surface][deck_end][deck_strip]") {
    const auto tile=with_parallel_road(143,6,60);   // C is 6 m below the deck's road (the deck is on 2.5 m clearance)
    const rg::RoadSurfacePatch off(tile,0,{},true,nullptr,strip_rule(false)),on(tile,0,{},true,nullptr,strip_rule());
    auto a=terrain(80),b=terrain(80);off.apply(*a);on.apply(*b);
    CHECK(a->h==b->h);
}
TEST_CASE("Strip: a neighbouring carriageway on its own deck keeps its approach embankment", "[road_surface][deck_end][deck_strip]") {
    // Deck A (way 2) at y = 128.5 from x 100; its twin's ground approach (way 5, to x = 100 + 20) runs beside it at y = 134.5, inside A's strip
    // and fade. Its core and flat shoulder (y 128.5 .. 140.5) are exactly as without the strip rule.
    const auto tile=with_parallel_road(134.5,0,60,0,120);
    const rg::RoadSurfacePatch off(tile,0,{},true,nullptr,strip_rule(false)),on(tile,0,{},true,nullptr,strip_rule());
    auto a=terrain(90),b=terrain(90);off.apply(*a);on.apply(*b);
    for(int x=105;x<=115;++x) for(int y=129;y<=140;++y) {INFO("x="<<x<<" y="<<y);CHECK(a->h[y*256+x]==b->h[y*256+x]);CHECK(at(*b,x,y)>95);}
}
TEST_CASE("Strip: a road keeps a flat shoulder 1 m past its paved edge under the deck", "[road_surface][deck_end][deck_strip]") {
    // Road C (no shoulder of its own, paved edge y 136.3, strip margin 2.5 m so the strip covers y 135.5): the 1 m flat shoulder reaches
    // y 135.3, so there C's blend (0.93 at 0.8 m, 0.9 ... further out) is kept exactly; without the flat shoulder it would already fade.
    const auto tile=with_parallel_road(141.3,0,60,0,256,0);
    auto rule=strip_rule();rule.strip_margin_m=2.5;
    const rg::RoadSurfacePatch off(tile,0,{},true,nullptr,strip_rule(false)),on(tile,0,{},true,nullptr,rule);
    auto a=terrain(90),b=terrain(90);off.apply(*a);on.apply(*b);
    for(int x=120;x<=140;++x) {INFO("x="<<x);CHECK(at(*a,x,135)>95);CHECK(b->h[135*256+x]==a->h[135*256+x]);}
    // ... and further out (beyond shoulder + 1 m fade, y 133.5, still in the strip) the fill is gone.
    for(int x=120;x<=140;++x) CHECK(at(*b,x,133)==Catch::Approx(90).margin(.01));
}
TEST_CASE("Strip: never gives back the fill the end planes removed", "[road_surface][deck_end][deck_strip]") {
    // The approaches' round caps and blends past the end planes are gone with the end-plane rule alone; the strip's flat shoulder
    // (1 m beyond the road's paved edge) must not put any of it back, so with it nowhere is the ground higher than without it.
    const auto tile=with_parallel_road(143,0,26);
    const rg::RoadSurfacePatch plane_only(tile,0,{},true,nullptr,strip_rule(false)),both(tile,0,{},true,nullptr,strip_rule());
    auto a=terrain(90),b=terrain(90);plane_only.apply(*a);both.apply(*b);
    for(std::size_t i=0;i<a->h.size();++i) {INFO("cell "<<i);CHECK(b->h[i]<=a->h[i]);}
    double worst=0;int cells=0;
    for(int y=0;y<256;++y)for(int x=0;x<256;++x){const double c=x+.5;if(c<=102.5||c>=123.5||std::abs(y+.5-128.5)>4)continue;++cells;worst=std::max(worst,at(*b,x,y)-90);}
    INFO("worst fill under the short deck "<<worst);
    CHECK(cells>100);CHECK(worst<=.5);
}
TEST_CASE("Declined (unprofiled) bridges get no end plane: the approach keeps its old wrap", "[road_surface][deck_end]") {
    const auto tile=geometry(26,false);   // no bridge entry at all
    const rg::RoadSurfacePatch old_rule(tile,0.06,{},true,nullptr,rg::DeckEndFill{false}),fixed(tile,0.06,{},true,nullptr,rule());
    auto a=terrain(90),b=terrain(90);old_rule.apply(*a);fixed.apply(*b);
    CHECK(a->h==b->h);
}

// ---- Bend tie (geo2map 6298605, blend-height=nearest): one candidate per road, height from the nearest point ----
namespace {
// One 10 %-grade one-way road along northing 128.5 from x = 40 to 200 whose second lane grows from 0 to 3.5 m over its first
// 30 m (a lane add). Crown 0 and no verge, so inside the road bed the carved height is the profile height at the foot.
g2m::RoadGeomTile taper_geometry(double ramp_m) {
    g2m::RoadGeomTile tile;tile.source.key={{32},0,0,0};
    const double from=40,to=200;
    g2m::RoadProfile p;p.attributes.width_mm=7000;p.attributes.shoulder_mm=0;p.attributes.blend_mm=5000;p.attributes.crown_per_mille=0;
    p.attributes.land_class=g2m::LandClass::PavedRoad;
    p.reference.length_m=to-from;g2m::RoadReferenceSegment s;s.curve={from,128.5,0,to-from,0,0};p.reference.segments.push_back(s);
    p.vertical.segments.push_back({0,to-from,100,100+.10*(to-from),.10,.10});
    g2m::RoadCrossSection xs;xs.length_m=to-from;xs.flags=g2m::kXsOneway;
    g2m::CrossSectionBand a;a.kind=g2m::LaneKind::Driving;a.direction=g2m::LaneDirection::Forward;a.counted=true;a.width_mm=3500;
    auto b=a;b.start={static_cast<std::int32_t>(ramp_m*1000),0};
    xs.bands={a,b};xs.anchor={0,g2m::AnchorEdge::Centre,g2m::PlacementSource::Explicit};
    g2m::RoadGeomEntry entry;entry.way_id=1;entry.stretch={0,1};entry.profile=std::move(p);entry.cross_section=xs;
    tile.entries.push_back(std::move(entry));
    return tile;
}
}
TEST_CASE("Bend tie: where a road's width changes the carved height is the profile height at the nearest point", "[road_surface][bend_tie]") {
    // Measured on a lane-add taper, 10 % grade. Inside the road bed (weight 1) the carved height is the profile height at the
    // foot of the winning segment; the nearest point of the road is the one directly beside the cell (x = cell centre).
    for(const double ramp:{30.0,10.0,0.0}) {   // ramp 0 = constant width: the negative control (no change of width, no difference)
        const auto tile=taper_geometry(ramp);
        const rg::RoadSurfacePatch patch(tile);auto t=terrain(90);REQUIRE(patch.apply(*t)>0);
        const auto& xs=*tile.entries[0].cross_section;
        double worst=0;int cells=0,wx=0,wy=0;
        for(int x=41;x<=198;++x)for(int y=100;y<=156;++y){
            const double e=x+.5,station=e-40,lateral=y+.5-128.5;
            const auto f=g2m::carve_footprint(xs,station);
            if(lateral<f.roadbed_right+.02||lateral>f.roadbed_left-.02) continue;   // road bed only (weight 1)
            ++cells;const double dv=std::abs(at(*t,x,y)-(100+.10*station));if(dv>worst){worst=dv;wx=x;wy=y;}
        }
        INFO("ramp "<<ramp<<" m: cells "<<cells<<" worst |carved - nearest-point profile| = "<<worst*1000<<" mm at x="<<wx<<" y="<<wy);
        CHECK(cells>1000);
        CHECK(worst<=.005+1.0/256);   // 5 mm plus the 1/256 m quantum
    }
}

// ---- Real data (drive_home store): deck way 426853114 and, with RG_DECK_END_RADIUS_M, every profiled bridge within that
// radius of the session origin. Needs RG_G2M_HOME. Three terrains: roads off (the smoothed DEM), deck-end rule off, rule on.
#include "rg/world_terrain.h"
#include "rg/world_config.h"
#include <cstdio>
#include <set>
#include <map>
#include <array>
namespace {
struct DeckEnds { std::int64_t way; std::uint32_t ref; double x[2],y[2],nx[2],ny[2],len,half; std::vector<std::array<double,2>> pts; };
}
TEST_CASE("Deck-end fill on the drive_home store", "[.][realdata][deck_end_region]") {
    if(!std::getenv("RG_G2M_HOME")) SKIP("Set RG_G2M_HOME for the local store");
    std::string error;auto config=rg::load_world_config(std::string(RG_SOURCE_DIR)+"/data/world/world_config.json",&error);REQUIRE(config);
    const double radius=std::getenv("RG_DECK_END_RADIUS_M")?std::atof(std::getenv("RG_DECK_END_RADIUS_M")):0;
    // 1. the decks
    std::vector<std::shared_ptr<const rg::RoadSurfacePatch>> patches;   // one per probed geometry tile, for in_deck_strip_footprint
    std::vector<DeckEnds> decks;std::set<std::pair<std::int64_t,std::uint32_t>> seen;
    {
        auto terrain=rg::WorldTerrain::open(*config,&error);REQUIRE(terrain);
        std::vector<std::pair<double,double>> probes{{472512,5563220},{457364,5544978}};
        if(radius>0) for(double e=464000-radius;e<=464000+radius;e+=1024) for(double n=5559000-radius;n<=5559000+radius;n+=1024) probes.push_back({e,n});
        for(const auto& [e,n]:probes) {
            const auto geometry=terrain->road_geometry_at(e,n);if(!geometry) continue;
            patches.push_back(std::make_shared<const rg::RoadSurfacePatch>(*geometry,0.06,rg::RoadSeparation{}));
            for(const auto& entry:geometry->entries) {
                if(!entry.profile||!entry.profile->attributes.bridge) continue;
                if(!seen.insert({entry.way_id,entry.stretch.start_ref}).second) continue;
                const auto& ref=entry.profile->reference;const auto a=ref.at(0),b=ref.at(ref.length_m);if(!a.ok()||!b.ok()) continue;
                decks.push_back({entry.way_id,entry.stretch.start_ref,{a.value().x,b.value().x},{a.value().y,b.value().y},
                    {std::cos(a.value().heading),-std::cos(b.value().heading)},{std::sin(a.value().heading),-std::sin(b.value().heading)},ref.length_m,entry.profile->attributes.width_mm/2000.0,{}});
                for(double st=0;st<=ref.length_m;st+=1){const auto q=ref.at(st);if(q.ok())decks.back().pts.push_back({q.value().x,q.value().y});}
            }
        }
    }
    std::printf("DECK_END decks=%zu\n",decks.size());
    // 2. tiles per variant
    const auto fetch=[&](bool roads,bool rule,bool strip){
        auto c=*config;c.physics.road_surfaces.enabled=roads;if(!roads)c.physics.road_surfaces.tiers.clear();c.deck_end_fill_enabled=rule;c.deck_strip_fill_enabled=strip;
        auto terrain=rg::WorldTerrain::open(c,&error);
        if(!terrain) std::printf("OPEN_FAILED roads=%d rule=%d: %s\n",roads?1:0,rule?1:0,error.c_str());
        REQUIRE(terrain);
        std::map<std::pair<int,int>,std::shared_ptr<const g2m::HeightTile>> tiles;
        for(const auto& d:decks) {
            const double x0=std::min(d.x[0],d.x[1])-16,x1=std::max(d.x[0],d.x[1])+16,y0=std::min(d.y[0],d.y[1])-16,y1=std::max(d.y[0],d.y[1])+16;
            for(int tx=static_cast<int>(std::floor(x0/256));tx<=static_cast<int>(std::floor(x1/256));++tx)
                for(int ty=static_cast<int>(std::floor(y0/256));ty<=static_cast<int>(std::floor(y1/256));++ty) {
                    if(tiles.count({tx,ty})) continue;
                    const auto r=terrain->height_tile_shared(g2m::TileKey{{32},0,tx,ty});tiles[{tx,ty}]=r.tile;
                }
        }
        return tiles;
    };
    const auto dem=fetch(false,true,false),old_rule=fetch(true,true,false),new_rule=fetch(true,true,true);   // old_rule = the end-plane rule alone (4025bd84)
    const auto height=[](const auto& tiles,double e,double n)->double{
        const int tx=static_cast<int>(std::floor(e/256)),ty=static_cast<int>(std::floor(n/256));const auto it=tiles.find({tx,ty});
        if(it==tiles.end()||!it->second) return std::nan("");
        const int x=static_cast<int>(e-tx*256.0),y=static_cast<int>(n-ty*256.0);const auto h=it->second->h[static_cast<std::size_t>(y)*256+x];
        return h==g2m::kHeightNoData?std::nan(""):h/256.0;
    };
    // 3. the strict measure: cells more than 2.5 m past one end plane AND more than 2.5 m before the other, within the deck's
    //    half width + 11 m (shoulder + blend of the common ways) of its axis, fill = carved - smoothed DEM.
    long cells[2]={0,0},cells2[2]={0,0};std::map<std::int64_t,std::array<long,6>> per_deck;int ends_with[2]={0,0},ends_with2[2]={0,0},total_ends=0;double worst[2]={0,0};
    for(const auto& d:decks) {
        bool end_hit[2][2]={{false,false},{false,false}},end_hit2[2][2]={{false,false},{false,false}};
        const double ax=d.x[1]-d.x[0],ay=d.y[1]-d.y[0],al=std::hypot(ax,ay);if(al<1e-6) continue;total_ends+=2;
        const double reach=d.half+11;
        for(double e=std::min(d.x[0],d.x[1])-reach-.5;e<=std::max(d.x[0],d.x[1])+reach;e+=1) for(double n=std::min(d.y[0],d.y[1])-reach-.5;n<=std::max(d.y[0],d.y[1])+reach;n+=1) {
            const double ce=std::floor(e)+.5,cn=std::floor(n)+.5;
            const double s0=(ce-d.x[0])*d.nx[0]+(cn-d.y[0])*d.ny[0],s1=(ce-d.x[1])*d.nx[1]+(cn-d.y[1])*d.ny[1];
            if(s0<=2.5||s1<=2.5) continue;
            if(std::abs(((ce-d.x[0])*ay-(cn-d.y[0])*ax)/al)>reach) continue;
            const double base=height(dem,ce,cn);if(std::isnan(base)) continue;
            const int nearer=s0<=s1?0:1;
            for(int v=0;v<2;++v) {
                const double fill=height(v?new_rule:old_rule,ce,cn)-base;
                if(v==1&&fill>.5&&d.way==25995993&&std::getenv("RG_DECK_END_DUMP")) std::printf("REMAIN E %.1f N %.1f fill %.2f s0 %.1f s1 %.1f lat %.1f\n",ce,cn,fill,s0,s1,((ce-d.x[0])*ay-(cn-d.y[0])*ax)/al);
                if(fill>.5&&std::abs(((ce-d.x[0])*ay-(cn-d.y[0])*ax)/al)<=d.half+1)++per_deck[d.way][static_cast<std::size_t>(4+v)];
                if(fill>.5){++cells[v];++per_deck[d.way][static_cast<std::size_t>(v)];worst[v]=std::max(worst[v],fill);end_hit[v][nearer]=true;}
                if(fill>2){++cells2[v];++per_deck[d.way][static_cast<std::size_t>(2+v)];end_hit2[v][nearer]=true;}
            }
        }
        for(int v=0;v<2;++v)for(int k=0;k<2;++k){ends_with[v]+=end_hit[v][k];ends_with2[v]+=end_hit2[v][k];}
        if(d.way==426853114) for(int end=0;end<2;++end) {   // what is left under the deck end: heights along the deck axis, plane at 0, into the deck positive
            std::printf("DECK_END_AXIS end %d (past plane m: dem / rule off / rule on):",end);
            for(const double m:{-3.0,-1.0,0.0,1.0,2.0,3.0,4.0,6.0,8.0,12.0}) {
                const double ce=d.x[end]+d.nx[end]*m,cn=d.y[end]+d.ny[end]*m;
                std::printf("  %+.0f: %.2f/%.2f/%.2f",m,height(dem,ce,cn),height(old_rule,ce,cn),height(new_rule,ce,cn));
            }
            std::printf("\n");
        }
        {
            std::printf("DECK_END_DECK way=%lld half=%.2f length=%.1f ends E %.1f N %.1f / E %.1f N %.1f\n",static_cast<long long>(d.way),d.half,d.len,d.x[0],d.y[0],d.x[1],d.y[1]);
        }
    }
    // 4. cells that differ between the end-plane rule alone and the strip rule: how many lie outside every deck's strip (paved half width
    //    + 2 m + 1 m of sampling slack from the deck's reference line), and how many are higher with the strip.
    {
        long changed=0,outside=0,raised=0,lowered=0;double worst_raise=0;
        // The strip footprint is measured on the geometry the game itself uses for that tile (road_geometry_at its centre, like the carve),
        // not on the probe-grid geometry: a deck near a tile's edge is in the tile's geometry but may be missing from a probe far away.
        auto footprint_terrain=rg::WorldTerrain::open(*config,&error);REQUIRE(footprint_terrain);
        std::map<std::pair<int,int>,std::shared_ptr<const rg::RoadSurfacePatch>> tile_patches;
        const auto tile_patch=[&](int tx,int ty)->std::shared_ptr<const rg::RoadSurfacePatch> {
            const auto found=tile_patches.find({tx,ty});if(found!=tile_patches.end()) return found->second;
            std::shared_ptr<const rg::RoadSurfacePatch> patch;
            if(const auto geometry=footprint_terrain->road_geometry_at(tx*256.0+128,ty*256.0+128)) patch=std::make_shared<const rg::RoadSurfacePatch>(*geometry,0.06,rg::RoadSeparation{});
            return tile_patches[{tx,ty}]=patch;
        };
        for(const auto& [key,tile_a]:old_rule) {
            const auto it=new_rule.find(key);if(it==new_rule.end()||!tile_a||!it->second) continue;
            for(int y=0;y<256;++y)for(int x=0;x<256;++x){
                const auto ha=tile_a->h[static_cast<std::size_t>(y)*256+x],hb=it->second->h[static_cast<std::size_t>(y)*256+x];
                if(ha==hb) continue;++changed;if(hb>ha){++raised;worst_raise=std::max(worst_raise,(hb-ha)/256.0);}else ++lowered;
                const double ce=key.first*256.0+x+.5,cn=key.second*256.0+y+.5;bool inside=false;{const auto pt=tile_patch(key.first,key.second);if(pt&&pt->in_deck_strip_footprint(ce,cn)) inside=true;}
                if(!inside){++outside;if(std::getenv("RG_DECK_END_DUMP"))std::printf("OUTSIDE E %.1f N %.1f dh %.2f\n",ce,cn,(hb-ha)/256.0);}
            }
        }
        std::printf("DECK_STRIP changed=%ld lowered=%ld raised=%ld (worst +%.2f m) outside every strip=%ld\n",changed,lowered,raised,worst_raise,outside);
    }
    for(const auto& [way,c]:per_deck) std::printf("DECK_END_COUNTS way=%lld off: >0.5m %ld (>2m %ld)  on: >0.5m %ld (>2m %ld)  under the deck (lateral <= half+1): %ld -> %ld\n",static_cast<long long>(way),c[0],c[2],c[1],c[3],c[4],c[5]);
    std::printf("DECK_END ends=%d  rule off: cells>0.5m %ld (>2m %ld) ends with fill %d (>2m %d) worst %.2f m | rule on: cells>0.5m %ld (>2m %ld) ends with fill %d (>2m %d) worst %.2f m\n",
        total_ends,cells[0],cells2[0],ends_with[0],ends_with2[0],worst[0],cells[1],cells2[1],ends_with[1],ends_with2[1],worst[1]);
    CHECK(cells[1]<=cells[0]);
}
