#include "rg/road_surface.h"
#include "g2m/layer/road_surface.h"
#include <algorithm>
#include <cmath>
#include <charconv>
#include <limits>
#include <cstdio>
#include <set>
#include <cstdlib>
namespace rg {
namespace {
constexpr double bin_size = 16;
int bin(double value) { return static_cast<int>(std::floor(value / bin_size)); }
double smooth(double t) { t=std::clamp(t,0.0,1.0); return t*t*(3-2*t); }
// geo2map D59 (terrain_carve.cpp kUnderpassWallFadeM): past an underpass deck's end plane a carve segment's weight
// fades to zero over this distance, so the cutting under the deck keeps steep walls.
constexpr double kUnderpassWallFadeM = 1.0;
// Junction tie-in (see apply): a road ties into a wider one it meets at more than 30 degrees (fully from about 40),
// when the wider half-width exceeds its own by more than kTieInMinWidthGapM (fully from 1 m more).
constexpr double kTieInMaxCos = 0.8660254037844386;
constexpr double kTieInMinWidthGapM = 0.25;
constexpr double kTieInAngleBand = 0.1;  // cosine band over which the angle gate fades in (30 to about 40 degrees)
constexpr double kTieInWidthBandM = 1.0; // half-width band over which the width gate fades in
// The side road returns to its own profile over the wider road's shoulder plus at most this much of its own blend, so
// a long-blend ramp (motorway_link, 15 m) leaving at an angle is not pulled toward the carriageway far from it.
constexpr double kTieInMaxRampM = 3.0;
// Only an at-grade meeting ties in: a side road up to kTieInFullGapM off the wider carriageway's surface (crown and
// profile-fit mismatch at a junction are centimetres to decimetres) ties fully, one more than kTieInFullGapM +
// kTieInGapBandM off (an embankment or cutting crossing it) not at all - independent of the grade-separation clearance.
constexpr double kTieInFullGapM = 0.5;
constexpr double kTieInGapBandM = 0.5;
}
std::vector<LevelledWay> level_declined_unpaved(const g2m::RoadGeomTile& geometry,const g2m::RoadDemSampler& dem) {
    std::vector<LevelledWay> out;
    const auto& graph=geometry.source.graph;const auto zone=geometry.source.key.zone;
    std::vector<std::array<double,3>> pts;std::vector<double> raw,smooth_z;
    for(const auto& entry:geometry.entries) {
        if(entry.profile) continue;
        const auto way=std::lower_bound(graph.ways.begin(),graph.ways.end(),entry.way_id,[](const auto& w,auto id){return w.osm_id<id;});
        if(way==graph.ways.end()||way->osm_id!=entry.way_id) continue;
        if(entry.stretch.end_ref<=entry.stretch.start_ref||entry.stretch.end_ref>=way->node_ids.size()) continue;
        const auto attrs=g2m::resolve_road_attributes(*way);
        if(!attrs||attrs->bridge||attrs->tunnel||attrs->land_class!=g2m::LandClass::UnpavedRoad) continue;
        pts.clear();bool complete=true;
        for(auto r=entry.stretch.start_ref;r<=entry.stretch.end_ref&&complete;++r) {
            const auto id=way->node_ids[r];
            const auto it=std::lower_bound(graph.nodes.begin(),graph.nodes.end(),id,[](const auto& n,auto v){return n.osm_id<v;});
            if(it==graph.nodes.end()||it->osm_id!=id){complete=false;break;}
            const double x=it->position.x/1000.0,y=it->position.y/1000.0;
            if(pts.empty()||std::hypot(x-pts.back()[0],y-pts.back()[1])>1e-6) {
                if(!pts.empty()) {   // subdivide to <= kLevelStepM
                    const auto prev=pts.back();const double len=std::hypot(x-prev[0],y-prev[1]);
                    const int n=std::max(1,static_cast<int>(std::ceil(len/kLevelStepM)));
                    for(int k=1;k<n;++k)pts.push_back({prev[0]+(x-prev[0])*k/n,prev[1]+(y-prev[1])*k/n,0});
                }
                pts.push_back({x,y,0});
            }
        }
        if(!complete||pts.size()<2) continue;
        raw.assign(pts.size(),0);std::vector<double> station(pts.size(),0);
        for(std::size_t i=0;i<pts.size();++i) {
            if(i)station[i]=station[i-1]+std::hypot(pts[i][0]-pts[i-1][0],pts[i][1]-pts[i-1][1]);
            const auto h=dem.sample(zone,{std::llround(pts[i][0]*1000),std::llround(pts[i][1]*1000)});
            if(!h.ok()){complete=false;break;}
            raw[i]=h.value()/256.0;
        }
        if(!complete) continue;
        smooth_z.assign(pts.size(),0);
        for(std::size_t i=0;i<pts.size();++i) {   // triangular window, truncated (renormalised) at the ends
            double sum=0,weight=0;
            for(std::size_t j=i;j<pts.size()&&station[j]-station[i]<kLevelSmoothM;++j){const double w=1-(station[j]-station[i])/kLevelSmoothM;sum+=w*raw[j];weight+=w;}
            for(std::size_t j=i;j-->0&&station[i]-station[j]<kLevelSmoothM;){const double w=1-(station[i]-station[j])/kLevelSmoothM;sum+=w*raw[j];weight+=w;}
            smooth_z[i]=sum/weight;
        }
        LevelledWay lw;lw.way=entry.way_id;lw.start_ref=entry.stretch.start_ref;
        lw.half_width=attrs->width_mm/2000.0;lw.shoulder=attrs->shoulder_mm/1000.0;lw.blend=attrs->blend_mm/1000.0;lw.crown=attrs->crown_per_mille/1000.0;
        for(const auto& [key,value]:way->tags) if(key=="layer") {int parsed=0;const auto result=std::from_chars(value.data(),value.data()+value.size(),parsed);if(result.ec==std::errc{}&&result.ptr==value.data()+value.size())lw.layer=parsed;}
        lw.points.reserve(pts.size());
        for(std::size_t i=0;i<pts.size();++i)lw.points.push_back({pts[i][0],pts[i][1],smooth_z[i]});
        out.push_back(std::move(lw));
    }
    return out;
}
RoadSurfacePatch::RoadSurfacePatch(const g2m::RoadGeomTile& geometry,double verge_drop,const RoadSeparation& separation,bool carve_unpaved,const std::vector<LevelledWay>* levelled,const DeckEndFill& deck_end) : verge_drop_m_(verge_drop),deck_end_(deck_end),separation_(separation) {
    decks=build_road_decks(geometry,separation);
    // Debug: RG_LANE_LOG=1 prints, once per patch, how many entries carry a section-9 lane record (kind 1).
    static const bool lane_log=[]{const char* v=std::getenv("RG_LANE_LOG");return v&&*v&&*v!='0';}();
    if(lane_log){
        std::size_t with_lane=0,with_xs=0;
        for(std::size_t i=0;i<geometry.entries.size();++i){if(g2m::lane_record_of(geometry,i))++with_lane;if(geometry.entries[i].cross_section)++with_xs;}
        std::fprintf(stderr,"RG_LANE_LOG encoding=%u entries=%zu cross_sections=%zu lane_records=%zu gores=%zu components=%zu decks=%zu\n",
            static_cast<unsigned>(geometry.encoding),geometry.entries.size(),with_xs,with_lane,geometry.lane_surfaces.gores.size(),geometry.lane_surfaces.components.size(),decks.size());
    }
    const auto stretch_nodes=[&](const g2m::RoadGeomEntry& entry)->std::pair<std::int64_t,std::int64_t> {
        const auto& ways=geometry.source.graph.ways;
        auto it=std::lower_bound(ways.begin(),ways.end(),entry.way_id,[](const auto& w,auto id){return w.osm_id<id;});
        const g2m::RoadGraphWay* w=(it!=ways.end()&&it->osm_id==entry.way_id)?&*it:nullptr;
        if(!w) return {0,0};
        const auto node=[&](std::uint32_t ref){return ref<w->node_ids.size()?w->node_ids[ref]:std::int64_t{0};};
        return {node(entry.stretch.start_ref),node(entry.stretch.end_ref)};
    };
    // Deck strips: which nodes carry a profiled ground road, and how many profiled deck ends meet at a node. A deck end is open
    // (the strip starts fill_start inside it) unless a further profiled span, and no ground road, carries on there.
    std::set<std::int64_t> ground_at;std::map<std::int64_t,int> spans_at;
    if(deck_end_.enabled&&deck_end_.strip_enabled) for(const auto& entry:geometry.entries) {
        if(!entry.profile) continue;
        const auto nodes=stretch_nodes(entry);
        for(const auto node:{nodes.first,nodes.second}) {if(node==0) continue;if(entry.profile->attributes.bridge) ++spans_at[node];else ground_at.insert(node);}
    }
    const auto span_goes_on=[&](std::int64_t node){const auto it=spans_at.find(node);return it!=spans_at.end()&&it->second>=2&&ground_at.count(node)==0;};
    for(const auto& deck:decks) {
        if(deck->tunnel_floor)continue;
        bool strip=false,open_from=true,open_to=true;
        if(deck_end_.enabled&&deck_end_.strip_enabled&&!deck->inferred) for(const auto& entry:geometry.entries) {
            if(entry.way_id!=deck->way_id||entry.stretch.start_ref!=deck->start_ref) continue;
            if(entry.profile&&entry.profile->attributes.bridge) {strip=true;const auto nodes=stretch_nodes(entry);open_from=!span_goes_on(nodes.first);open_to=!span_goes_on(nodes.second);}
            break;
        }
        // R6: the deck's entry (same way and stretch) carries the section-9 lane record its cross-section was solved with.
        const g2m::LaneSurfaceRecord* deck_lane=nullptr;
        for(std::size_t ei=0;ei<geometry.entries.size();++ei)if(geometry.entries[ei].way_id==deck->way_id&&geometry.entries[ei].stretch.start_ref==deck->start_ref){deck_lane=g2m::lane_record_of(geometry,ei);break;}
        const auto& m=deck->mesh;const auto rows=m.positions.size()/30;
        for(std::size_t i=1;i<rows;++i) {
            const auto a=(i-1)*15+6,b=i*15+6;
            const double total=deck->end_station-deck->start_station;
            const double half_width=(std::hypot(m.positions[a-6]-m.positions[a+6],m.positions[a-5]-m.positions[a+7])+
                std::hypot(m.positions[b-6]-m.positions[b+6],m.positions[b-5]-m.positions[b+7]))*.25;
            const auto f=deck->cross_section?g2m::carve_footprint(*deck->cross_section,deck->start_station+total*(i-.5)/(rows-1),deck_lane):g2m::CarveFootprint{};
            DeckCut cut{m.origin[0]+m.positions[a],m.origin[1]+m.positions[a+1],m.positions[a+2],
                m.origin[0]+m.positions[b],m.origin[1]+m.positions[b+1],m.positions[b+2],
                half_width,deck->crown,total*(i-1)/(rows-1),total,f.crown,(f.roadbed_left+f.roadbed_right)*.5-f.crown_pivot,deck->cross_section.has_value(),strip,open_from,open_to};
            if(strip) any_strip_=true;
            const auto index=deck_cuts_.size();deck_cuts_.push_back(cut);const double radius=cut.half_width+1+(strip?deck_end_.strip_margin_m+deck_end_.fill_fade_m:0.0);
            for(int y=bin(std::min(cut.y0,cut.y1)-radius);y<=bin(std::max(cut.y0,cut.y1)+radius);++y)
                for(int x=bin(std::min(cut.x0,cut.x1)-radius);x<=bin(std::max(cut.x0,cut.x1)+radius);++x)cut_bins_[{x,y}].push_back(index);
        }
    }
    // Deck-end fill rule: the end planes of every PROFILED bridge (declined decks have none: nothing is built there), per OSM
    // end node of the bridge stretch: the deck end point and the unit normal into the deck.
    std::map<std::int64_t,std::vector<DeckPlane>> bridge_ends;
    if(deck_end_.enabled) for(const auto& entry:geometry.entries) {
        if(!entry.profile||!entry.profile->attributes.bridge) continue;
        const auto nodes=stretch_nodes(entry);const auto& ref=entry.profile->reference;
        for(const bool at_end:{false,true}) {
            const auto node=at_end?nodes.second:nodes.first;if(node==0) continue;
            const auto pose=ref.at(at_end?ref.length_m:0.0);if(!pose.ok()) continue;
            const double sign=at_end?-1.0:1.0;
            bridge_ends[node].push_back({true,pose.value().x,pose.value().y,sign*std::cos(pose.value().heading),sign*std::sin(pose.value().heading)});
        }
    }
    for (std::size_t entry_index=0;entry_index<geometry.entries.size();++entry_index) {
        const auto& entry=geometry.entries[entry_index];
        if (!entry.profile) { ++declined; continue; }
        const auto& p = *entry.profile;
        int layer=0;
        const auto way=std::lower_bound(geometry.source.graph.ways.begin(),geometry.source.graph.ways.end(),entry.way_id,[](const auto& w,auto id){return w.osm_id<id;});
        if(way!=geometry.source.graph.ways.end()&&way->osm_id==entry.way_id) for(const auto& [key,value]:way->tags) if(key=="layer") {
            int parsed=0;const auto result=std::from_chars(value.data(),value.data()+value.size(),parsed);
            if(result.ec==std::errc{}&&result.ptr==value.data()+value.size()) layer=parsed;
        }
        if (p.attributes.bridge) { ++separated; continue; }
        // Owner decision 2026-11-08: every unpaved way (track, path, gravel, footway) is carved like a paved road - flat
        // across its width, following the served profile along it - so it meets a bridge deck without a step and the
        // 1 m DEM does not tilt it. A way with no served profile (declined above) is left to the terrain, exactly as a
        // declined paved road is: it has no reference line to level against.
        const bool carved_class=p.attributes.land_class==g2m::LandClass::PavedRoad||(carve_unpaved&&p.attributes.land_class==g2m::LandClass::UnpavedRoad);
        if (!carved_class && !p.attributes.tunnel) continue;
        const int count = std::max(1,static_cast<int>(std::ceil(p.reference.length_m)));
        auto a=p.reference.at(0); auto za=p.at(0);
        if (!a.ok() || !za.ok()) continue;
        ++accepted;
        // End planes of this entry's served underpass decks (D59): {start station, start plane, end station, end plane}.
        struct Span { double start, end; DeckPlane at_start, at_end; };
        std::vector<Span> spans;
        for(const auto& u:geometry.underpasses) {
            if(u.entry_index!=entry_index) continue;
            const auto ps=p.reference.at(u.start_m),pe=p.reference.at(u.end_m);if(!ps.ok()||!pe.ok()) continue;
            spans.push_back({u.start_m,u.end_m,{true,ps.value().x,ps.value().y,std::cos(ps.value().heading),std::sin(ps.value().heading)},
                {true,pe.value().x,pe.value().y,-std::cos(pe.value().heading),-std::sin(pe.value().heading)}});
        }
        // The bridge end planes this ground stretch carries near its two ends: of several decks at one node the one most nearly
        // opposite the stretch wins, and a stretch leaving the node forward along the deck (a fork beside the bridge) gets none.
        DeckPlane fill_lo{false,0,0,0,0},fill_hi{false,0,0,0,0};
        if(!bridge_ends.empty()) {
            const auto nodes=stretch_nodes(entry);
            for(const bool at_end:{false,true}) {
                const auto found=bridge_ends.find(at_end?nodes.second:nodes.first);if(found==bridge_ends.end()) continue;
                const auto pose=p.reference.at(at_end?p.reference.length_m:0.0);if(!pose.ok()) continue;
                const double sign=at_end?-1.0:1.0,gx=sign*std::cos(pose.value().heading),gy=sign*std::sin(pose.value().heading);
                const DeckPlane* plane=nullptr;double best=deck_end_.forward_cos;
                for(const auto& candidate:found->second){const double c=gx*candidate.nx+gy*candidate.ny;if(c<=best&&(!plane||c<best)){plane=&candidate;best=c;}}
                if(plane) (at_end?fill_hi:fill_lo)=*plane;
            }
        }
        for (int i=1;i<=count;++i) {
            const double station = p.reference.length_m*i/count;
            const double prev_station = p.reference.length_m*(i-1)/count;
            auto b=p.reference.at(station); auto zb=p.at(station);
            if (!b.ok() || !zb.ok()) break;
            const bool covered=std::any_of(decks.begin(),decks.end(),[&](const auto& d){
                return d->inferred&&d->way_id==entry.way_id&&d->start_ref==entry.stretch.start_ref&&station>=d->start_station&&station<=d->end_station;
            });
            if(covered) {a=std::move(b);za=std::move(zb);continue;}
            // The piece's deck planes: the nearest underpass deck ending before this station and the nearest starting after it.
            DeckPlane lo{false,0,0,0,0},hi{false,0,0,0,0};double lo_end=-1,hi_start=std::numeric_limits<double>::infinity();
            for(const auto& span:spans) {
                if(span.end<station&&span.end>lo_end) {lo_end=span.end;lo=span.at_end;}
                if(span.start>station&&span.start<hi_start) {hi_start=span.start;hi=span.at_start;}
            }
            // The served ribbon can be asymmetric and wider than the tag-derived attribute width (placement,
            // join tapers and motorway shoulders). Carve and protect that same bed, centred on its own footprint.
            std::optional<g2m::CarveFootprint> footprint;
            double offset=0,half=p.attributes.width_mm/2000.0,shoulder=p.attributes.shoulder_mm/1000.0;
            if(entry.cross_section) {
                footprint=g2m::carve_footprint(*entry.cross_section,station-p.reference.length_m/count*.5,g2m::lane_record_of(geometry,entry_index));
                offset=(footprint->roadbed_left+footprint->roadbed_right)*.5;
                half=(footprint->roadbed_left-footprint->roadbed_right)*.5;
                shoulder=std::max(footprint->outer_left-footprint->roadbed_left,footprint->roadbed_right-footprint->outer_right);
            }
            Segment s{a.value().x-std::sin(a.value().heading)*offset,a.value().y+std::cos(a.value().heading)*offset,za.value().height_m,
                b.value().x-std::sin(b.value().heading)*offset,b.value().y+std::cos(b.value().heading)*offset,zb.value().height_m,
                half,shoulder,
                p.attributes.blend_mm/1000.0,p.attributes.crown_per_mille/1000.0,
                entry.way_id,entry.stretch.start_ref,layer,p.attributes.tunnel,lo,hi,footprint,offset,{}};
            // Only stations within reach of the bridge node carry its plane (geo2map reach_mm).
            if(fill_lo.on&&prev_station<=deck_end_.reach_m) {s.fill.lo=fill_lo;s.fill.node_lo=(i==1);}
            if(fill_hi.on&&station>=p.reference.length_m-deck_end_.reach_m) {s.fill.hi=fill_hi;s.fill.node_hi=(i==count);}
            const double radius=s.half_width+s.shoulder+s.blend;
            const auto index=segments_.size(); segments_.push_back(s);
            for(int y=bin(std::min(s.y0,s.y1)-radius);y<=bin(std::max(s.y0,s.y1)+radius);++y)
                for(int x=bin(std::min(s.x0,s.x1)-radius);x<=bin(std::max(s.x0,s.x1)+radius);++x)
                    bins_[{x,y}].push_back(index);
            a=std::move(b); za=std::move(zb);
        }
    }
    if(carve_unpaved&&levelled) for(const auto& w:*levelled) {
        if(w.points.size()<2) continue;
        ++levelled_ways;
        for(std::size_t i=1;i<w.points.size();++i) {
            const auto& a=w.points[i-1];const auto& b=w.points[i];
            Segment s{a[0],a[1],a[2],b[0],b[1],b[2],w.half_width,w.shoulder,w.blend,w.crown,w.way,w.start_ref,w.layer,false,
                DeckPlane{false,0,0,0,0},DeckPlane{false,0,0,0,0},std::nullopt,0};
            const double radius=s.half_width+s.shoulder+s.blend;
            const auto index=segments_.size(); segments_.push_back(s);
            for(int y=bin(std::min(s.y0,s.y1)-radius);y<=bin(std::max(s.y0,s.y1)+radius);++y)
                for(int x=bin(std::min(s.x0,s.x1)-radius);x<=bin(std::max(s.x0,s.x1)+radius);++x)
                    bins_[{x,y}].push_back(index);
        }
    }
}
void RoadSurfacePatch::bed_points(std::vector<std::array<double, 3>>& out, int stride) const {
    const std::size_t step = static_cast<std::size_t>(stride < 1 ? 1 : stride);
    for (std::size_t i = 0; i < segments_.size(); i += step) {
        const Segment& s = segments_[i];
        if (s.tunnel) continue;
        out.push_back({s.x0, s.y0, s.z0});
    }
}
bool RoadSurfacePatch::in_deck_strip_footprint(double e,double n) const {
    if(!any_strip_) return false;
    const auto found=cut_bins_.find({bin(e),bin(n)});if(found==cut_bins_.end()) return false;
    for(const auto index:found->second) {
        const auto& c=deck_cuts_[index];if(!c.strip) continue;
        const double dx=c.x1-c.x0,dy=c.y1-c.y0,l2=dx*dx+dy*dy;if(l2<1e-12) continue;
        const double t=((e-c.x0)*dx+(n-c.y0)*dy)/l2;if(t<0||t>1) continue;
        if(std::abs((dx*(n-c.y0)-dy*(e-c.x0))/std::sqrt(l2))<c.half_width+deck_end_.strip_margin_m+deck_end_.fill_fade_m) return true;
    }
    return false;
}
std::size_t RoadSurfacePatch::apply(g2m::HeightTile& tile) const {
    std::size_t changed=0;
    const double spacing=std::ldexp(1.0,tile.key.level);
    for(int y=0;y<256;++y) for(int x=0;x<256;++x) {
        auto& raw=tile.h[static_cast<std::size_t>(y)*256+x];
        if(raw==g2m::kHeightNoData) continue;
        const double e=static_cast<double>(tile.key.min_easting())+(x+.5)*spacing;
        const double n=static_cast<double>(tile.key.min_northing())+(y+.5)*spacing;
        const auto candidates=bins_.find({bin(e),bin(n)});
        if(candidates==bins_.end()) continue;
        struct Candidate { const Segment* segment; double score, fraction, wall, fill_left; const Segment* nearest; double near_d, near_fraction, near_ref; };
        std::map<std::pair<std::int64_t,std::uint32_t>,Candidate> roads;
        bool on_road_body=false;   // some road's own body (a foot strictly inside a segment, within half_width + shoulder) lies under this cell
        for(auto index:candidates->second) {
            const auto& s=segments_[index]; const double dx=s.x1-s.x0,dy=s.y1-s.y0;
            const double length2=dx*dx+dy*dy; if(length2<1e-12) continue;
            const double t_raw=((e-s.x0)*dx+(n-s.y0)*dy)/length2;
            const double t=std::clamp(t_raw,0.0,1.0);
            const double d=std::hypot(e-s.x0-t*dx,n-s.y0-t*dy);
            if(d>s.half_width+s.shoulder+s.blend) continue;
            if(t_raw>0&&t_raw<1&&d<=s.half_width+s.shoulder) on_road_body=true;
            // Deck-end fill rule: what is left of a fill past this segment's bridge end planes (1 up to fill_start, 0 from fill_start + fill_fade).
            double fill_left=1;
            for(const auto* plane:{&s.fill.lo,&s.fill.hi}) if(plane->on) {
                const double past=(e-plane->x)*plane->nx+(n-plane->y)*plane->ny-deck_end_.fill_start_m;
                if(past>0) fill_left=std::min(fill_left,past>=deck_end_.fill_fade_m?0.0:1-smooth(past/deck_end_.fill_fade_m));
            }
            // D59: no carve past a served underpass deck's end plane (a 1 m fade keeps the carve continuous).
            double past=0;
            for(const auto* plane:{&s.deck_lo,&s.deck_hi}) if(plane->on) past=std::max(past,(e-plane->x)*plane->nx+(n-plane->y)*plane->ny);
            if(past>=kUnderpassWallFadeM) continue;
            const double wall=1-smooth(past/kUnderpassWallFadeM);
            // Normalised distance gives a wider carriageway its proper footprint.
            const double score=d/(s.half_width+s.shoulder);
            const auto id=std::pair{s.way,s.start_ref};
            auto found=roads.find(id);
            // Bend tie (geo2map blend-height=nearest): the road's weight and ownership stay with the smallest score, but its
            // height comes from the road's nearest point (smallest d; ties to the lower segment, bins are in index order).
            // Where the width changes along a road the smallest score is not the nearest segment, and the height was taken
            // from another station (lane-add taper, 10 % grade: 52 mm).
            // "Nearest" is measured to the road's REFERENCE line: a segment of a ribbon with a cross-section is that line shifted
            // sideways by its own lateral offset, which changes along a taper, so the shifted copies are not at the same station.
            const double lateral_signed=((s.x1-s.x0)*(n-s.y0)-(s.y1-s.y0)*(e-s.x0))/std::sqrt(length2);
            const double d_ref=std::hypot(std::sqrt(std::max(0.0,d*d-lateral_signed*lateral_signed)),lateral_signed+s.reference_offset);
            if(found==roads.end()) roads.insert_or_assign(id,Candidate{&s,score,t,wall,fill_left,&s,d,t,d_ref});
            else {
                auto& c=found->second;
                if(d_ref<c.near_ref-1e-9) {c.nearest=&s;c.near_d=d;c.near_fraction=t;c.near_ref=d_ref;}
                if(score<c.score) {c.segment=&s;c.score=score;c.fraction=t;c.wall=wall;c.fill_left=fill_left;}
            }
        }
        if(roads.empty()) continue;
        // Each nearby road's own surface height at this cell (camber, verge drop; no terrain blend yet).
        struct Road { const Segment* segment; double score, fraction, d, z, wall; bool protects, kept; double bed_z, under; };
        // Deck strips (see DeckEndFill): how much of a FILL of a road whose surface here is z_road a profiled deck above takes away
        // (0 none, 1 all). The side edge, the open ends and the height below the deck each fade over fill_fade_m; the strongest deck wins.
        const std::vector<std::size_t>* strip_cuts=nullptr;
        if(any_strip_) {const auto found=cut_bins_.find({bin(e),bin(n)});if(found!=cut_bins_.end()) strip_cuts=&found->second;}
        const auto strip_under=[&](double z_road)->double {
            if(!strip_cuts) return 0.0;
            double strongest=0;
            for(const auto index:*strip_cuts) {
                const auto& c=deck_cuts_[index];if(!c.strip) continue;
                const double dx=c.x1-c.x0,dy=c.y1-c.y0,l2=dx*dx+dy*dy;if(l2<1e-12) continue;
                const double t=((e-c.x0)*dx+(n-c.y0)*dy)/l2;if(t<0||t>1) continue;
                const double len=std::sqrt(l2),signed_t=(dx*(n-c.y0)-dy*(e-c.x0))/len;
                const double beside=std::max(std::abs(signed_t)-(c.half_width+deck_end_.strip_margin_m),0.0);
                if(!(beside<deck_end_.fill_fade_m)) continue;
                const double station=c.from+t*len;
                double edge=std::numeric_limits<double>::infinity();
                if(c.open_from) edge=station;
                if(c.open_to) edge=std::min(edge,c.total-station);
                if(!(edge>deck_end_.fill_start_m)) continue;
                const double lateral=std::clamp(std::abs(signed_t),0.0,c.half_width);
                double top=c.z0+(c.z1-c.z0)*t-c.crown*(std::sqrt(lateral*lateral+.25)-.5);
                if(c.canonical) top=c.z0+(c.z1-c.z0)*t+g2m::road_crown_m(c.crown_kind,c.crown,c.crown_offset+std::clamp(signed_t,-c.half_width,c.half_width),.5)-g2m::road_crown_m(c.crown_kind,c.crown,c.crown_offset,.5);
                const double high=(z_road-(top-deck_end_.clearance_m))/deck_end_.fill_fade_m;
                if(!(high>0)) continue;
                const double side=beside>0?1-smooth(beside/deck_end_.fill_fade_m):1.0;
                const double along=edge<deck_end_.fill_start_m+deck_end_.fill_fade_m?smooth((edge-deck_end_.fill_start_m)/deck_end_.fill_fade_m):1.0;
                const double height=high<1?smooth(high):1.0;
                strongest=std::max(strongest,side*along*height);
            }
            return strongest;
        };
        // A road's weight at distance d from its segment: its core and blend, and under a deck strip the flat shoulder
        // (shoulder_m past its paved edge, at least its core) with the fill ramping out over fill_fade_m. `wall` is what the end
        // planes (and grade separation) left of it, so the strip never gives back what they took.
        const auto road_weight=[&](const Segment& sg,double dist,double wall,double under)->double {
            const double core=sg.half_width+sg.shoulder;
            const double w0=(dist<=core?1:1-smooth((dist-core)/std::max(.001,sg.blend)))*wall;
            if(!(under>0)) return w0;
            const double beyond=dist-std::max(sg.half_width+deck_end_.shoulder_m,core);
            const double shoulder=beyond>0?(beyond>=deck_end_.fill_fade_m?0.0:1-smooth(beyond/deck_end_.fill_fade_m)):1.0;
            // The strip only takes fill away: where the road's own blend is already below its flat shoulder it keeps that blend.
            return std::min(w0,w0+(shoulder*wall-w0)*under);
        };
        std::vector<Road> near; near.reserve(roads.size());
        for(const auto& [id,c]:roads) {
            (void)id;const auto& r=*c.segment;const double d=c.score*(r.half_width+r.shoulder);
            // The surface height is the road's own at its NEAREST point (bend tie); weight, ownership and distance stay with the score winner.
            const auto& rz=*c.nearest;const double dz=c.near_d,lateral=std::min(dz,rz.half_width);
            double z=rz.z0+(rz.z1-rz.z0)*c.near_fraction-rz.crown*(std::sqrt(lateral*lateral+.25)-.5)-verge_drop_m_*smooth((dz-rz.half_width)/std::max(.001,rz.shoulder));
            // The carriageway surface continued flat past its edge (no verge): what a side road ties into.
            double bed_z=rz.z0+(rz.z1-rz.z0)*c.near_fraction-rz.crown*(std::sqrt(lateral*lateral+.25)-.5);
            if(rz.footprint) {
                const auto& f=*rz.footprint;
                const double signed_d=((rz.x1-rz.x0)*(n-rz.y0)-(rz.y1-rz.y0)*(e-rz.x0))>=0?dz:-dz;
                const double t=std::clamp(rz.reference_offset+signed_d,f.outer_right,f.outer_left);
                z=rz.z0+(rz.z1-rz.z0)*c.near_fraction+g2m::road_crown_m(f.crown,rz.crown,t-f.crown_pivot,.5)
                    -g2m::road_crown_m(f.crown,rz.crown,-f.crown_pivot,.5)+g2m::road_verge_m(f,t,verge_drop_m_);
                const double tb=std::clamp(rz.reference_offset+signed_d,f.roadbed_right,f.roadbed_left);
                bed_z=rz.z0+(rz.z1-rz.z0)*c.near_fraction+g2m::road_crown_m(f.crown,rz.crown,tb-f.crown_pivot,.5)
                    -g2m::road_crown_m(f.crown,rz.crown,-f.crown_pivot,.5);
            }
            // Past a bridge end plane only a FILL fades (the road above the smoothed terrain); a cutting, and any cell on a road's
            // own body (a hairpin or a short deck's far approach), keep their weight. The raw terrain is the smoothed DEM here.
            double wall=c.wall;
            if(c.fill_left<1&&z>raw/256.0&&!on_road_body) wall*=c.fill_left;
            const double under=(z>raw/256.0&&!on_road_body&&!r.tunnel)?strip_under(z):0.0;   // fill only, and not on a road's own body (cores stay)
            near.push_back({&r,c.score,c.fraction,d,z,wall,!r.tunnel&&d<=r.half_width+r.shoulder+separation_.margin_m,true,bed_z,under});
        }
        // Grade separation (RoadSeparation): inside a road's protected footprint, a road more than clearance_m above it
        // is on a structure here and must not lift the terrain, and one more than clearance_m below it (that does not
        // protect this cell itself) must not dig into it. Where two such roads both protect the cell, the lower wins:
        // the upper one cannot stand on ground over a road that is driven underneath.
        for(auto& b:near) {
            if(b.segment->tunnel) continue;
            for(const auto& a:near) {
                if(&a==&b||!a.protects) continue;
                if(b.z>a.z+separation_.clearance_m){b.kept=false;break;}
                if(b.z<a.z-separation_.clearance_m) {
                    // A lower road's blend must return to the embankment before the upper road's protected bed.
                    // Dropping it outright at core + margin cuts a metre-grid staircase into a parallel slip road:
                    // adjacent cells alternate between the excavated lower blend and the untouched upper bed.
                    const double bc=b.segment->half_width+b.segment->shoulder;
                    const double ac=a.segment->half_width+a.segment->shoulder;
                    const double margin=std::max(.001,separation_.margin_m);
                    const double lower_fade=1-smooth((b.d-bc)/margin);
                    const double upper_weight=1-smooth((a.d-ac)/margin);
                    b.wall*=1-upper_weight*(1-lower_fade);
                    if(b.wall<=0){b.kept=false;break;}
                }
            }
        }
        // Junction tie-in: a narrower road meeting a wider one at an angle takes the wider carriageway's own surface
        // (its crossfall) inside that carriageway and returns to its own profile over the wider road's shoulder plus its
        // own blend. Without it the side road's uncrowned centre-line height owns cells inside the wider road's lanes
        // (its normalised score is small there) and lifts a hump across them at every driveway or parking aisle.
        {
            std::vector<double> tied(near.size());const std::size_t count=near.size();
            for(std::size_t i=0;i<count;++i) {
                auto& b=near[i];tied[i]=b.z;if(!b.kept||b.segment->tunnel) continue;
                const auto& B=*b.segment;const double bx=B.x1-B.x0,by=B.y1-B.y0,bl=std::hypot(bx,by);if(bl<1e-9) continue;
                // Every gate is continuous (a hard angle/width/host switch puts a step between neighbouring cells): the
                // tie weight is the strongest host's angle x width x distance weight, the target the weighted mean of
                // the hosts' carriageway surfaces.
                double tie=0,sum=0,weights=0;
                for(const auto& a:near) {
                    if(&a==&b||!a.kept||a.segment->tunnel) continue;
                    const auto& A=*a.segment;
                    const double gap=std::abs(b.z-a.bed_z);
                    if(A.layer!=B.layer||A.blend<=B.blend||gap>separation_.clearance_m) continue;
                    const double ax=A.x1-A.x0,ay=A.y1-A.y0,al=std::hypot(ax,ay);if(al<1e-9) continue;
                    const double cosine=std::abs(ax*bx+ay*by)/(al*bl);
                    const double g=smooth((kTieInMaxCos-cosine)/kTieInAngleBand)*smooth((A.half_width-B.half_width-kTieInMinWidthGapM)/kTieInWidthBandM)
                        *(1-smooth((a.d-A.half_width)/std::max(.001,A.shoulder+std::min(B.blend,kTieInMaxRampM))))
                        *(1-smooth((gap-kTieInFullGapM)/kTieInGapBandM));
                    if(g<=0) continue;
                    tie=std::max(tie,g);sum+=g*a.bed_z;weights+=g;
                }
                if(weights>0) tied[i]=b.z+(sum/weights-b.z)*tie;
            }
            for(std::size_t i=0;i<count;++i) near[i].z=tied[i];
        }
        const Road* best=nullptr;
        for(const auto& r:near) if(r.kept&&(!best||r.score<best->score)) best=&r; // map order: ties go to the smaller id
        if(!best) continue;
        const auto& s=*best->segment; const double distance=best->score, d=best->d;
        const double road=best->z;
        const double weight=road_weight(s,d,best->wall,best->under);
        double height=raw/256.0+(road-raw/256.0)*weight;
        // Nearest-road ownership is discontinuous where ramps merge. Blend
        // the nearest sample from each road across that ownership boundary,
        // keeping grade-separated layers/floors separate and preserving the
        // original profile away from overlapping road footprints.
        double sum=0,weights=0;
        constexpr double transition=.35;
        for(const auto& candidate:near) {
            if(!candidate.kept) continue;
            const auto& other=*candidate.segment;
            if(other.layer!=s.layer || other.tunnel!=s.tunnel) continue;
            const double proximity=1-smooth((candidate.score-distance)/transition);
            if(proximity<=0) continue;
            const double influence=road_weight(other,candidate.d,candidate.wall,candidate.under);
            sum+=proximity*(raw/256.0+(candidate.z-raw/256.0)*influence);weights+=proximity;
        }
        if(weights>0) height=sum/weights;
        const auto quantized=static_cast<std::int32_t>(std::llround(height*256));
        if(quantized!=raw) { raw=quantized; ++changed; }
    }
    // Bare-earth terrain must not protrude through a separately collidable slab.
    // Keep the approach surface flush, then leave clearance below its underside.
    for(int y=0;y<256;++y)for(int x=0;x<256;++x) {
        auto& raw=tile.h[static_cast<std::size_t>(y)*256+x];if(raw==g2m::kHeightNoData)continue;
        const double e=tile.key.min_easting()+(x+.5)*spacing,n=tile.key.min_northing()+(y+.5)*spacing;
        const auto candidates=cut_bins_.find({bin(e),bin(n)});if(candidates==cut_bins_.end())continue;
        double ceiling=raw/256.0;
        for(auto index:candidates->second) {
            const auto& c=deck_cuts_[index];const double dx=c.x1-c.x0,dy=c.y1-c.y0,l2=dx*dx+dy*dy;if(l2<1e-12)continue;
            const double t=((e-c.x0)*dx+(n-c.y0)*dy)/l2;if(t<0||t>1)continue;
            const double lateral=std::abs((e-c.x0)*dy-(n-c.y0)*dx)/std::sqrt(l2);
            if(lateral>c.half_width+1)continue;
            const double station=c.from+t*std::sqrt(l2),edge=std::min(station,c.total-station);
            double top=c.z0+(c.z1-c.z0)*t-c.crown*(std::sqrt(lateral*lateral+.25)-.5);
            if(c.canonical) {
                const double signed_t=(dx*(n-c.y0)-dy*(e-c.x0))/std::sqrt(l2);
                top=c.z0+(c.z1-c.z0)*t+g2m::road_crown_m(c.crown_kind,c.crown,c.crown_offset+signed_t,.5)
                    -g2m::road_crown_m(c.crown_kind,c.crown,c.crown_offset,.5);
            }
            ceiling=std::min(ceiling,top-.55*smooth(edge/4.0));
        }
        const auto quantized=static_cast<std::int32_t>(std::floor(ceiling*256));
        if(quantized<raw){raw=quantized;++changed;}
    }
    return changed;
}
}
