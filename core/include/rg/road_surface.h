#pragma once
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/road_dem_sampler.h"
#include "rg/road_structures.h"
#include "g2m/layer/height_tile.h"
#include <array>
#include <optional>
#include <memory>
#include <map>
#include <vector>
#include <utility>
namespace rg {
// Immutable one-metre sampling of accepted ground-road profiles. This is
// applied before the shared tile is published to physics and rendering.
// Bridges/tunnels and explicit declines never carve the ground underneath.
// Fallback level line for an unpaved way that has no served profile (owner rule 2026-11-08: every unpaved way is level;
// the 1 m DEM tilts a path). The way's own polyline, DEM-sampled every <= kLevelStepM and smoothed along it (triangular
// window +-kLevelSmoothM, a pure function of the way's nodes and the DEM, so every tile derives the same line).
struct LevelledWay {
    std::int64_t way=0; std::uint32_t start_ref=0; int layer=0;
    double half_width=1.5,shoulder=0.5,blend=0.5,crown=0;
    std::vector<std::array<double,3>> points; // absolute UTM {easting, northing, height}
};
inline constexpr double kLevelStepM=4,kLevelSmoothM=20;
std::vector<LevelledWay> level_declined_unpaved(const g2m::RoadGeomTile& geometry,const g2m::RoadDemSampler& dem);
// Deck-end fill rule (geo2map ae4d97e, merge c6023db, data/carve/carve_default.json "deck_end"): a ground road that ends at a
// PROFILED bridge's end node does not fill (raise the ground above the smoothed DEM) past the deck's end plane. Values are
// geo2map's [D]; world_config.json "deck_end_fill" overrides them. enabled=false is the recorded sabotage (old behaviour).
struct DeckEndFill {
    bool enabled=true;
    double fill_start_m=1.5;   // [D] geo2map fill_start_mm 1500: the 1 m lattice reads nodes up to 1.42 m past the plane
    double fill_fade_m=1.0;    // [D] geo2map fill_fade_mm 1000
    double reach_m=30.0;       // [D] geo2map reach_mm 30000: only stations this close to the bridge node carry the plane
    double forward_cos=0.5;    // [D] geo2map forward_cos_per_mille 500: dot(direction into stretch, normal into deck) must be <= this
};
class RoadSurfacePatch {
public:
    explicit RoadSurfacePatch(const g2m::RoadGeomTile& geometry,double verge_drop_m=0.0,const RoadSeparation& separation={},bool carve_unpaved=true,const std::vector<LevelledWay>* levelled=nullptr,const DeckEndFill& deck_end={});
    std::size_t apply(g2m::HeightTile& tile) const;
    // Debug/probe aid: every `stride`-th ground (non-tunnel) road segment start as {easting, northing, bed height}
    // (absolute UTM) appended to `out` - the physics road bed at the road centre line.
    void bed_points(std::vector<std::array<double, 3>>& out, int stride) const;
    std::vector<std::shared_ptr<const RoadDeck>> decks;
    std::size_t accepted = 0, declined = 0, separated = 0, levelled_ways = 0;
private:
    // A deck end plane (underpass decks, geo2map D59): the normal points into the deck. A segment of the ground piece
    // next to a served underpass deck does not carve past it: its weight fades to zero over kUnderpassWallFadeM.
    struct DeckPlane { bool on; double x,y,nx,ny; };
    // Fill-only deck planes of a profiled bridge at an end of this segment's stretch (see DeckEndFill); node_lo/node_hi: this
    // segment holds the stretch's own end point at the bridge node (its foot t = 0 / 1 there is not a "foot of another road part").
    struct FillPlanes { DeckPlane lo{false,0,0,0,0},hi{false,0,0,0,0}; bool node_lo=false,node_hi=false; };
    struct Segment { double x0,y0,z0,x1,y1,z1,half_width,shoulder,blend,crown;
        std::int64_t way; std::uint32_t start_ref; int layer; bool tunnel; DeckPlane deck_lo, deck_hi; std::optional<g2m::CarveFootprint> footprint; double reference_offset; FillPlanes fill; };
    struct DeckCut {double x0,y0,z0,x1,y1,z1,half_width,crown,from,total;
        g2m::CrownKind crown_kind; double crown_offset; bool canonical;};
    std::vector<DeckCut> deck_cuts_;
    std::map<std::pair<int,int>,std::vector<std::size_t>> cut_bins_;
    double verge_drop_m_=0;
    DeckEndFill deck_end_;
    RoadSeparation separation_;
    std::vector<Segment> segments_;
    std::map<std::pair<int,int>,std::vector<std::size_t>> bins_;
};
}
