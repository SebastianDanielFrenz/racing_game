#pragma once
// rg/road_tiers.h - road clearing tiers (owner decision 2026-11-02): paved roads fall into six tiers by their OSM tags
// (motorway first ... residential last), each tier is its own physics surface class (road_t1 .. road_t6 in
// data/surfaces/surfaces.json and physics_sim's surface_conditions/default.json) so the winter maintenance of
// physics_sim (snow plough, salt - the timing lives THERE, not here) differs per road class, and the road shader shows
// each ribbon's snow from the class of its own tier.
//
// This header is the game-side glue, engine-neutral (no Godot type): the data file (data/world/road_tiers.json,
// rg.road_tiers/1) -> a g2m::RoadTierMap for geo2map's segment extraction and ribbons, the six SurfaceIds, the
// g2m::RoadValueLut of the physics grip, and the six per-tier snow values read from the physics EnvironmentSnapshot.
#include "g2m/layer/road_tier.h"
#include "g2m/layer/osm_roads.h"
#include "g2m/world/surface_id_table.h"
#include "ps/environment/environment_snapshot.h"
#include "ps/io/surface_table.h"
#include "ps/types.h"
#include "rg/wet_look.h"

#include <array>
#include <optional>
#include <string>

namespace rg {

inline constexpr int kRoadTierCount = 6; // T1 .. T6, zero-based tier 0 .. 5

struct RoadTiersConfig {
    g2m::RoadTierMap map;                              // ordered rules + default tier (geo2map)
    std::array<std::string, kRoadTierCount> surface;   // physics surface class name per tier
};

// Strict loader for "rg.road_tiers/1": unknown keys rejected, exactly the tiers 0..5 each with a non-empty, distinct
// physics_surface, rules with tier 0..5 and non-empty highway names (an empty highways list only together with
// require_motorroad_yes), not both motorroad flags, default_tier 0..5. std::nullopt + *err on failure.
std::optional<RoadTiersConfig> load_road_tiers_config(const std::string& path, std::string* err);

using RoadTierSurfaceIds = std::array<ps::SurfaceId, kRoadTierCount>;

// The six SurfaceIds of cfg.surface in `table`. Throws std::invalid_argument naming the tier and the surface when one is
// not in the table or its id does not fit the 8-bit heightfield material slot (< 255).
RoadTierSurfaceIds resolve_road_tier_surfaces(const ps::io::SurfaceTable& table, const RoadTiersConfig& cfg);

// The physics grip table of road mode with tiers: paved roads of tier t resolve to ids[t], unpaved roads to `unpaved`,
// everything else to `off_road` (g2m::RoadValueLut::by_tier).
g2m::RoadValueLut make_road_tier_lut(const RoadTierSurfaceIds& ids, ps::SurfaceId off_road, ps::SurfaceId unpaved);

// Class mode (render_classes "none": the route-stamped physics class tiles carry TerrainClassTile::road_tier): turns the
// tier ids on in `table`, a PavedRoad node with tier t resolves to ids[t] whatever its surface kind. The slots past the
// six tiers repeat the last one.
void apply_road_tiers_to_class_table(g2m::classes::SurfaceIdTable& table, const RoadTierSurfaceIds& ids);

// Physics snow pack (mm water equivalent) of the six tier classes from an environment snapshot; zeros without an
// environment or surface classes (id out of range, non-finite value).
std::array<double, kRoadTierCount> road_tier_snow_mm(const ps::environment::EnvironmentSnapshot* snapshot,
                                                     const RoadTierSurfaceIds& ids);

// The same for the classes' water film (mm).
std::array<double, kRoadTierCount> road_tier_water_mm(const ps::environment::EnvironmentSnapshot* snapshot,
                                                      const RoadTierSurfaceIds& ids);

// Snow pack (mm water equivalent) and water film (mm) of one surface class; 0 without an environment, surface classes or
// that class.
double surface_snow_mm(const ps::environment::EnvironmentSnapshot* snapshot, ps::SurfaceId id);
double surface_water_mm(const ps::environment::EnvironmentSnapshot* snapshot, ps::SurfaceId id);

// The value the road shader's rg_snow_t1 .. rg_snow_t6 globals take: snow_cover() of each tier's snow pack, the same
// 0..1 normalisation as WetLook::snow (so the ribbon of tier t shows exactly the snow of class road_t(t+1)).
std::array<double, kRoadTierCount> road_tier_snow_cover(const std::array<double, kRoadTierCount>& snow_mm,
                                                        const WetLookConfig& cfg);

} // namespace rg
