// rg/soil_bearing.h - soft ground for the road game (FARM-7, ported from the farm's soil_bearing_table.h and docs/farm/soft_soil.md).
//
// physics_sim's wheel law (ps/machine/soil_bearing.h) sinks a wheel into the ground where an ISoilSource gives a bearing. The farm answers from its
// field cells; here RoadSoilSource answers from the physics SURFACE under the wheel (the cell id the terrain already carries) and that surface
// class's water: the environment's soil_moisture (theta) over the class's field capacity is the wetness the table mixes firm and wet parameters with.
// Only classes named in data/soil_bearing.json are soft (dirt, grass, field, sand, gravel...); asphalt and every other class return "no soft soil", so
// a car on a road is exactly what it was. No file, no source: SessionConfig::soil_bearing_path empty keeps every hash bit-identical.
// Friction stays with ConditionGrip (lambda_mu x wet factor); this layer adds only the sinking, the compaction resistance and the thrust cap.
#pragma once

#include "ps/backend/i_rigid_backend.h"
#include "ps/machine/soil_bearing.h"
#include "ps/machine/soil_source.h"
#include "ps/types.h"

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace rg {

struct SoilBearingSet {
    double kc = 0.0, kphi = 0.0, n = 1.0, cohesion_pa = 0.0, phi_deg = 0.0;
};

struct SoilBearingTable {
    bool loaded = false;
    double firm_wetness = 0.6, wet_wetness = 1.5;
    // kc and kphi x (1 + stiffening x class compaction), one factor for the firm set and one for the wet set (mixed by wetness afterwards): a packed road is
    // near rigid when dry but turns to mud when soaked, so the dry factor is large and the wet one small. The farm: 0.5 for both.
    double compaction_stiffening = 0.0, compaction_stiffening_wet = 0.0;
    double slip_stiffness_k_m = 0.0; // > 0: the soil's own shear modulus gives the slip stiffness (FARM-42); 0: the tyre file's
    std::array<std::array<SoilBearingSet, 2>, 3> sets{}; // [SoilTexture][0 firm, 1 wet]
    [[nodiscard]] double mix_t(double wetness) const noexcept {
        const double t = (wetness - firm_wetness) / (wet_wetness - firm_wetness);
        return t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    }
    [[nodiscard]] ps::machine::SoilBearing at(ps::machine::SoilTexture texture, double wetness, double compaction = 0.0) const noexcept;
};

struct SoilSurfaceClass {
    bool soft = false;
    ps::machine::SoilTexture texture = ps::machine::SoilTexture::Medium;
    double compaction = 0.0; // 0 loose (tilled field, sand) .. 1 road-packed (traffic has compacted it)
    double theta_fc = 0.25; // field capacity of the class (surface_conditions/default.json): wetness = theta / theta_fc
};

struct SoilBearingConfig {
    SoilBearingTable table;
    std::unordered_map<std::string, SoilSurfaceClass> surfaces; // by surface name
};

// Reads data/soil_bearing.json (rg.soil_bearing/1). Exception-free: returns false and sets *error.
bool load_soil_bearing_config(const std::string& path, SoilBearingConfig& out, std::string* error);

class RoadSoilSource final : public ps::machine::ISoilSource {
public:
    // by_surface is indexed by SurfaceId (SurfaceTable ids); `excluded` are bodies the ground probe ignores (the player's chassis).
    RoadSoilSource(const ps::IRigidBackend& backend, SoilBearingTable table, std::vector<SoilSurfaceClass> by_surface, std::vector<ps::BodyId> excluded);

    // Called by the session between steps: the height the ground probe starts above, and each class's water.
    void set_reference_z(double z) noexcept { ref_z_.store(z, std::memory_order_relaxed); }
    void set_moisture(ps::SurfaceId id, double theta) noexcept;

    [[nodiscard]] ps::machine::SoilSample sample(ps::real, ps::real) const noexcept override { return {}; } // no tool works this ground
    [[nodiscard]] ps::machine::SoilBearing bearing(ps::real x, ps::real y) const noexcept override;
    // The same law for one surface and a wetness (tests and the HUD): not valid for a hard class.
    [[nodiscard]] ps::machine::SoilBearing bearing_for(ps::SurfaceId id, double wetness) const noexcept;

private:
    const ps::IRigidBackend& backend_;
    SoilBearingTable table_;
    std::vector<SoilSurfaceClass> by_surface_;
    std::vector<ps::BodyId> excluded_;
    std::unique_ptr<std::atomic<double>[]> moisture_; // theta per surface id
    std::atomic<double> ref_z_{0.0};
};

} // namespace rg
