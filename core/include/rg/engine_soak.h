// rg/engine_soak.h - a soaked engine follows a temperature cheat (owner 2026-12-09). Pure logic, no physics_sim dependency
// beyond the plain temperature pair. Data: data/settings/engine_soak.json (cheat_follow_band_k, [AS] 25 K).
#pragma once

#include <string>

namespace rg {

struct EngineSoakSettings {
    double cheat_follow_band_k = 25.0; // a lump within this of the old air temperature moves with the air
};

bool load_engine_soak_settings(const std::string& path, EngineSoakSettings& out, std::string* error);

// One lump: shifted by delta_c when |lump - old_air| <= band, else unchanged.
double follow_air_change(double lump_c, double old_air_c, double new_air_c, double band_k) noexcept;

} // namespace rg
