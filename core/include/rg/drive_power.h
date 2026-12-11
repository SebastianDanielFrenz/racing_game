// rg/drive_power.h - the HUD / telemetry drive power as a tick mean (owner try 2026-12-08 investigation, GAME-2).
// physics_sim's PowertrainSnapshot::drive_power_w is the LAST SUBSTEP's clutch torque x engine omega (plus the motors' power):
// it swings by hundreds of kW in a DCT or clutch shift while the engine and the wheels do nothing of the kind (measured 410-450 kW
// against a wheel work of ~115 kW). The mean over a tick comes from the energy ledger instead:
//   mean = (d engine_out + d electric_out) / dt        [W; engine_out = the crank's net output work, electric_out = the motors' shaft work]
// then a first-order low pass (time constant data/settings/hud_power.json "filter_tau_s", [AS] 0.25 s) for the dial.
// engine_out is the crank-side work, so in steady state the mean sits ~8-12 kW above the clutch figure (engine friction/pumping
// are not in the clutch power). Pure logic, no physics_sim dependency.
#pragma once

#include <string>

namespace rg {

struct DrivePowerSettings {
    double filter_tau_s = 0.25; // low-pass time constant; 0 = no filter (the tick mean itself)
};

bool load_drive_power_settings(const std::string& path, DrivePowerSettings& out, std::string* error);

class DrivePowerFilter {
public:
    explicit DrivePowerFilter(double tau_s = 0.25) : tau_s_(tau_s) {}
    // Feeds one sample: cumulative energies (J) and the sim time (s). The first call only records the baseline.
    // Returns false when the time did not advance (no update).
    bool update(double engine_out_j, double electric_out_j, double sim_time_s);
    double mean_w() const { return mean_w_; }       // the tick mean over the last interval
    double filtered_w() const { return filtered_w_; }
    void reset() { have_ = false; mean_w_ = filtered_w_ = 0.0; }

private:
    double tau_s_;
    bool have_ = false;
    double e_prev_ = 0.0, t_prev_ = 0.0, mean_w_ = 0.0, filtered_w_ = 0.0;
};

} // namespace rg
