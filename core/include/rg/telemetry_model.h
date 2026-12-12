// rg/telemetry_model.h - the telemetry overlay's data (RACE-12 / RACE-13, P1: General, Tyres, Suspension tabs).
//
// Engine-neutral. A plain struct plus one builder function; the Godot binding (RgSimulation.get_telemetry) forwards the
// struct and the scene (game/scripts/telemetry_overlay.gd) only draws it. Nothing here is physics: every value is copied
// from the published FrameSnapshot (the tick the sim thread already captured) or from the static vehicle description. The
// only arithmetic is unit and frame bookkeeping: |v| for a speed from a velocity vector, wheel omega * the wheel's radius
// for the rim speed, travel / the wheel's travel range for a share, the wind-relative velocity along the car's forward axis.
//
// Rule: a field the car or the physics does not provide is ABSENT (Opt::present false) and the overlay hides it; a value
// is never made up. Fields physics_sim does not publish today (so P1 hides them everywhere) are listed in
// telemetry_missing_fields() so the report and the overlay's own docs name them.
//
// Built only on demand (the overlay asks once per rendered frame while it is visible); with the overlay off nothing runs.
#pragma once

#include "rg/session.h"

#include "ps/io/surface_table.h"
#include "ps/vehicle/vehicle_desc.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace rg {

// A value that may be absent.
struct TelemetryValue {
    bool present = false;
    double value = 0.0;
    void set(double v) { present = true; value = v; }
};

enum class TelemetryTab : int { General = 0, Tyres = 1, Suspension = 2, Engine = 3 };
inline constexpr int kTelemetryTabCount = 4;

// A number for display: `decimals` places (clamped to 0..6), never "-0" / "-0.0" (a value that rounds to zero prints as
// zero without a sign, also with `plus`), "+" for positive values when `plus`, "-" for a non-finite value.
[[nodiscard]] std::string telemetry_format_number(double value, int decimals, bool plus = false);

[[nodiscard]] const char* telemetry_tab_name(int tab);
// The tab `delta` steps from `tab`, wrapping both ways. An out-of-range `tab` counts as the first.
[[nodiscard]] int telemetry_step_tab(int tab, int delta);
[[nodiscard]] int telemetry_clamp_tab(int tab);

// What a driver-assist row shows: not fitted (the row is hidden), fitted and off, on, on and intervening right now.
enum class TelemetryAssistState : int { NotFitted = 0, Off = 1, On = 2, Intervening = 3 };

struct TelemetryAssist {
    std::string id;    // "tc", "abs", "esc", ...
    std::string label;
    TelemetryAssistState state = TelemetryAssistState::NotFitted;
};

struct TelemetryWheel {
    std::string name;
    // Tyres
    TelemetryValue rim_speed_mps;     // wheel omega * the wheel's radius
    TelemetryValue ground_speed_mps;  // the contact patch's speed along the rolling direction (physics: vx_contact)
    TelemetryValue slip_ratio;
    TelemetryValue slip_angle_deg;
    TelemetryValue load_n;
    TelemetryValue grip_factor;       // the surface-condition grip multiplier applied to this wheel (1 = dry class level)
    TelemetryValue brake_torque_nm;   // pad torque actually applied after ABS / ESC / regen blend
    // Tyre wear (RACE-14): present only for a wheel with a wear model (physics: TyreSnapshot::valid), straight copies.
    TelemetryValue tread_mm;          // the worst zone when the tyre has tread zones
    // Tread zones (physics: TyreSnapshot::surface_zone_count == 3): inner / middle / outer relative to the car. Present
    // only then; with one zone only tread_mm / surface_c exist.
    TelemetryValue tread_mean_mm;
    TelemetryValue zone_tread_mm[3];
    TelemetryValue surface_zone_c[3];
    TelemetryValue wear_rate_real_mm_h, wear_rate_applied_mm_h, wear_rate_visual_mm_h;
    TelemetryValue wear_multiplier;   // the World's game multiplier (VehicleSnapshot::tyre_wear_scale)
    TelemetryValue live_multiplier;   // this tyre's live multiplier (TyreSnapshot::live_multiplier)
    TelemetryValue visual_scale;      // the World's visual scale (VehicleSnapshot::tyre_visual_scale)
    TelemetryValue slip_speed_mps;
    TelemetryValue slip_power_w;      // tick mean of the contact patch's sliding power P_x + P_y (tyre smoke's input)
    TelemetryValue burst;             // 0 / 1
    TelemetryValue surface_c, bulk_c; // tread skin temperature, carcass temperature
    TelemetryValue pressure_kpa, cold_pressure_kpa; // hot (gauge) and cold (set) pressure
    std::string surface;              // "" = no surface under the wheel
    // Suspension
    TelemetryValue travel_m;
    TelemetryValue travel_share;      // travel / the wheel's travel range, 0 = full droop, 1 = full bump
    bool full_bump = false;           // travel == the wheel's travel_max (the suspension is at its end of travel)
    TelemetryValue steer_angle_deg;   // the wheel's own steer angle actually applied (after Ackermann and steering assist)
};

// What the builder needs besides the snapshot: constant for a vehicle, built once per vehicle.
struct TelemetryStatic {
    std::vector<double> wheel_radius_m;
    std::vector<double> wheel_travel_max_m;
    std::vector<std::string> surface_names; // index = ps::SurfaceId
};
[[nodiscard]] TelemetryStatic telemetry_static(const ps::vehicle::VehicleDesc& desc, const ps::io::SurfaceTable* surfaces);

// The driver's raw channel values (what the controls asked for before any assist acts), each in its channel's range.
struct TelemetryRawInputs {
    double steer = 0.0, throttle = 0.0, brake = 0.0, clutch = 0.0, handbrake = 0.0;
};

// One line of the Engine tab's energy ledger: cumulative joules since the vehicle was created (the overlay differences two
// samples for a power). `group` is one of fuel / engine / driveline / tyres / brakes / electric / output.
struct TelemetryLoss {
    std::string id, group, label;
    double energy_j = 0.0;
};

// The Engine tab (owner request 2026-12-09): where the energy goes, temperatures, wear. Straight copies of
// PowertrainEnergy / EngineThermalSnapshot / EngineSoundState; the only arithmetic is summing ledger terms of one
// group, a sign flip (the pumping and friction work are booked <= 0, shown as a loss) and K -> C.
struct TelemetryEngine {
    bool present = false;
    double sim_time_s = 0.0;
    std::vector<TelemetryLoss> ledger;
    TelemetryValue drag_power_w;          // aero drag force * airspeed (cars with aero only)
    TelemetryValue metal_c, thermostat_opening, fan_on, fan_power_w, radiator_heat_w, wall_heat_w, friction_heat_w, coolant_flow_l_min;
    TelemetryValue charge_c, exhaust_port_c, turbine_inlet_c, exhaust_wall_c; // turbo / compressor-fed engines only
    TelemetryValue wear_friction_scale, radiator_ua_scale, fan_flow_scale;    // thermal model's health factors
};

struct TelemetryModel {
    bool valid = false; // false: no vehicle snapshot to show

    // ---- General: speeds
    TelemetryValue speedo_mps;   // the car's own speedometer (gearbox-output derived)
    TelemetryValue gps_mps;      // true ground speed, |chassis velocity|
    TelemetryValue airspeed_mps; // wind-relative speed along the car (physics' body airspeed where the car has aero)
    TelemetryValue accel_long_g, accel_lat_g; // car-frame acceleration in g (physics: VehicleSnapshot::chassis)

    // ---- General: inputs, raw (the channels) next to what the car applies
    TelemetryRawInputs raw;
    TelemetryValue throttle_command; // the throttle stage's command after pedal curve / drive mode / hand lever
    TelemetryValue engine_load;      // the post-limiter, post-assist combustion fraction actually fired (theta_c)
    TelemetryValue clutch_engaged;   // effective clutch engagement (min of pedal and auto clutch)
    std::vector<TelemetryAssist> assists; // only fitted assists

    // ---- General: powertrain
    TelemetryValue rpm;
    TelemetryValue gear;
    TelemetryValue crank_power_w;         // tick mean of the ledger, low-passed (rg/drive_power.h)
    TelemetryValue crank_power_instant_w; // the physics value: last substep clutch power (spikes in shifts)
    TelemetryValue crank_torque_nm;
    TelemetryValue boost_bar;
    TelemetryValue fuel_flow_g_s;
    TelemetryValue fuel_kg;
    TelemetryValue motor_rpm, motor_torque_nm, electric_power_w, battery_soc; // electric cars
    bool has_drive_mode = false;
    std::string drive_mode;          // "" without a drive_modes part
    TelemetryValue coolant_c, oil_c; // only a car with a thermal model

    // ---- Tyres and Suspension
    std::vector<TelemetryWheel> wheels;

    // ---- Engine tab
    TelemetryEngine engine;
};

[[nodiscard]] TelemetryModel build_telemetry(const FrameSnapshot& snapshot, const TelemetryStatic& vehicle,
                                             const TelemetryRawInputs& raw);

// Fields the overlay would like but physics_sim's published snapshot does not carry (P1 hides them, nothing derives them).
[[nodiscard]] const std::vector<std::string>& telemetry_missing_fields();

} // namespace rg
