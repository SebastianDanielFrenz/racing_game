// telemetry_model.cpp - rg/telemetry_model.h: copies the published snapshot into the overlay's model. No physics here.
#include "rg/telemetry_model.h"

#include "rg/assist_info.h"

#include <cmath>
#include <cstdio>

namespace rg {

namespace {

constexpr double kRadToDeg = 57.29577951308232;

struct AssistRow {
    const char* id;
    const char* label;
    int bit;
};
// assist_fitted_bits / assist_active_bits layout (physics_sim powertrain_state.h).
constexpr AssistRow kAssistRows[] = {
    {"tc", "TC", 3}, {"abs", "ABS", 8}, {"esc", "ESC", 9}, {"lc", "LC", 4}, {"aero", "Aero", 6},
    {"auto_clutch", "Auto clutch", 0}, {"auto_blip", "Auto blip", 1}, {"auto_shift", "Auto shift", 2},
    {"anti_lag", "Anti-lag", 5}, {"epb", "EPB", 7},
};

bool intervening(const ps::drivetrain::PowertrainSnapshot& p, int bit) {
    switch (bit) {
        case 3: return p.traction_control_intervening;
        case 8: return p.abs_active;
        case 9: return p.esc_active;
        case 4: return p.launch_control_active;
        case 6: return p.aero_control_active;
        case 7: return p.epb_state != 0;
        default: return false;
    }
}

} // namespace

std::string telemetry_format_number(double value, int decimals, bool plus) {
    if (!std::isfinite(value)) return "-";
    decimals = decimals < 0 ? 0 : (decimals > 6 ? 6 : decimals);
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.*f", decimals, value);
    std::string text = buf;
    const bool zero = text.find_first_of("123456789") == std::string::npos;
    if (zero) {
        if (!text.empty() && text[0] == '-') text.erase(0, 1);
    } else if (plus && value > 0.0) {
        text.insert(0, "+");
    }
    return text;
}

const char* telemetry_tab_name(int tab) {
    switch (tab) {
        case 0: return "General";
        case 1: return "Tyres";
        case 2: return "Suspension";
        case 3: return "Engine";
        default: return "?";
    }
}

int telemetry_clamp_tab(int tab) { return (tab >= 0 && tab < kTelemetryTabCount) ? tab : 0; }

int telemetry_step_tab(int tab, int delta) {
    tab = telemetry_clamp_tab(tab);
    const int n = kTelemetryTabCount;
    return (((tab + delta) % n) + n) % n;
}

TelemetryStatic telemetry_static(const ps::vehicle::VehicleDesc& desc, const ps::io::SurfaceTable* surfaces) {
    TelemetryStatic s;
    for (const ps::vehicle::WheelDesc& w : desc.wheels) {
        s.wheel_radius_m.push_back(static_cast<double>(w.wheel_radius));
        s.wheel_travel_max_m.push_back(static_cast<double>(w.suspension.travel_max));
    }
    if (surfaces != nullptr) s.surface_names = surfaces->names();
    return s;
}

const std::vector<std::string>& telemetry_missing_fields() {
    static const std::vector<std::string> fields = {
        "tyre temperature, wear and the live wear multiplier (P2, tyre wear is not in physics yet)",
    };
    return fields;
}

namespace {

void add_loss(TelemetryEngine& e, const char* id, const char* group, const char* label, double energy_j) {
    e.ledger.push_back({id, group, label, energy_j});
}

constexpr double kKelvin = 273.15;

void build_engine_tab(const FrameSnapshot& snap, TelemetryEngine& e) {
    const ps::drivetrain::PowertrainSnapshot& p = snap.powertrain;
    const ps::drivetrain::PowertrainEnergy& L = snap.energy;
    const bool has_engine = !p.engines.empty();
    e.present = has_engine || p.electric_fitted;
    if (!e.present) return;
    e.sim_time_s = snap.sim_time;
    if (L.fuel_energy_in > 0.0 || p.fuel_mass_kg > 0.0) { // fuel model + tank: the rows exist before the first burn
        add_loss(e, "fuel_in", "fuel", "Fuel in", L.fuel_energy_in);
        add_loss(e, "indicated", "fuel", "Indicated", L.indicated_work);
        add_loss(e, "heat", "fuel", "Heat", L.engine_heat);
    }
    if (has_engine) {
        add_loss(e, "pumping", "engine", "Pumping", -L.pumping_work);
        add_loss(e, "friction", "engine", "Friction", -L.friction_work + L.engine_friction_loss);
        add_loss(e, "engine_out", "output", "Engine out", L.engine_out);
        add_loss(e, "clutch", "driveline", "Clutch", L.clutch_loss + L.synchro_loss + L.engagement_loss);
        add_loss(e, "gearbox", "driveline", "Gearbox", L.gear_loss);
        add_loss(e, "diff", "driveline", "Diff", L.diff_loss + L.awd_clutch_loss);
        if (L.converter_loss != 0.0) add_loss(e, "converter", "driveline", "Converter", L.converter_loss);
        if (L.pto_clutch_loss != 0.0) add_loss(e, "pto", "driveline", "PTO", L.pto_clutch_loss);
        if (L.shaft_damping_loss != 0.0) add_loss(e, "shaft", "driveline", "Shaft damp", L.shaft_damping_loss);
        add_loss(e, "solver", "driveline", "Numerical", L.integrator_loss);
    }
    if (p.electric_fitted) {
        add_loss(e, "motor_out", "electric", "Motor out", L.electric_out);
        add_loss(e, "electric_loss", "electric", "Motor loss", L.electric_loss);
        add_loss(e, "battery", "electric", "Battery draw", L.battery_draw);
        if (L.fuel_cell_loss != 0.0) add_loss(e, "fuel_cell", "electric", "Cell loss", L.fuel_cell_loss);
    }
    add_loss(e, "tyre", "tyres", "Tyre slip", L.tyre_loss);
    add_loss(e, "brake", "brakes", "Brakes", L.brake_loss);
    add_loss(e, "wheel_out", "output", "Wheel work", L.wheel_out);
    if (snap.aero.enabled) e.drag_power_w.set(snap.aero.drag_n * snap.aero.airspeed_m_s);
    if (p.thermal.has_thermal) {
        const ps::drivetrain::EngineThermalSnapshot& t = p.thermal;
        e.metal_c.set(t.metal_c);
        e.thermostat_opening.set(t.thermostat_opening);
        e.fan_on.set(t.fan_on ? 1.0 : 0.0);
        e.fan_power_w.set(t.fan_power_w);
        e.radiator_heat_w.set(t.radiator_heat_w);
        e.wall_heat_w.set(t.wall_heat_w);
        e.friction_heat_w.set(t.friction_heat_w);
        if (t.coolant_flow_l_min > 0.0) e.coolant_flow_l_min.set(t.coolant_flow_l_min);
        e.wear_friction_scale.set(t.wear_friction_scale);
        e.radiator_ua_scale.set(t.radiator_ua_scale);
        e.fan_flow_scale.set(t.fan_flow_scale);
    }
    if (has_engine) {
        const ps::drivetrain::EngineSoundState& s = p.engines.front();
        if (s.t_charge_k > 0.0) e.charge_c.set(s.t_charge_k - kKelvin);
        if (s.turbine_inlet_k > 0.0) {
            e.turbine_inlet_c.set(s.turbine_inlet_k - kKelvin);
            e.exhaust_port_c.set(s.exhaust_port_k - kKelvin);
            e.exhaust_wall_c.set(s.exhaust_wall_k - kKelvin);
        }
    }
}

} // namespace

TelemetryModel build_telemetry(const FrameSnapshot& snap, const TelemetryStatic& vehicle, const TelemetryRawInputs& raw) {
    TelemetryModel m;
    m.valid = true;
    m.raw = raw;
    const ps::drivetrain::PowertrainSnapshot& p = snap.powertrain;
    const bool has_engine = !p.engines.empty();

    // ---- speeds
    m.speedo_mps.set(p.speedo_mps);
    m.gps_mps.set(snap.chassis_motion.linear.length());
    m.accel_long_g.set(snap.chassis.accel_long_g);
    m.accel_lat_g.set(snap.chassis.accel_lat_g);
    if (snap.aero.enabled) {
        m.airspeed_mps.set(snap.aero.airspeed_m_s);
    } else {
        const ps::Vec3 rel = snap.chassis_motion.linear - snap.aero.environment.wind_world_m_s;
        const ps::Vec3 forward = snap.chassis_pose.orientation.rotate(ps::Vec3::unit_x());
        m.airspeed_mps.set(ps::dot(rel, forward));
    }

    // ---- engine and drive train
    if (has_engine) {
        const ps::drivetrain::EngineSoundState& e = p.engines.front();
        m.throttle_command.set(e.throttle_command);
        m.engine_load.set(e.load);
        m.rpm.set(p.engine_rpm);
        m.crank_power_w.set(p.drive_power_w);
        m.crank_power_instant_w.set(snap.drive_power_instant_w);
        m.crank_torque_nm.set(p.crank_torque_nm);
        if (e.compressor_pressure_ratio > 0.0) m.boost_bar.set(e.boost_bar);
        if (e.fuel_flow_g_s > 0.0 || p.fuel_mass_kg > 0.0) m.fuel_flow_g_s.set(e.fuel_flow_g_s);
        m.clutch_engaged.set(p.clutch_engagement);
    }
    if (p.fuel_mass_kg > 0.0) m.fuel_kg.set(p.fuel_mass_kg);
    if (has_engine) m.gear.set(static_cast<double>(p.gear));
    if (p.electric_fitted) {
        m.motor_rpm.set(p.motor_rpm);
        m.motor_torque_nm.set(p.motor_torque_nm);
        m.electric_power_w.set(p.electric_power_w);
        m.battery_soc.set(p.battery_soc);
    }
    if (p.drive_modes_available_bits != 0) {
        m.has_drive_mode = true;
        m.drive_mode = drive_mode_name(static_cast<int>(p.drive_mode_effective));
    }
    if (p.thermal.has_thermal) {
        m.coolant_c.set(p.thermal.coolant_c);
        m.oil_c.set(p.thermal.oil_c);
    }

    // ---- assists: only the fitted ones
    for (const AssistRow& row : kAssistRows) {
        const std::uint32_t mask = 1u << row.bit;
        if ((p.assist_fitted_bits & mask) == 0) continue;
        TelemetryAssist a;
        a.id = row.id;
        a.label = row.label;
        const bool on = (p.assist_active_bits & mask) != 0;
        a.state = !on ? TelemetryAssistState::Off
                      : (intervening(p, row.bit) ? TelemetryAssistState::Intervening : TelemetryAssistState::On);
        m.assists.push_back(std::move(a));
    }

    // ---- wheels
    for (std::size_t i = 0; i < snap.wheels.size(); ++i) {
        const WheelSnapshot& w = snap.wheels[i];
        TelemetryWheel t;
        t.name = w.name;
        if (i < vehicle.wheel_radius_m.size()) t.rim_speed_mps.set(w.telemetry.omega * vehicle.wheel_radius_m[i]);
        t.ground_speed_mps.set(w.telemetry.vx_contact);
        t.slip_ratio.set(w.state.slip_ratio);
        t.slip_angle_deg.set(w.state.slip_angle * kRadToDeg);
        t.load_n.set(w.state.load);
        t.grip_factor.set(w.state.grip_factor);
        t.brake_torque_nm.set(w.state.brake_torque);
        t.steer_angle_deg.set(w.state.steer_angle * kRadToDeg);
        if (i < snap.tyres.size() && snap.tyres[i].valid) {
            const ps::vehicle::TyreSnapshot& ty = snap.tyres[i];
            t.tread_mm.set(ty.tread_mm);
            if (ty.surface_zone_count == 3) {
                t.tread_mean_mm.set(ty.tread_mean_mm);
                for (int z = 0; z < 3; ++z) {
                    t.zone_tread_mm[z].set(ty.zone_tread_mm[z]);
                    t.surface_zone_c[z].set(ty.surface_zone_c[z]);
                }
            }
            t.wear_rate_real_mm_h.set(ty.wear_rate_real_mm_h);
            t.wear_rate_applied_mm_h.set(ty.wear_rate_applied_mm_h);
            t.wear_rate_visual_mm_h.set(ty.wear_rate_visual_mm_h);
            t.wear_multiplier.set(snap.tyre_wear_scale);
            t.live_multiplier.set(ty.live_multiplier);
            t.visual_scale.set(snap.tyre_visual_scale);
            t.slip_speed_mps.set(ty.slip_speed_mps);
            t.slip_power_w.set(ty.slip_power_w);
            t.burst.set(ty.burst ? 1.0 : 0.0);
            t.surface_c.set(ty.surface_c);
            t.bulk_c.set(ty.bulk_c);
            t.pressure_kpa.set(ty.pressure_kpa);
            t.cold_pressure_kpa.set(ty.cold_pressure_kpa);
        }
        t.full_bump = i < vehicle.wheel_travel_max_m.size() && vehicle.wheel_travel_max_m[i] > 0.0 &&
                      w.state.suspension_travel >= vehicle.wheel_travel_max_m[i];
        if (w.state.surface != ps::kInvalidSurfaceId && static_cast<std::size_t>(w.state.surface) < vehicle.surface_names.size())
            t.surface = vehicle.surface_names[w.state.surface];
        t.travel_m.set(w.state.suspension_travel);
        if (i < vehicle.wheel_travel_max_m.size() && vehicle.wheel_travel_max_m[i] > 0.0)
            t.travel_share.set(w.state.suspension_travel / vehicle.wheel_travel_max_m[i]);
        m.wheels.push_back(std::move(t));
    }
    build_engine_tab(snap, m.engine);
    return m;
}

} // namespace rg
