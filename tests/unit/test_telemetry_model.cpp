// test_telemetry_model.cpp - rg::build_telemetry (RACE-13 P1): the telemetry overlay's model is filled from a hand-built
// FrameSnapshot, field by field, and every field a car does not have is absent (the overlay hides it, nothing is made up).
#include "rg/telemetry_model.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <string>

using Catch::Approx;

namespace {

rg::TelemetryStatic make_static() {
    rg::TelemetryStatic s;
    s.wheel_radius_m = {0.30, 0.32};
    s.wheel_travel_max_m = {0.10, 0.20};
    s.surface_names = {"asphalt", "dirt", "grass"};
    return s;
}

rg::WheelSnapshot make_wheel(const char* name, double omega, double vx, double kappa, double alpha, double load, ps::SurfaceId surface,
                             double travel) {
    rg::WheelSnapshot w;
    w.name = name;
    w.telemetry.omega = omega;
    w.telemetry.vx_contact = vx;
    w.state.slip_ratio = kappa;
    w.state.slip_angle = alpha;
    w.state.load = load;
    w.state.surface = surface;
    w.state.suspension_travel = travel;
    return w;
}

// A turbo petrol car with a thermal model, a drive-modes part, TC (intervening), ABS (on) and ESC (fitted, off).
rg::FrameSnapshot make_full() {
    rg::FrameSnapshot f;
    f.chassis_motion.linear = {30.0, 40.0, 0.0}; // |v| = 50
    ps::drivetrain::PowertrainSnapshot& p = f.powertrain;
    p.speedo_mps = 48.5;
    p.engine_rpm = 5400.0;
    p.gear = 3;
    p.drive_power_w = 123000.0;
    p.crank_torque_nm = 310.0;
    f.chassis.accel_long_g = 0.85;
    f.chassis.accel_lat_g = -1.1;
    p.clutch_engagement = 0.75;
    p.fuel_mass_kg = 31.0;
    ps::drivetrain::EngineSoundState e;
    e.throttle_command = 0.8;
    e.load = 0.6;
    e.compressor_pressure_ratio = 1.4;
    e.boost_bar = 0.9;
    e.fuel_flow_g_s = 12.5;
    p.engines.push_back(e);
    p.drive_modes_available_bits = 0b110;
    p.drive_mode_effective = 2;
    p.thermal.has_thermal = true;
    p.thermal.coolant_c = 91.0;
    p.thermal.oil_c = 104.0;
    p.assist_fitted_bits = (1u << 3) | (1u << 8) | (1u << 9);
    p.assist_active_bits = (1u << 3) | (1u << 8);
    p.traction_control_intervening = true;
    p.abs_active = false;
    f.wheels.push_back(make_wheel("FL", 100.0, 29.0, 0.05, 0.1, 4000.0, 1, 0.05));
    f.wheels.push_back(make_wheel("FR", 90.0, 30.0, -0.02, -0.05, 3500.0, 0, 0.20));
    f.wheels[0].state.grip_factor = 0.62;
    f.wheels[0].state.brake_torque = 1250.0;
    f.wheels[0].state.steer_angle = 0.1;
    f.wheels[1].state.grip_factor = 0.87;
    f.wheels[1].state.brake_torque = 980.0;
    f.wheels[1].state.steer_angle = -0.05;
    f.wheels[1].state.bump_stop = true; // the physics flag; the model derives "full bump" from travel == travel_max
    return f;
}

} // namespace

TEST_CASE("telemetry model: every General field of a full car is copied", "[telemetry]") {
    const rg::FrameSnapshot f = make_full();
    rg::TelemetryRawInputs raw;
    raw.throttle = 1.0; raw.brake = 0.1; raw.clutch = 0.25; raw.handbrake = 0.5; raw.steer = -0.3;
    const rg::TelemetryModel m = rg::build_telemetry(f, make_static(), raw);
    REQUIRE(m.valid);
    CHECK(m.speedo_mps.present);       CHECK(m.speedo_mps.value == Approx(48.5));
    CHECK(m.gps_mps.present);          CHECK(m.gps_mps.value == Approx(50.0));
    CHECK(m.raw.throttle == Approx(1.0));
    CHECK(m.raw.brake == Approx(0.1));
    CHECK(m.raw.clutch == Approx(0.25));
    CHECK(m.raw.handbrake == Approx(0.5));
    CHECK(m.raw.steer == Approx(-0.3));
    CHECK(m.throttle_command.present); CHECK(m.throttle_command.value == Approx(0.8));
    CHECK(m.engine_load.present);      CHECK(m.engine_load.value == Approx(0.6));
    CHECK(m.clutch_engaged.present);   CHECK(m.clutch_engaged.value == Approx(0.75));
    CHECK(m.rpm.present);              CHECK(m.rpm.value == Approx(5400.0));
    CHECK(m.gear.present);             CHECK(m.gear.value == Approx(3.0));
    CHECK(m.crank_power_w.present);    CHECK(m.crank_power_w.value == Approx(123000.0));
    CHECK(m.crank_torque_nm.present);  CHECK(m.crank_torque_nm.value == Approx(310.0));
    CHECK(m.accel_long_g.present);     CHECK(m.accel_long_g.value == Approx(0.85));
    CHECK(m.accel_lat_g.present);      CHECK(m.accel_lat_g.value == Approx(-1.1));
    CHECK(m.boost_bar.present);        CHECK(m.boost_bar.value == Approx(0.9));
    CHECK(m.fuel_flow_g_s.present);    CHECK(m.fuel_flow_g_s.value == Approx(12.5));
    CHECK(m.fuel_kg.present);          CHECK(m.fuel_kg.value == Approx(31.0));
    CHECK(m.has_drive_mode);           CHECK(m.drive_mode == "SPORT");
    CHECK(m.coolant_c.present);        CHECK(m.coolant_c.value == Approx(91.0));
    CHECK(m.oil_c.present);            CHECK(m.oil_c.value == Approx(104.0));
    CHECK_FALSE(m.motor_rpm.present);
    CHECK_FALSE(m.battery_soc.present);
    // Assists: only the three fitted ones, in table order (TC, ABS, ESC).
    REQUIRE(m.assists.size() == 3);
    CHECK(m.assists[0].id == "tc");  CHECK(m.assists[0].state == rg::TelemetryAssistState::Intervening);
    CHECK(m.assists[1].id == "abs"); CHECK(m.assists[1].state == rg::TelemetryAssistState::On);
    CHECK(m.assists[2].id == "esc"); CHECK(m.assists[2].state == rg::TelemetryAssistState::Off);
}

TEST_CASE("telemetry model: airspeed is physics' body airspeed with aero, else the wind-relative speed along the car", "[telemetry]") {
    rg::FrameSnapshot f = make_full();
    f.aero.enabled = true;
    f.aero.airspeed_m_s = 61.0;
    CHECK(rg::build_telemetry(f, make_static(), {}).airspeed_mps.value == Approx(61.0));
    f.aero.enabled = false;
    f.chassis_motion.linear = {30.0, 0.0, 0.0};
    f.aero.environment.wind_world_m_s = {-5.0, 7.0, 0.0}; // 5 m/s of headwind, 7 m/s across
    const rg::TelemetryModel m = rg::build_telemetry(f, make_static(), {});
    REQUIRE(m.airspeed_mps.present);
    CHECK(m.airspeed_mps.value == Approx(35.0)); // along the car: the crosswind does not add
}

TEST_CASE("telemetry model: Tyres and Suspension rows per wheel", "[telemetry]") {
    const rg::TelemetryModel m = rg::build_telemetry(make_full(), make_static(), {});
    REQUIRE(m.wheels.size() == 2);
    const rg::TelemetryWheel& fl = m.wheels[0];
    CHECK(fl.name == "FL");
    CHECK(fl.rim_speed_mps.value == Approx(100.0 * 0.30));
    CHECK(fl.ground_speed_mps.value == Approx(29.0));
    CHECK(fl.slip_ratio.value == Approx(0.05));
    CHECK(fl.slip_angle_deg.value == Approx(0.1 * 57.29577951308232));
    CHECK(fl.load_n.value == Approx(4000.0));
    CHECK(fl.surface == "dirt");
    CHECK(fl.travel_m.value == Approx(0.05));
    CHECK(fl.travel_share.value == Approx(0.5));
    CHECK(fl.grip_factor.present);        CHECK(fl.grip_factor.value == Approx(0.62));
    CHECK(fl.brake_torque_nm.present);    CHECK(fl.brake_torque_nm.value == Approx(1250.0));
    CHECK(fl.steer_angle_deg.present);    CHECK(fl.steer_angle_deg.value == Approx(0.1 * 57.29577951308232));
    CHECK_FALSE(fl.full_bump);
    const rg::TelemetryWheel& fr = m.wheels[1];
    CHECK(fr.rim_speed_mps.value == Approx(90.0 * 0.32));
    CHECK(fr.surface == "asphalt");
    CHECK(fr.travel_share.value == Approx(1.0)); // 0.20 of a 0.20 range
    CHECK(fr.full_bump);                         // travel == travel_max
    CHECK(fr.grip_factor.value == Approx(0.87)); // per wheel, not wheel 0's
    CHECK(fr.brake_torque_nm.value == Approx(980.0));
    CHECK(fr.steer_angle_deg.value == Approx(-0.05 * 57.29577951308232));
}

TEST_CASE("telemetry model: a field the car does not have is absent", "[telemetry]") {
    // A bare snapshot: no engine, no thermal model, no assists, no drive modes, no weather, no wheels.
    const rg::FrameSnapshot bare;
    const rg::TelemetryModel m = rg::build_telemetry(bare, rg::TelemetryStatic{}, {});
    CHECK(m.speedo_mps.present);  // a speedometer and the ground speed exist for every car
    CHECK(m.gps_mps.present);
    CHECK_FALSE(m.rpm.present);
    CHECK_FALSE(m.crank_power_w.present);
    CHECK_FALSE(m.crank_torque_nm.present); // no engine, no crank torque
    CHECK(m.accel_long_g.present);          // every car has a chassis
    CHECK_FALSE(m.throttle_command.present);
    CHECK_FALSE(m.engine_load.present);
    CHECK_FALSE(m.clutch_engaged.present);
    CHECK_FALSE(m.boost_bar.present);
    CHECK_FALSE(m.fuel_flow_g_s.present);
    CHECK_FALSE(m.fuel_kg.present);
    CHECK_FALSE(m.coolant_c.present);
    CHECK_FALSE(m.oil_c.present);
    CHECK_FALSE(m.has_drive_mode);
    CHECK(m.assists.empty());
    CHECK(m.wheels.empty());

    // A naturally aspirated car: an engine without a turbo has no boost; no fuel model and no tank has no fuel flow.
    rg::FrameSnapshot na;
    na.powertrain.engines.push_back({});
    const rg::TelemetryModel n = rg::build_telemetry(na, rg::TelemetryStatic{}, {});
    CHECK(n.rpm.present);
    CHECK(n.clutch_engaged.present);
    CHECK_FALSE(n.boost_bar.present);
    CHECK_FALSE(n.fuel_flow_g_s.present);
    CHECK_FALSE(n.coolant_c.present);

    // A pure EV: motor numbers, no engine fields, no gear.
    rg::FrameSnapshot ev;
    ev.powertrain.electric_fitted = true;
    ev.powertrain.motor_rpm = 7000.0;
    ev.powertrain.motor_torque_nm = 250.0;
    ev.powertrain.electric_power_w = 90000.0;
    ev.powertrain.battery_soc = 0.8;
    const rg::TelemetryModel e = rg::build_telemetry(ev, rg::TelemetryStatic{}, {});
    CHECK(e.motor_rpm.present);       CHECK(e.motor_rpm.value == Approx(7000.0));
    CHECK(e.motor_torque_nm.present); CHECK(e.motor_torque_nm.value == Approx(250.0));
    CHECK(e.electric_power_w.present);
    CHECK(e.battery_soc.value == Approx(0.8));
    CHECK_FALSE(e.rpm.present);
    CHECK_FALSE(e.gear.present);
    CHECK_FALSE(e.clutch_engaged.present);

    // A wheel without a known radius / travel range or surface name: those cells are absent, never zero-filled.
    rg::FrameSnapshot w;
    w.wheels.push_back(make_wheel("RL", 50.0, 10.0, 0, 0, 1000.0, ps::kInvalidSurfaceId, 0.01));
    const rg::TelemetryModel wm = rg::build_telemetry(w, rg::TelemetryStatic{}, {});
    REQUIRE(wm.wheels.size() == 1);
    CHECK_FALSE(wm.wheels[0].rim_speed_mps.present);
    CHECK_FALSE(wm.wheels[0].travel_share.present);
    CHECK_FALSE(wm.wheels[0].full_bump); // unknown travel range: never reported as full bump
    CHECK(wm.wheels[0].surface.empty());
    CHECK(wm.wheels[0].load_n.present);
}

TEST_CASE("telemetry model: tab stepping wraps and bad values fall back", "[telemetry]") {
    CHECK(rg::telemetry_step_tab(0, 1) == 1);
    CHECK(rg::telemetry_step_tab(2, 1) == 0);
    CHECK(rg::telemetry_step_tab(0, -1) == 2);
    CHECK(rg::telemetry_step_tab(7, 0) == 0);
    CHECK(rg::telemetry_clamp_tab(-3) == 0);
    CHECK(std::string(rg::telemetry_tab_name(1)) == "Tyres");
    CHECK_FALSE(rg::telemetry_missing_fields().empty());
}
