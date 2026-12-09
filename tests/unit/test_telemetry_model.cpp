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

TEST_CASE("telemetry model: tyre wear rows are copied per wheel, and absent without a wear model", "[telemetry]") {
    rg::FrameSnapshot f = make_full();
    // No tyre rows at all (wear off): every wear field is absent, nothing zero-filled.
    rg::TelemetryModel off = rg::build_telemetry(f, make_static(), {});
    REQUIRE(off.wheels.size() == 2);
    CHECK_FALSE(off.wheels[0].tread_mm.present);
    CHECK_FALSE(off.wheels[0].surface_c.present);
    CHECK_FALSE(off.wheels[0].pressure_kpa.present);
    CHECK_FALSE(off.wheels[0].wear_multiplier.present);

    f.tyre_wear_scale = 20.0;
    f.tyre_visual_scale = 1.5;
    f.tyres.resize(2);
    ps::vehicle::TyreSnapshot& a = f.tyres[0];
    a.valid = true;
    a.tread_mm = 6.5;
    a.wear_rate_real_mm_h = 0.2;
    a.wear_rate_applied_mm_h = 4.4;
    a.wear_rate_visual_mm_h = 0.3;
    a.live_multiplier = 22.0;
    a.slip_speed_mps = 1.25;
    a.burst = false;
    a.surface_c = 88.0;
    a.bulk_c = 61.0;
    a.pressure_kpa = 245.0;
    a.cold_pressure_kpa = 220.0;
    f.tyres[1].valid = false; // the second wheel has no wear model
    const rg::TelemetryModel m = rg::build_telemetry(f, make_static(), {});
    const rg::TelemetryWheel& w = m.wheels[0];
    CHECK(w.tread_mm.value == Approx(6.5));
    CHECK(w.wear_rate_real_mm_h.value == Approx(0.2));
    CHECK(w.wear_rate_applied_mm_h.value == Approx(4.4));
    CHECK(w.wear_rate_visual_mm_h.value == Approx(0.3));
    CHECK(w.wear_multiplier.value == Approx(20.0));
    CHECK(w.live_multiplier.value == Approx(22.0));
    CHECK(w.visual_scale.value == Approx(1.5));
    CHECK(w.slip_speed_mps.value == Approx(1.25));
    REQUIRE(w.burst.present);
    CHECK(w.burst.value == Approx(0.0));
    CHECK(w.surface_c.value == Approx(88.0));
    CHECK(w.bulk_c.value == Approx(61.0));
    CHECK(w.pressure_kpa.value == Approx(245.0));
    CHECK(w.cold_pressure_kpa.value == Approx(220.0));
    CHECK_FALSE(m.wheels[1].tread_mm.present);  // a wheel without a wear model shows no tyre rows
    CHECK_FALSE(m.wheels[1].burst.present);
    f.tyres[0].burst = true;
    CHECK(rg::build_telemetry(f, make_static(), {}).wheels[0].burst.value == Approx(1.0));
}

TEST_CASE("telemetry model: tread zones appear only with three surface zones", "[telemetry]") {
    rg::FrameSnapshot f = make_full();
    f.tyres.resize(2);
    for (int i = 0; i < 2; ++i) {
        ps::vehicle::TyreSnapshot& t = f.tyres[i];
        t.valid = true;
        t.tread_mm = 6.5;
        t.tread_mean_mm = 7.1;
        t.surface_c = 80.0;
        t.surface_zone_c[0] = 70.0;
        t.surface_zone_c[1] = 80.0;
        t.surface_zone_c[2] = 90.0;
        t.zone_tread_mm[0] = 6.5;
        t.zone_tread_mm[1] = 7.2;
        t.zone_tread_mm[2] = 7.6;
    }
    f.tyres[0].surface_zone_count = 3;
    f.tyres[1].surface_zone_count = 1; // one zone: the single values only, the zone arrays are ignored
    const rg::TelemetryModel m = rg::build_telemetry(f, make_static(), {});
    const rg::TelemetryWheel& z = m.wheels[0];
    CHECK(z.tread_mm.value == Approx(6.5)); // the worst zone, a straight copy
    REQUIRE(z.tread_mean_mm.present);
    CHECK(z.tread_mean_mm.value == Approx(7.1));
    for (int i = 0; i < 3; ++i) {
        REQUIRE(z.zone_tread_mm[i].present);
        REQUIRE(z.surface_zone_c[i].present);
    }
    CHECK(z.zone_tread_mm[0].value == Approx(6.5));
    CHECK(z.zone_tread_mm[1].value == Approx(7.2));
    CHECK(z.zone_tread_mm[2].value == Approx(7.6));
    CHECK(z.surface_zone_c[0].value == Approx(70.0));
    CHECK(z.surface_zone_c[2].value == Approx(90.0));
    CHECK(z.surface_c.value == Approx(80.0));

    const rg::TelemetryWheel& one = m.wheels[1];
    CHECK(one.tread_mm.present);
    CHECK(one.surface_c.present);
    CHECK_FALSE(one.tread_mean_mm.present);
    for (int i = 0; i < 3; ++i) {
        CHECK_FALSE(one.zone_tread_mm[i].present);
        CHECK_FALSE(one.surface_zone_c[i].present);
    }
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

TEST_CASE("telemetry model: numbers never print as -0", "[telemetry]") {
    using rg::telemetry_format_number;
    CHECK(telemetry_format_number(-0.0, 0) == "0");
    CHECK(telemetry_format_number(-0.4, 0) == "0");        // rounds to zero: no sign
    CHECK(telemetry_format_number(-0.04, 1) == "0.0");
    CHECK(telemetry_format_number(-0.0004, 3) == "0.000");
    CHECK(telemetry_format_number(-0.06, 1) == "-0.1");    // a real negative keeps its sign
    CHECK(telemetry_format_number(-12.6, 0) == "-13");
    CHECK(telemetry_format_number(3.14159, 2) == "3.14");
    CHECK(telemetry_format_number(0.3, 1, true) == "+0.3");
    CHECK(telemetry_format_number(-0.3, 1, true) == "-0.3");
    CHECK(telemetry_format_number(-0.001, 1, true) == "0.0"); // zero carries no sign, also with plus
    CHECK(telemetry_format_number(0.0, 2, true) == "0.00");
    CHECK(telemetry_format_number(1.0, 99) == "1.000000");    // decimals clamp to 0..6
    CHECK(telemetry_format_number(1.6, -3) == "2");
    CHECK(telemetry_format_number(std::nan(""), 1) == "-");
    // The same value in every wheel unit the overlay prints (wheel speed km/h, slip ratio %, slip angle deg).
    CHECK(telemetry_format_number(-0.2 * 3.6, 0) == "-1");
    CHECK(telemetry_format_number(-0.1 * 3.6, 0) == "0");
    CHECK(telemetry_format_number(-0.0004 * 100.0, 1) == "0.0");
}

TEST_CASE("telemetry model: tab stepping wraps and bad values fall back", "[telemetry]") {
    CHECK(rg::telemetry_step_tab(0, 1) == 1);
    CHECK(rg::telemetry_step_tab(3, 1) == 0);
    CHECK(rg::telemetry_step_tab(0, -1) == 3);
    CHECK(std::string(rg::telemetry_tab_name(3)) == "Engine");
    CHECK(rg::telemetry_step_tab(7, 0) == 0);
    CHECK(rg::telemetry_clamp_tab(-3) == 0);
    CHECK(std::string(rg::telemetry_tab_name(1)) == "Tyres");
    CHECK_FALSE(rg::telemetry_missing_fields().empty());
}

TEST_CASE("telemetry model: Engine tab copies the ledger, thermal and turbo temperatures", "[telemetry]") {
    rg::FrameSnapshot snap;
    snap.sim_time = 12.5;
    snap.powertrain.engines.resize(1);
    snap.powertrain.engines[0].t_charge_k = 313.15;
    snap.powertrain.engines[0].turbine_inlet_k = 1073.15;
    snap.powertrain.engines[0].exhaust_port_k = 1173.15;
    snap.powertrain.engines[0].exhaust_wall_k = 873.15;
    snap.powertrain.thermal.has_thermal = true;
    snap.powertrain.thermal.metal_c = 95.0;
    snap.powertrain.thermal.wear_friction_scale = 1.25;
    snap.energy.fuel_energy_in = 100.0;
    snap.energy.indicated_work = 30.0;
    snap.energy.engine_heat = 70.0;
    snap.energy.pumping_work = -4.0;
    snap.energy.friction_work = -6.0;
    snap.energy.engine_friction_loss = 1.0;
    snap.energy.clutch_loss = 1.0;
    snap.energy.synchro_loss = 0.5;
    snap.energy.tyre_loss = 3.0;
    const rg::TelemetryModel m = rg::build_telemetry(snap, rg::TelemetryStatic{}, rg::TelemetryRawInputs{});
    REQUIRE(m.engine.present);
    auto find = [&](const char* id) {
        for (const rg::TelemetryLoss& l : m.engine.ledger) if (l.id == id) return l;
        FAIL("no ledger row " << id);
        return rg::TelemetryLoss{};
    };
    CHECK(find("fuel_in").energy_j == 100.0);
    CHECK(find("pumping").energy_j == 4.0);   // booked <= 0, shown as a loss
    CHECK(find("friction").energy_j == 7.0);  // -friction_work + the engine's own Coulomb row
    CHECK(find("clutch").energy_j == 1.5);    // clutch + synchro
    CHECK(find("tyre").group == "tyres");
    CHECK(m.engine.charge_c.present);
    CHECK(m.engine.charge_c.value == Catch::Approx(40.0));
    CHECK(m.engine.turbine_inlet_c.value == Catch::Approx(800.0));
    CHECK(m.engine.metal_c.value == 95.0);
    CHECK(m.engine.wear_friction_scale.value == 1.25);
    CHECK_FALSE(m.engine.drag_power_w.present);
    // no engine and no motor: no tab
    rg::FrameSnapshot bare;
    CHECK_FALSE(rg::build_telemetry(bare, rg::TelemetryStatic{}, rg::TelemetryRawInputs{}).engine.present);
    // a car without a fuel model has no fuel rows; without a turbo no turbo temperatures
    rg::FrameSnapshot plain;
    plain.powertrain.engines.resize(1);
    const rg::TelemetryModel p = rg::build_telemetry(plain, rg::TelemetryStatic{}, rg::TelemetryRawInputs{});
    for (const rg::TelemetryLoss& l : p.engine.ledger) CHECK(l.group != "fuel");
    CHECK_FALSE(p.engine.charge_c.present);
    CHECK_FALSE(p.engine.turbine_inlet_c.present);
}
