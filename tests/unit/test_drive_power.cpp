// test_drive_power.cpp - the HUD drive power is the tick mean of the energy ledger, low-passed (rg/drive_power.h; GAME-2 snow-power
// investigation 2026-12-11: physics_sim's drive_power_w is the last substep's clutch torque x engine omega and read 410-450 kW in
// DCT shifts at ~115 kW of wheel work). Pure filter cases plus a real Session with the 7-speed DCT: no spike in the HUD value,
// the instant value keeps it, and a steady 170 km/h reads the ledger mean to within 5 kW.
//
// Recorded sabotage (2026-12-11): in Session::capture_frame_snapshot skip the drive_power_w override -> "hud power" fails twice (HUD vs the
// reference filter deviates 356 kW; steady: HUD 61.2 kW vs ledger 71.4 kW). Measured with the fix: instant - tick mean up to 763 kW, HUD
// deviation 0.00 kW, steady 169.6 km/h HUD 70.7 vs ledger 71.4 kW. The EV term is covered by the pure case "electric term is added".
#include "rg/drive_power.h"
#include "rg/driver_actions.h"
#include "rg/engine_store.h"
#include "rg/gearbox_catalog.h"
#include "rg/session.h"
#include "rg/vehicle_catalog.h"
#include "rg/vehicle_load.h"
#include "rg/vehicle_setup.h"

#include "ps/world/world.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

using Catch::Approx;
namespace fs = std::filesystem;

TEST_CASE("drive power filter: a constant power reads back exactly and the mean ignores a spike in the last substep", "[hud_power][telemetry]") {
    rg::DrivePowerFilter f(0.25);
    double e = 0.0, t = 0.0;
    f.update(e, 0.0, t); // baseline
    for (int i = 0; i < 480; ++i) { e += 100000.0 / 240.0; t += 1.0 / 240.0; f.update(e, 0.0, t); }
    CHECK(f.mean_w() == Approx(100000.0));
    CHECK(f.filtered_w() == Approx(100000.0).epsilon(1e-3)); // 2 s = 8 time constants
    // A tick whose ENERGY is 4x the steady one (a 400 kW tick mean) lifts the 0.25 s filter by only 1 - exp(-1/60) of the step.
    e += 400000.0 / 240.0; t += 1.0 / 240.0; f.update(e, 0.0, t);
    CHECK(f.mean_w() == Approx(400000.0));
    CHECK(f.filtered_w() < 106000.0);
}

TEST_CASE("drive power filter: the electric term is added, tau 0 is the tick mean, the same time is ignored", "[hud_power][telemetry]") {
    rg::DrivePowerFilter f(0.0);
    f.update(0.0, 0.0, 0.0);
    CHECK(f.update(300.0, 100.0, 0.01));
    CHECK(f.filtered_w() == Approx(40000.0)); // (300 + 100) J / 0.01 s
    CHECK_FALSE(f.update(999.0, 999.0, 0.01)); // time did not advance
    CHECK(f.filtered_w() == Approx(40000.0));
    rg::DrivePowerFilter g(0.25);
    g.update(0.0, 0.0, 0.0);
    g.update(0.0, 1000.0 / 240.0 * 100.0, 1.0 / 240.0); // 100 kW electric only
    CHECK(g.mean_w() == Approx(100000.0));
    CHECK(g.filtered_w() == Approx(100000.0 * (1.0 - std::exp(-1.0 / 60.0))));
}

TEST_CASE("drive power settings: data/settings/hud_power.json loads, bad values are rejected", "[hud_power][io]") {
    rg::DrivePowerSettings s;
    std::string err;
    REQUIRE(rg::load_drive_power_settings(std::string(RG_SOURCE_DIR) + "/data/settings/hud_power.json", s, &err));
    CHECK(s.filter_tau_s == Approx(0.25));
    const fs::path bad = fs::temp_directory_path() / "rg_hud_power_bad.json";
    { std::ofstream(bad) << R"({"format":"rg.hud_power/1","filter_tau_s":-1})"; }
    CHECK_FALSE(rg::load_drive_power_settings(bad.string(), s, &err));
    { std::ofstream(bad) << R"({"format":"rg.hud_power/2","filter_tau_s":0.25})"; }
    CHECK_FALSE(rg::load_drive_power_settings(bad.string(), s, &err));
    fs::remove(bad);
}

namespace {
const std::string kRoot = RG_SOURCE_DIR;

std::unique_ptr<rg::Session> make_dct_session(rg::ScopedWorkDir& root, rg::ScopedWorkDir*& dir_out, std::unique_ptr<rg::ScopedWorkDir>& dir_holder) {
    std::string err;
    static auto cat = rg::load_vehicle_catalog(kRoot + "/data/vehicles/catalog.json", kRoot, &err);
    REQUIRE(cat.has_value());
    static auto tab = rg::load_setup_options(kRoot + "/data/vehicles/setup_options.json", &err);
    REQUIRE(tab.has_value());
    rg::SetupContext ctx;
    ctx.tyre_families_path = kRoot + "/data/tyres/families.json";
    ctx.work_root = root.path();
    ctx.engine_map_cache_dir = (fs::temp_directory_path() / "rg_hudpower_maps").generic_string();
    auto store = rg::EngineStore::open(kRoot + "/data/engines/engine_catalog.json", kRoot, "", &err);
    REQUIRE(store != nullptr);
    ctx.engines = std::shared_ptr<const rg::EngineStore>(std::move(store));
    auto g = rg::GearboxCatalog::open(kRoot + "/data/gearboxes/gearbox_catalog.json", kRoot, &err);
    REQUIRE(g != nullptr);
    ctx.gearboxes = std::shared_ptr<const rg::GearboxCatalog>(std::move(g));
    const rg::CatalogEntry* e = cat->find("car_hyper_n2o");
    REQUIRE(e != nullptr);
    rg::VehicleSetup setup;
    setup.vehicle_id = "car_hyper_n2o";
    setup.values["gearbox_install"] = std::string("hyper_7dct");
    dir_holder = std::make_unique<rg::ScopedWorkDir>(ctx.work_root, "t_dct");
    dir_out = dir_holder.get();
    rg::MaterialisedSetup m = rg::materialise_setup(*e, *tab, ctx, setup, dir_holder->path());
    INFO(m.error);
    REQUIRE(m.ok);
    rg::SessionConfig c;
    c.vehicle_json_path = m.vehicle_path;
    c.surface_table_path = kRoot + "/data/surfaces/surfaces.json";
    c.engine_map_cache_dir = ctx.engine_map_cache_dir;
    c.drive_power_path = kRoot + "/data/settings/hud_power.json";
    c.chassis_mass_kg = e->chassis.mass_kg + m.compiled.chassis_mass_delta_kg;
    c.chassis_half_extents = ps::Vec3{e->chassis.half_extents[0], e->chassis.half_extents[1], e->chassis.half_extents[2]};
    c.chassis_z_m = e->chassis.spawn_z_m;
    c.ground_tessellated = true;
    c.ground_half_extent_m = 30000;
    c.ground_half_extent_y_m = 1000;
    c.job_workers = 2;
    return std::make_unique<rg::Session>(c);
}
} // namespace

TEST_CASE("hud power: DCT shifts do not spike the HUD value, the instant value keeps the spike; steady 170 km/h reads the ledger mean",
          "[hud_power][vehicle][long]") {
    rg::ScopedWorkDir root{fs::temp_directory_path().generic_string(), "rg_hudpower"};
    rg::ScopedWorkDir* dir = nullptr;
    std::unique_ptr<rg::ScopedWorkDir> holder;
    auto ses = make_dct_session(root, dir, holder);
    ps::World& w = ses->world();
    const auto vid = ses->vehicle_id();
    const auto tick = [&] { while (!ses->try_step()) {} };
    const auto speed = [&] {
        const ps::Pose pose = w.get_pose(ses->chassis_body());
        return pose.orientation.inverse().rotate(w.get_motion(ses->chassis_body()).linear).x;
    };
    ses->set_control("ignition", 1);
    ses->set_control("assist.auto_shift", 1);
    ses->set_control("assist.auto_clutch", 1);
    ses->set_control("assist.auto_blip", 1);
    for (int i = 0; i < 480; ++i) tick();
    ses->set_control("gear_request", rg::kGearRequestDrive);
    for (int i = 0; i < 72; ++i) tick();

    // Part 1: a 0.3 pedal pull from 100 km/h with steering steps and pedal steps - the DCT shifts every few seconds.
    ses->set_control("throttle", 1.0);
    while (speed() < 100.0 / 3.6) tick();
    double hud_max = -1e18, inst_max = -1e18, wheel_sum = 0.0, wheel_max_tick = -1e18, ledger_max_tick = -1e18, spike_max = -1e18, ref_ema = 0.0, ref_dev_max = 0.0;
    auto ep = w.powertrain_energy(vid);
    double tp = w.sim_time();
    int n = 0;
    for (int i = 0; i < 240 * 14; ++i) {
        const double t = i / 240.0;
        ses->set_control("steer", t < 3 ? 0.0 : 0.7 * ((static_cast<int>(t - 3) % 2) ? -1.0 : 1.0));
        ses->set_control("throttle", t < 8 ? 0.3 : ((static_cast<int>((t - 8) / 1.5) % 2) ? 0.2 : 1.0));
        tick();
        const auto& snap = ses->snapshot();
        const auto et = w.powertrain_energy(vid);
        const double dt = w.sim_time() - tp;
        const double wheel_kw = (et.wheel_out - ep.wheel_out) / dt / 1000.0;
        const double ledger_kw = ((et.engine_out - ep.engine_out) + (et.electric_out - ep.electric_out)) / dt / 1000.0;
        ledger_max_tick = std::max(ledger_max_tick, ledger_kw);
        if (n > 0) ref_ema += (1.0 - std::exp(-dt / 0.25)) * (ledger_kw - ref_ema); else ref_ema = ledger_kw; // the test's own reference filter
        ep = et; tp = w.sim_time();
        hud_max = std::max(hud_max, snap.powertrain.drive_power_w / 1000.0);
        spike_max = std::max(spike_max, snap.drive_power_instant_w / 1000.0 - ledger_kw);
        if (n > 720) ref_dev_max = std::max(ref_dev_max, std::abs(snap.powertrain.drive_power_w / 1000.0 - ref_ema));
        inst_max = std::max(inst_max, snap.drive_power_instant_w / 1000.0);
        wheel_sum += wheel_kw; wheel_max_tick = std::max(wheel_max_tick, wheel_kw); ++n;
    }
    std::printf("hud_power DCT: HUD max %.1f kW, instant max %.1f kW, ledger tick-mean max %.1f kW, mean wheel_out %.1f kW (max tick %.1f)\n", hud_max, inst_max, ledger_max_tick, wheel_sum / n, wheel_max_tick);
    std::printf("hud_power DCT: largest instant - tick mean %.1f kW, HUD vs reference filter max deviation %.2f kW\n", spike_max, ref_dev_max);
    CHECK(spike_max > 300.0);  // the scenario really produces the physics spike: clutch power 300+ kW above that tick's ledger mean
    CHECK(ref_dev_max < 1.0);  // the HUD value follows the independent 0.25 s low pass of the tick mean
    CHECK(hud_max <= ledger_max_tick + 1.0);   // the HUD value is a low-passed tick mean: it can never exceed the largest one

    { const ps::Pose pp = w.get_pose(ses->chassis_body()); const ps::Vec3 fw = pp.orientation.rotate(ps::Vec3{1, 0, 0}); std::printf("hud_power end of part 1: x=%.0f y=%.0f z=%.2f heading=%.1f deg\n", pp.position.x, pp.position.y, pp.position.z, std::atan2(fw.y, fw.x) * 57.2958); }
    // Part 2: a steady 170 km/h on the throttle PI; the HUD value equals the ledger mean over the window.
    const double vt = 170.0 / 3.6;
    double integ = 0.45, thr = 1.0;
    ses->set_control("steer", 0.0);
    const auto control = [&] {
        { const ps::Pose pp = w.get_pose(ses->chassis_body()); const ps::Vec3 fw = pp.orientation.rotate(ps::Vec3{1, 0, 0});
          ses->set_control("steer", std::clamp(-1.5 * std::atan2(fw.y, fw.x) - 0.002 * pp.position.y, -0.3, 0.3)); } // hold the heading: the flat ground is only 2000 m wide
        const double err = vt - speed();
        integ = std::clamp(integ + 0.02 * err / 240.0, 0.0, 1.0);
        thr = std::clamp(integ + 0.05 * err, 0.0, 1.0);
        ses->set_control("throttle", err > 8.0 ? 1.0 : thr);
    };
    for (int i = 0; i < 240 * 35; ++i) {
        ses->set_control("brake", speed() > vt + 3.0 ? 1.0 : 0.0); control(); tick();

    }
    ses->set_control("brake", 0.0);
    integ = 0.5;
    for (int i = 0; i < 240 * 10; ++i) { control(); tick(); }
    const auto e0 = w.powertrain_energy(vid);
    const double t0 = w.sim_time();
    double hud_sum = 0.0; int m = 0;
    for (int i = 0; i < 240 * 10; ++i) { control(); tick(); hud_sum += ses->snapshot().powertrain.drive_power_w; ++m; }
    const auto e1 = w.powertrain_energy(vid);
    const double ledger_kw = ((e1.engine_out - e0.engine_out) + (e1.electric_out - e0.electric_out)) / (w.sim_time() - t0) / 1000.0;
    const double hud_kw = hud_sum / m / 1000.0;
    std::printf("hud_power steady: speed %.1f km/h, HUD mean %.1f kW, ledger mean %.1f kW\n", speed() * 3.6, hud_kw, ledger_kw);
    { const ps::Pose pp = w.get_pose(ses->chassis_body()); std::printf("hud_power end: x=%.0f y=%.0f z=%.2f\n", pp.position.x, pp.position.y, pp.position.z); }
    CHECK(std::abs(speed() * 3.6 - 170.0) < 15.0);
    CHECK(std::abs(hud_kw - ledger_kw) < 5.0);
}
