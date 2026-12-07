// rg/tyre_smoke.h: the tyre smoke law (RACE-17) - amount, colour, suppression, burst, zone placement, budget, cabin box and
// the strict data loader. No Godot, no physics.
//
// Recorded sabotages (each was applied to core/src/tyre_smoke.cpp, the named test failed, the change was reverted):
//  - tyre_smoke_target without the sliding ramp (sliding = 1)            -> "no smoke at rest, ..." and "needs sliding" failed
//  - tyre_smoke_target without the hot-rubber ramp (hot = 1)             -> "needs sliding and needs hot rubber" failed
//  - flash temperature removed (flash = 0)                               -> "a burnout smokes on a cold tyre" failed
//  - tyre_smoke_target without the wetness factor (dry = 1)              -> "wet road" failed
//  - surface_factor ignored (surface = 1)                                -> "loose surface" failed
//  - tyre_smoke_input reading wear_rate_applied_mm_h as the slip power   -> "game wear multiplier" failed
//  - update(): burst edge detector removed (puff = in.burst)             -> "burst" failed
//  - update(): share.ratio_cap ignored                                      -> "shared scene budget" failed
//  - update(): colour tint always 0                                      -> "colour" failed
//  - update(): zone weights equal thirds                                 -> "zone" failed
//  - allocate_tyre_smoke_budget: no distance weight (w = 1) / player share halved -> "shared scene budget" failed
#include <cmath>
#include "rg/tyre_smoke.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <string>

namespace {

rg::TyreSmokeConfig shipped() {
    std::string err;
    auto c = rg::load_tyre_smoke_config(std::string(RG_SOURCE_DIR) + "/data/world/tyre_smoke.json", &err);
    INFO(err);
    REQUIRE(c);
    return *c;
}

// A tyre on hot asphalt sliding hard: the burnout.
rg::TyreSmokeInput burnout() {
    rg::TyreSmokeInput in;
    in.valid = true;
    in.slip_power_w = 60000.0;
    in.slip_fraction = 1.5; // the wheel spins well past the road speed
    in.ground_speed_mps = 6.0;
    in.has_zones = true;
    for (double& t : in.zone_c) t = 260.0;
    in.load_n = 4500.0;
    in.surface = "asphalt";
    in.wetness = 0.0;
    return in;
}

// Settle the filter on a constant input and return the last output.
rg::TyreSmokeOutput settle(const rg::TyreSmokeConfig& cfg, const rg::TyreSmokeInput& in, rg::TyreSmokeShare share = {}, double seconds = 4.0) {
    rg::TyreSmokeWheel w;
    rg::TyreSmokeOutput o;
    for (double t = 0; t < seconds; t += 1.0 / 60.0) o = w.update(in, cfg, share, 1.0 / 60.0);
    return o;
}

} // namespace

TEST_CASE("tyre smoke: shipped config loads with every number sourced", "[tyre_smoke]") {
    const auto c = shipped();
    CHECK(c.slip_power_full_w > c.slip_power_start_w);
    CHECK(c.max_rate_per_s > 0.0);
    CHECK(c.surface_factor.at("asphalt") == 1.0);
    CHECK(c.surface_factor.at("grass") == 0.0);
}

TEST_CASE("tyre smoke: no smoke at rest, in normal driving, or at the game wear multiplier", "[tyre_smoke]") {
    const auto cfg = shipped();
    // At rest: no sliding, cold.
    rg::TyreSmokeInput rest;
    rest.valid = true;
    rest.load_n = 3500.0;
    rest.surface = "asphalt";
    for (double& t : rest.zone_c) t = 20.0;
    CHECK(settle(cfg, rest).rate_per_s == 0.0);
    // Hard cornering on warm tyres: 3 kN x 2.5 m/s = 7.5 kW per tyre, tread 110 C.
    rg::TyreSmokeInput corner = burnout();
    corner.slip_power_w = 7500.0;
    for (double& t : corner.zone_c) t = 110.0;
    CHECK(settle(cfg, corner).rate_per_s == 0.0);
    // Even with a hot tread, a normal grip-limit corner stays below the sliding start.
    for (double& t : corner.zone_c) t = 140.0;
    corner.slip_power_w = 11000.0;
    CHECK(settle(cfg, corner).rate_per_s == 0.0);
    // The game wear multiplier (20x) and the visual wear rate inflate wear numbers only: the law never reads them.
    rg::TelemetryWheel w;
    w.surface_c.set(120.0);
    w.slip_power_w.set(7500.0);
    w.load_n.set(3000.0);
    w.surface = "asphalt";
    w.wear_rate_real_mm_h.set(0.05);
    w.wear_rate_applied_mm_h.set(1.0e6);
    w.wear_rate_visual_mm_h.set(1.0e6);
    w.wear_multiplier.set(20.0);
    w.live_multiplier.set(20.0);
    w.visual_scale.set(1000.0);
    w.slip_speed_mps.set(100.0);
    const rg::TyreSmokeInput in = rg::tyre_smoke_input(w, 0.0);
    CHECK(in.valid);
    CHECK(in.slip_power_w == 7500.0);
    CHECK(settle(cfg, in).rate_per_s == 0.0);
}

TEST_CASE("tyre smoke: a burnout smokes", "[tyre_smoke]") {
    const auto cfg = shipped();
    const auto o = settle(cfg, burnout());
    CHECK(o.intensity > 0.9);
    CHECK(o.rate_per_s > 0.9 * cfg.max_rate_per_s);
    CHECK(o.opacity > cfg.opacity_min);
    CHECK(o.amount_ratio > 0.0);
}

TEST_CASE("tyre smoke: a burnout smokes on a cold tyre (flash temperature)", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeInput in = burnout();
    in.slip_power_w = 100000.0;
    for (double& t : in.zone_c) t = 40.0; // the skin has barely warmed up
    CHECK(rg::tyre_smoke_target(in, cfg) > 0.3);
    in.slip_power_w = 8000.0; // grip-limit cornering on the same cold tyre
    CHECK(rg::tyre_smoke_target(in, cfg) == 0.0);
}

// The owner's report (2026-12-06): an ABS stop or a fast corner at 200+ km/h smoked. At speed the grip-limit slip power is
// large (F 9 kN x slip 0.1 x 55 m/s = 50 kW), but the patch slides little; only a large slip fraction smokes.
TEST_CASE("tyre smoke: a 200 km/h ABS stop or limit corner does not smoke, a lock-up and a drift do", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeInput abs_stop = burnout();
    abs_stop.slip_power_w = 50000.0;
    abs_stop.slip_fraction = rg::tyre_smoke_slip_fraction(-0.12, 0.0); // ABS holds peak slip
    abs_stop.ground_speed_mps = 55.0;
    for (double& t : abs_stop.zone_c) t = 130.0; // the tread warms over the stop (physics zone temperature)
    CHECK(rg::tyre_smoke_target(abs_stop, cfg) == 0.0);
    rg::TyreSmokeInput limit_corner = abs_stop;
    limit_corner.slip_fraction = rg::tyre_smoke_slip_fraction(0.02, 0.12); // ~7 deg slip angle
    CHECK(rg::tyre_smoke_target(limit_corner, cfg) == 0.0);
    rg::TyreSmokeInput lock_up = abs_stop;
    lock_up.slip_fraction = rg::tyre_smoke_slip_fraction(-1.0, 0.0);
    CHECK(rg::tyre_smoke_target(lock_up, cfg) > 0.3);
    rg::TyreSmokeInput drift = abs_stop;
    drift.slip_power_w = 120000.0; // the game rig's slide: 130-170 kW at the rear
    drift.ground_speed_mps = 20.0;
    drift.slip_fraction = rg::tyre_smoke_slip_fraction(0.3, 0.6); // 34 deg, rear wheels spinning
    for (double& t : drift.zone_c) t = 160.0; // a sustained drift heats the rear tread
    CHECK(rg::tyre_smoke_target(drift, cfg) > 0.3);
    // the combined slip: kappa and tan(alpha) add as a vector, a sideways angle saturates without blowing up
    CHECK(rg::tyre_smoke_slip_fraction(0.3, 0.0) == Catch::Approx(0.3));
    CHECK(rg::tyre_smoke_slip_fraction(-0.3, 0.0) == Catch::Approx(0.3));
    CHECK(rg::tyre_smoke_slip_fraction(0.0, 1.5707963) == Catch::Approx(std::tan(1.4)));
    rg::TelemetryWheel w;
    w.surface_c.set(120.0);
    w.slip_ratio.set(-0.3);
    w.slip_angle_deg.set(0.0);
    CHECK(rg::tyre_smoke_input(w, 0.0).slip_fraction == Catch::Approx(0.3));
}

// S2e (owner 2026-12-08: "smoked sometimes when it felt a bit wrong"): measured on the hypercar in the game, an ABS stop from
// 40 m/s has a rear tyre at slip 0.39, 97 kW and 127 C zones; the S2d thresholds gave a target of 0.95 there.
TEST_CASE("tyre smoke: a hypercar ABS stop from 40 m/s stays clear, a lock-up and a burnout do not", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeInput abs_stop = burnout();
    abs_stop.slip_power_w = 97000.0;
    abs_stop.slip_fraction = 0.39;
    for (double& t : abs_stop.zone_c) t = 127.0;
    CHECK(rg::tyre_smoke_target(abs_stop, cfg) < 0.05);
    rg::TyreSmokeInput lock_up = abs_stop;
    lock_up.slip_fraction = 1.0;
    lock_up.slip_power_w = 140000.0;
    for (double& t : lock_up.zone_c) t = 146.0;
    CHECK(rg::tyre_smoke_target(lock_up, cfg) > 0.8);
    rg::TyreSmokeInput standing = burnout();
    standing.slip_power_w = 100000.0;
    standing.slip_fraction = 1.3;
    for (double& t : standing.zone_c) t = 71.0;
    CHECK(rg::tyre_smoke_target(standing, cfg) > 0.6);
}

TEST_CASE("tyre smoke: needs sliding and needs hot rubber", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeInput hot_not_sliding = burnout();
    hot_not_sliding.slip_power_w = 500.0; // hot tread, rolling
    for (double& t : hot_not_sliding.zone_c) t = 300.0;
    CHECK(rg::tyre_smoke_target(hot_not_sliding, cfg) == 0.0);
    rg::TyreSmokeInput sliding_cold = burnout();
    sliding_cold.slip_power_w = 20000.0; // flash +40 C
    for (double& t : sliding_cold.zone_c) t = 20.0;
    CHECK(rg::tyre_smoke_target(sliding_cold, cfg) == 0.0);
    CHECK(rg::tyre_smoke_target(burnout(), cfg) > 0.5);
}

TEST_CASE("tyre smoke: rate grows with sliding power and with temperature", "[tyre_smoke]") {
    const auto cfg = shipped();
    double last = -1.0;
    for (const double p : {20000.0, 30000.0, 40000.0, 50000.0}) {
        rg::TyreSmokeInput in = burnout();
        in.slip_power_w = p;
        const double r = settle(cfg, in).rate_per_s;
        CHECK(r > last);
        last = r;
    }
    last = -1.0;
    for (const double t : {160.0, 190.0, 220.0, 250.0}) {
        rg::TyreSmokeInput in = burnout();
        in.slip_power_w = 20000.0;
        for (double& z : in.zone_c) z = t;
        const double r = settle(cfg, in).rate_per_s;
        CHECK(r > last);
        last = r;
    }
}

TEST_CASE("tyre smoke: colour shifts toward the high-temperature tint", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeInput cool = burnout();
    cool.slip_power_w = 20000.0;
    for (double& t : cool.zone_c) t = 150.0; // + 40 C flash: below the tint ramp
    rg::TyreSmokeInput hot = burnout();
    for (double& t : hot.zone_c) t = 420.0;
    const auto a = settle(cfg, cool);
    const auto b = settle(cfg, hot);
    for (int i = 0; i < 3; ++i) CHECK(a.rgb[i] == Catch::Approx(cfg.base_rgb[static_cast<std::size_t>(i)]));
    for (int i = 0; i < 3; ++i) CHECK(b.rgb[i] == Catch::Approx(cfg.hot_rgb[static_cast<std::size_t>(i)]));
    CHECK(b.rgb[2] - b.rgb[0] > a.rgb[2] - a.rgb[0]); // bluer
    CHECK(b.rgb[0] < a.rgb[0]);                       // denser / darker
}

TEST_CASE("tyre smoke: a wet road suppresses it", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeInput in = burnout();
    const double dry = rg::tyre_smoke_target(in, cfg);
    in.wetness = 0.35;
    const double damp = rg::tyre_smoke_target(in, cfg);
    in.wetness = 0.7;
    const double wet = rg::tyre_smoke_target(in, cfg);
    CHECK(dry > damp);
    CHECK(damp > 0.0);
    CHECK(wet == 0.0);
}

TEST_CASE("tyre smoke: a loose surface gives no rubber smoke", "[tyre_smoke]") {
    const auto cfg = shipped();
    for (const char* s : {"grass", "dirt", "field", "no_such_surface", ""}) {
        rg::TyreSmokeInput in = burnout();
        in.surface = s;
        INFO(s);
        CHECK(rg::tyre_smoke_target(in, cfg) == 0.0);
    }
    rg::TyreSmokeInput road = burnout();
    road.surface = "road_t3";
    CHECK(rg::tyre_smoke_target(road, cfg) > 0.5);
    rg::TyreSmokeInput air = burnout();
    air.load_n = 0.0; // wheel in the air
    CHECK(rg::tyre_smoke_target(air, cfg) == 0.0);
}

TEST_CASE("tyre smoke: a burst gives exactly one puff", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeWheel w;
    rg::TyreSmokeInput in;
    in.valid = true;
    in.load_n = 3000.0;
    in.surface = "asphalt";
    int puffs = 0;
    for (int i = 0; i < 30; ++i) puffs += w.update(in, cfg, {}, 1.0 / 60.0).puff ? 1 : 0;
    CHECK(puffs == 0);
    in.burst = true;
    rg::TyreSmokeOutput first = w.update(in, cfg, {}, 1.0 / 60.0);
    CHECK(first.puff);
    CHECK(first.puff_particles == cfg.burst_particles);
    CHECK(first.puff_size_m == cfg.burst_size_m);
    for (int i = 0; i < 30; ++i) puffs += w.update(in, cfg, {}, 1.0 / 60.0).puff ? 1 : 0;
    CHECK(puffs == 0); // held: no second puff
    in.burst = false;
    w.update(in, cfg, {}, 1.0 / 60.0);
    in.burst = true;
    CHECK(w.update(in, cfg, {}, 1.0 / 60.0).puff); // a new edge
}

TEST_CASE("tyre smoke: the zone temperatures place the emission", "[tyre_smoke]") {
    const auto cfg = shipped();
    rg::TyreSmokeInput in = burnout();
    in.slip_power_w = 26000.0; // flash + 52 C
    in.zone_c[0] = 100.0; // inner cold
    in.zone_c[1] = 170.0;
    in.zone_c[2] = 230.0; // outer hottest
    const auto o = settle(cfg, in);
    CHECK(o.zone_weight[2] > o.zone_weight[1]);
    CHECK(o.zone_weight[0] == 0.0);
    CHECK(o.zone_weight[0] + o.zone_weight[1] + o.zone_weight[2] == Catch::Approx(1.0));
    CHECK(o.lateral_centre > 0.3); // toward the outer zone
    in.zone_c[0] = 230.0;
    in.zone_c[2] = 100.0;
    CHECK(settle(cfg, in).lateral_centre < -0.3);
    // One hot zone only: a third of the smoke of three hot zones.
    rg::TyreSmokeInput one = burnout();
    one.zone_c[0] = one.zone_c[1] = 20.0;
    one.zone_c[2] = 260.0;
    CHECK(rg::tyre_smoke_target(one, cfg) == Catch::Approx(rg::tyre_smoke_target(burnout(), cfg) / 3.0 * 1.0).epsilon(0.5));
    CHECK(rg::tyre_smoke_target(one, cfg) < 0.5 * rg::tyre_smoke_target(burnout(), cfg));
}

TEST_CASE("tyre smoke: the shared scene budget holds and the player keeps hers", "[tyre_smoke]") {
    auto cfg = shipped();
    const int pool = rg::tyre_smoke_pool(cfg);
    CHECK(pool == 420);
    auto total = [&](const std::vector<rg::TyreSmokeCar>& cars, const std::vector<rg::TyreSmokeShare>& sh) {
        double t = 0;
        for (std::size_t i = 0; i < cars.size(); ++i) t += sh[i].ratio_cap * pool * cars[i].emitters;
        return t;
    };
    // The player alone: her full pool when the budget allows.
    std::vector<rg::TyreSmokeCar> cars(1);
    cars[0].player = true;
    auto sh = rg::allocate_tyre_smoke_budget(cfg, cars);
    CHECK(sh[0].ratio_cap == 1.0);
    // Player + 30 cars at various distances: the sum stays within the budget; the player is never thinned.
    for (int n : {1, 5, 30}) {
        cars.assign(1, rg::TyreSmokeCar{});
        cars[0].player = true;
        for (int i = 0; i < n; ++i) cars.push_back({4, 5.0 + 10.0 * i, true, false});
        sh = rg::allocate_tyre_smoke_budget(cfg, cars);
        CHECK(total(cars, sh) <= cfg.scene_particle_budget + 1e-6);
        CHECK(sh[0].ratio_cap == 1.0);
        for (const auto& s : sh) { CHECK(s.ratio_cap >= 0.0); CHECK(s.ratio_cap <= 1.0); }
    }
    // Nearer cars get at least as much as farther ones; invisible cars none; far ones larger puffs.
    cars = {{4, 0, true, true}, {4, 10, true, false}, {4, 80, true, false}, {4, 5, false, false}};
    cfg.scene_particle_budget = 2.0 * pool * 4;
    sh = rg::allocate_tyre_smoke_budget(cfg, cars);
    CHECK(sh[1].ratio_cap > sh[2].ratio_cap);
    CHECK(sh[3].ratio_cap == 0.0);
    CHECK(sh[2].size_boost >= sh[1].size_boost);
    CHECK(sh[2].size_boost > 1.0);
    CHECK(total(cars, sh) <= cfg.scene_particle_budget + 1e-6);
    // The player's share is independent of the traffic.
    auto alone = rg::allocate_tyre_smoke_budget(cfg, {cars[0]});
    CHECK(alone[0].ratio_cap == sh[0].ratio_cap);
    // A budget smaller than the player's full pool: she gets all of it, others nothing.
    cfg.scene_particle_budget = pool * 2.0;
    sh = rg::allocate_tyre_smoke_budget(cfg, cars);
    CHECK(sh[0].ratio_cap == Catch::Approx(0.5));
    CHECK(sh[1].ratio_cap == 0.0);
    CHECK(total(cars, sh) <= cfg.scene_particle_budget + 1e-6);
    // The emission honours the share and the pool cap.
    rg::TyreSmokeInput in = burnout();
    in.slip_power_w = 1.0e6;
    const auto full = settle(cfg, in);
    const auto half = settle(cfg, in, rg::TyreSmokeShare{0.5, 1.0});
    CHECK(full.rate_per_s * cfg.lifetime_s <= pool + 1e-9);
    CHECK(half.rate_per_s == Catch::Approx(0.5 * full.rate_per_s));
}

TEST_CASE("tyre smoke: the cabin box follows the body and the per-model entry", "[tyre_smoke]") {
    auto cfg = shipped();
    const double lo[3] = {-0.9, 0.1, -2.0};
    const double hi[3] = {0.9, 1.3, 2.2};
    const rg::TyreSmokeBox b = rg::cabin_volume(lo, hi, rg::tyre_smoke_cabin(cfg, "unknown_model"));
    const double inside[3] = {0.0, 0.9, 0.1};
    const double under[3] = {0.0, 0.12, 0.1};   // below the cabin's lowest 22 %
    const double ahead[3] = {0.0, 0.9, 2.15};   // in front of the cabin
    const double beside[3] = {1.0, 0.9, 0.1};   // beside the car
    CHECK(b.contains(inside));
    CHECK_FALSE(b.contains(under));
    CHECK_FALSE(b.contains(ahead));
    CHECK_FALSE(b.contains(beside));
    cfg.cabin_by_model["tiny"] = rg::TyreSmokeCabin{0.4, 0.6, 0.5, 0.9, 0.4, 0.6};
    const rg::TyreSmokeBox t = rg::cabin_volume(lo, hi, rg::tyre_smoke_cabin(cfg, "tiny"));
    CHECK(t.half[0] == Catch::Approx(0.18).epsilon(1e-9));
    CHECK_FALSE(t.contains(ahead));
    CHECK(rg::tyre_smoke_cabin(cfg, "tiny").x_from == 0.4);
    // The cabin is the passenger compartment, not the body: smoke over the bonnet, the engine cover or beside the glass
    // stays (a body-sized box cut a straight-edged hole into the smoke around the car).
    const double bonnet[3] = {0.0, 0.9, 1.6};
    const double engine_cover[3] = {0.0, 0.9, -1.5};
    CHECK_FALSE(b.contains(bonnet));
    CHECK_FALSE(b.contains(engine_cover));
    // car_hyper: body bounds from its rig (model axes x across, y up, z forward); the driver eye (rig -0.28, 0.33, 0.93) is inside.
    const double hlo[3] = {-1.07, 0.0, -2.362};
    const double hhi[3] = {1.07, 1.155, 2.34};
    const rg::TyreSmokeBox h = rg::cabin_volume(hlo, hhi, rg::tyre_smoke_cabin(cfg, "car_hyper"));
    const double eye[3] = {0.33, 0.93, -0.28};
    const double hyper_bonnet[3] = {0.0, 0.9, 1.3};
    const double hyper_engine[3] = {0.0, 0.9, -1.4};
    CHECK(h.contains(eye));
    CHECK_FALSE(h.contains(hyper_bonnet));
    CHECK_FALSE(h.contains(hyper_engine));
}

TEST_CASE("tyre smoke: the loader refuses bad files", "[tyre_smoke]") {
    const std::string good_path = std::string(RG_SOURCE_DIR) + "/data/world/tyre_smoke.json";
    std::ifstream in(good_path, std::ios::binary);
    std::string good((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    REQUIRE(rg::parse_tyre_smoke_config(good, nullptr));
    auto replace = [&](const std::string& from, const std::string& to) {
        std::string s = good;
        const auto p = s.find(from);
        REQUIRE(p != std::string::npos);
        s.replace(p, from.size(), to);
        return s;
    };
    std::string err;
    CHECK_FALSE(rg::load_tyre_smoke_config(good_path + ".missing", &err));
    CHECK_FALSE(rg::parse_tyre_smoke_config("{", &err));
    // unknown key
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("\"lifetime_s\": 3.5,", "\"lifetime_s\": 3.5, \"bogus\": 1,"), &err));
    CHECK(err.find("unknown key") != std::string::npos);
    // missing key
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("\"attack_s\": 0.15,", ""), &err));
    CHECK(err.find("attack_s") != std::string::npos);
    // bad range
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("\"opacity_max\": 0.6", "\"opacity_max\": 1.6"), &err));
    CHECK(err.find("out of range") != std::string::npos);
    // ramp order
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("\"slip_power_full_w\": 52000", "\"slip_power_full_w\": 100"), &err));
    // number without a source tag
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("\"attack_s\": \"[AS] smoke needs", "\"attack_s\": \"smoke needs"), &err));
    CHECK(err.find("[C]/[D]/[AS]") != std::string::npos);
    // bad cabin
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("\"y_from\": 0.25", "\"y_from\": 1.5"), &err));
    // bad surface factor
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("\"asphalt\": 1.0", "\"asphalt\": 2.0"), &err));
    // wrong format
    CHECK_FALSE(rg::parse_tyre_smoke_config(replace("rg.tyre_smoke/1", "rg.tyre_smoke/2"), &err));
}
