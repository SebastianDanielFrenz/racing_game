// rg/tyre_spray.h: what the tyres kick up (water spray + mist, snow, dust) - amount per material from film / snow depth /
// speed / surface, the slip boost, the axle split, snow replacing water, the smoothing, the exit direction and the strict
// data loader. No Godot, no physics.
//
// Recorded sabotages (each applied to core/src/tyre_spray.cpp, the named test failed, the change reverted):
//  - tyre_spray_amount without the speed ramp (speed = 1)                 -> "spray needs speed" and "speed raises" failed
//  - tyre_spray_amount without the depth ramp (depth = 1)                -> "a damp road" and "film depth raises" failed
//  - water not suppressed by snow (snow_cover = 0)                        -> "snow replaces water" failed
//  - tyre_spray_target ignoring the axle factor (axle = 1)               -> "rear axle throws more" failed
//  - tyre_spray_target without the slip boost (boost = 1)                -> "a slide throws more" failed
//  - tyre_spray_target side = +slide (no sign of the slip angle)          -> "slide direction" failed
//  - TyreSprayWheel::update returning the unsmoothed target              -> "smoothing" failed
//  - dust without the dry test (depth = 1 always)                         -> "dust needs a dry surface" failed
#include "rg/tyre_spray.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <fstream>
#include <iterator>
#include <string>

namespace {

rg::TyreSprayConfig shipped() {
    std::string err;
    auto c = rg::load_tyre_spray_config(std::string(RG_SOURCE_DIR) + "/data/world/tyre_spray.json", &err);
    INFO(err);
    REQUIRE(c);
    return *c;
}

rg::TyreSprayInput wheel(double speed_mps, double film_mm, double snow_mm, bool rear = true, const char* surface = "asphalt") {
    rg::TyreSprayInput in;
    in.valid = true;
    in.ground_speed_mps = speed_mps;
    in.load_n = 4000;
    in.water_film_mm = film_mm;
    in.snow_depth_mm = snow_mm;
    in.surface = surface;
    in.rear = rear;
    return in;
}

using rg::SprayMaterial;
double amount(const rg::TyreSprayInput& in, SprayMaterial m) { return rg::tyre_spray_amount(in, shipped(), m); }

} // namespace

TEST_CASE("tyre spray: a dry road at speed throws nothing", "[tyre_spray]") {
    const auto o = rg::tyre_spray_target(wheel(40, 0, 0), shipped());
    CHECK(o.ch[0].rate_per_s == 0.0);
    CHECK(o.ch[1].rate_per_s == 0.0);
    CHECK(o.ch[2].rate_per_s == 0.0);
    CHECK(o.ch[3].rate_per_s == 0.0); // asphalt has no dust
}

TEST_CASE("tyre spray: a damp road throws nothing", "[tyre_spray]") {
    CHECK(amount(wheel(40, 0.1, 0), SprayMaterial::Water) == 0.0);
    CHECK(amount(wheel(40, 0.1, 0), SprayMaterial::Mist) == 0.0);
}

TEST_CASE("tyre spray: film depth raises the water spray, saturating", "[tyre_spray]") {
    const double a05 = amount(wheel(30, 0.5, 0), SprayMaterial::Water);
    const double a1 = amount(wheel(30, 1.0, 0), SprayMaterial::Water);
    const double a2 = amount(wheel(30, 2.0, 0), SprayMaterial::Water);
    const double a9 = amount(wheel(30, 9.0, 0), SprayMaterial::Water);
    CHECK(a05 > 0.0);
    CHECK(a1 > a05);
    CHECK(a2 > a1);
    CHECK(a9 == Catch::Approx(1.0));
}

TEST_CASE("tyre spray: spray needs speed and more speed raises it", "[tyre_spray]") {
    CHECK(amount(wheel(2, 2.0, 0), SprayMaterial::Water) == 0.0);
    CHECK(amount(wheel(15, 2.0, 0), SprayMaterial::Water) > 0.0);
    CHECK(amount(wheel(30, 2.0, 0), SprayMaterial::Water) > amount(wheel(15, 2.0, 0), SprayMaterial::Water));
    // Mist wants more speed than droplets: at 15 m/s droplets are already there, mist barely.
    CHECK(amount(wheel(15, 2.0, 0), SprayMaterial::Mist) < amount(wheel(15, 2.0, 0), SprayMaterial::Water));
    CHECK(amount(wheel(40, 2.0, 0), SprayMaterial::Mist) > 0.5);
    // Reversing throws too (the patch speed is a magnitude).
    CHECK(amount(wheel(-30, 2.0, 0), SprayMaterial::Water) == amount(wheel(30, 2.0, 0), SprayMaterial::Water));
}

TEST_CASE("tyre spray: snow grows with the pack and a dusting does not fly", "[tyre_spray]") {
    CHECK(amount(wheel(20, 0, 3), SprayMaterial::Snow) == 0.0);
    const double s20 = amount(wheel(20, 0, 20), SprayMaterial::Snow);
    const double s100 = amount(wheel(20, 0, 100), SprayMaterial::Snow);
    CHECK(s20 > 0.0);
    CHECK(s100 > s20);
    CHECK(amount(wheel(40, 0, 100), SprayMaterial::Snow) > s100);
}

TEST_CASE("tyre spray: snow replaces water", "[tyre_spray]") {
    // The same film with and without a snow pack: the pack (slush) takes the water spray away.
    const double wet = amount(wheel(30, 2.0, 0), SprayMaterial::Water);
    const double slush = amount(wheel(30, 2.0, 30), SprayMaterial::Water);
    CHECK(wet > 0.3);
    CHECK(slush == 0.0);
    CHECK(amount(wheel(30, 2.0, 30), SprayMaterial::Snow) > 0.0);
}

TEST_CASE("tyre spray: the rear axle throws more than the front", "[tyre_spray]") {
    const auto cfg = shipped();
    const auto rear = rg::tyre_spray_target(wheel(30, 2.0, 0, true), cfg);
    const auto front = rg::tyre_spray_target(wheel(30, 2.0, 0, false), cfg);
    CHECK(rear.ch[0].rate_per_s > front.ch[0].rate_per_s);
    CHECK(front.ch[0].rate_per_s > 0.0);
    CHECK(rear.ch[0].rate_per_s == Catch::Approx(cfg.materials[0].rate_max_per_s * rear.ch[0].amount));
}

TEST_CASE("tyre spray: a faint mist is many small faint particles", "[tyre_spray]") {
    const auto cfg = shipped();
    const auto faint = rg::tyre_spray_target(wheel(14, 0.5, 0), cfg).ch[1];
    const auto full = rg::tyre_spray_target(wheel(40, 3.0, 0), cfg).ch[1];
    REQUIRE(faint.amount > 0.0);
    REQUIRE(faint.amount < 0.5);
    CHECK(faint.rate_per_s > cfg.materials[1].rate_max_per_s * faint.amount * 1.5); // more than the linear rate
    CHECK(faint.opacity < 0.7 * full.opacity);
    CHECK(faint.size_m < 0.5 * full.size_m);
}

TEST_CASE("tyre spray: a slide throws more", "[tyre_spray]") {
    const auto cfg = shipped();
    auto rolling = wheel(30, 2.0, 0);
    auto sliding = rolling;
    sliding.slip_fraction = 0.8;
    sliding.slip_angle_rad = 0.3;
    CHECK(rg::tyre_spray_target(sliding, cfg).ch[0].rate_per_s > 1.5 * rg::tyre_spray_target(rolling, cfg).ch[0].rate_per_s);
}

TEST_CASE("tyre spray: the slide direction follows the sign of the slip angle", "[tyre_spray]") {
    const auto cfg = shipped();
    auto left = wheel(30, 0, 60);
    left.slip_fraction = 0.8;
    left.slip_angle_rad = 0.3;
    auto right = left;
    right.slip_angle_rad = -0.3;
    auto straight = left;
    straight.slip_fraction = 0.0;
    straight.slip_angle_rad = 0.0;
    CHECK(rg::tyre_spray_target(left, cfg).ch[2].side > 0.5);
    CHECK(rg::tyre_spray_target(right, cfg).ch[2].side < -0.5);
    CHECK(rg::tyre_spray_target(straight, cfg).ch[2].side == 0.0);
}

TEST_CASE("tyre spray: exit speed grows with speed, is capped, and a faster wheel throws flatter", "[tyre_spray]") {
    const auto cfg = shipped();
    const auto slow = rg::tyre_spray_target(wheel(10, 2.0, 0), cfg).ch[0];
    const auto fast = rg::tyre_spray_target(wheel(40, 2.0, 0), cfg).ch[0];
    const auto absurd = rg::tyre_spray_target(wheel(200, 2.0, 0), cfg).ch[0];
    CHECK(fast.exit_speed_mps > slow.exit_speed_mps);
    CHECK(absurd.exit_speed_mps == Catch::Approx(cfg.materials[0].speed_max_mps));
    CHECK(fast.elevation_deg < slow.elevation_deg);
}

TEST_CASE("tyre spray: dust needs a dry surface", "[tyre_spray]") {
    CHECK(amount(wheel(20, 0, 0, true, "dirt"), SprayMaterial::Dust) > 0.5);
    CHECK(amount(wheel(20, 1.0, 0, true, "dirt"), SprayMaterial::Dust) == 0.0); // wet dirt is mud
    CHECK(amount(wheel(20, 0, 20, true, "dirt"), SprayMaterial::Dust) == 0.0);  // snow on it
    CHECK(amount(wheel(20, 0, 0, true, "asphalt"), SprayMaterial::Dust) == 0.0);
}

TEST_CASE("tyre spray: off the ground or off a surface nothing is thrown", "[tyre_spray]") {
    auto in = wheel(30, 2.0, 60);
    in.load_n = 10;
    CHECK(rg::tyre_spray_target(in, shipped()).total_rate() == 0.0);
    in = wheel(30, 2.0, 60);
    in.valid = false;
    CHECK(rg::tyre_spray_target(in, shipped()).total_rate() == 0.0);
}

TEST_CASE("tyre spray: smoothing rises with the attack time and falls with the release time", "[tyre_spray]") {
    const auto cfg = shipped();
    rg::TyreSprayWheel w;
    const auto on = wheel(30, 2.0, 0);
    const double target = rg::tyre_spray_target(on, cfg).ch[0].rate_per_s;
    const double r1 = w.update(on, cfg, 0.05).ch[0].rate_per_s;
    CHECK(r1 > 0.0);
    CHECK(r1 < 0.6 * target);
    double r = r1;
    for (int i = 0; i < 40; ++i) r = w.update(on, cfg, 0.05).ch[0].rate_per_s;
    CHECK(r == Catch::Approx(target).epsilon(0.01));
    const double f1 = w.update(wheel(30, 0, 0), cfg, 0.05).ch[0].rate_per_s;
    CHECK(f1 > 0.5 * target); // release is slower than attack
    for (int i = 0; i < 80; ++i) r = w.update(wheel(30, 0, 0), cfg, 0.05).ch[0].rate_per_s;
    CHECK(r == 0.0);
}

TEST_CASE("tyre spray: pools are fixed by the data", "[tyre_spray]") {
    const auto cfg = shipped();
    for (int m = 0; m < rg::kSprayMaterialCount; ++m) {
        const int pool = rg::tyre_spray_pool(cfg, static_cast<SprayMaterial>(m));
        const auto& mc = cfg.materials[static_cast<std::size_t>(m)];
        CHECK(pool >= mc.rate_max_per_s * mc.lifetime_s);
    }
    // Four wheels of every material together stay inside the scene budget.
    int total = 0;
    for (int m = 0; m < rg::kSprayMaterialCount; ++m) total += 4 * rg::tyre_spray_pool(cfg, static_cast<SprayMaterial>(m));
    CHECK(total <= cfg.scene_particle_budget);
}

TEST_CASE("tyre spray: rear flags split at the mean x", "[tyre_spray]") {
    const auto f = rg::tyre_spray_rear_flags({1.08, 1.08, -1.62, -1.62});
    REQUIRE(f.size() == 4);
    CHECK_FALSE(f[0]);
    CHECK_FALSE(f[1]);
    CHECK(f[2]);
    CHECK(f[3]);
}

TEST_CASE("tyre spray: the strict loader rejects bad files", "[tyre_spray][io]") {
    std::string err;
    CHECK_FALSE(rg::parse_tyre_spray_config("not json", &err));
    CHECK_FALSE(rg::parse_tyre_spray_config(R"({"format":"rg.tyre_spray/2"})", &err));
    CHECK(err.find("format") != std::string::npos);
    // Shipped text with one edit each.
    std::string text;
    {
        std::ifstream in(std::string(RG_SOURCE_DIR) + "/data/world/tyre_spray.json", std::ios::binary);
        text.assign(std::istreambuf_iterator<char>(in), {});
    }
    REQUIRE(rg::parse_tyre_spray_config(text, &err));
    auto edit = [&](const std::string& from, const std::string& to) {
        std::string t = text;
        const auto p = t.find(from);
        REQUIRE(p != std::string::npos);
        t.replace(p, from.size(), to);
        return t;
    };
    CHECK_FALSE(rg::parse_tyre_spray_config(edit("\"min_load_n\"", "\"min_load_nn\""), &err));
    CHECK_FALSE(rg::parse_tyre_spray_config(edit("\"axle_factor_rear\": 1.0", "\"axle_factor_rear\": 3.0"), &err));
    CHECK_FALSE(rg::parse_tyre_spray_config(edit("\"slip_full\": 0.5", "\"slip_full\": 0.1"), &err));
    CHECK_FALSE(rg::parse_tyre_spray_config(edit("\"source\": \"[AS] fine droplets", "\"source\": \"droplets"), &err));
    CHECK(err.find("source") != std::string::npos);
    CHECK_FALSE(rg::parse_tyre_spray_config(edit("\"mist\"", "\"fog\""), &err));
}
