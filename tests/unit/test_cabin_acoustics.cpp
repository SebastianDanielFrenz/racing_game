// test_cabin_acoustics.cpp - rg/cabin_acoustics.h: the cabin insulation of every car scales the wind and tyre layers
// (owner 2026-11-02: "Every car should get a wind volume multiplier that depends on how much sound dampening the car has. The
// hyper car, for example, is as loud as an electric shitbox at 40-80km/h. Same for normal tyre noise.").
//
// Pinned: the reference saloon (car_sedan, stock interior) resolves to exactly 0 dB / 1.0 so its sound is bit-identical to before;
// the hypercar is 8-10 dB louder than the saloon on both paths; a saloon stripped of deadening, carpets and door trim is 10-12 dB
// louder; a small hatchback 2-3 dB; a removed part contributes nothing and a lightened part keeps its factor of the loss; every
// catalog car (presets included) resolves through the garage's drive hand-over; a saved garage change (stripping the deadening)
// shows on the next drive; the multiplier reaches the rendered wind and tyre signal (exactly x gain, every channel, squeal
// included, default 1.0 bit-identical); malformed data is rejected. Recorded sabotages (2026-11-02, one-line change, rebuild,
// run "[cabin_acoustics]", reverted):
//   S1 shell_for() ignores car_shell/body_type_shell and always returns the reference shell   -> C4, C5 fail (2 cases, 5 assertions)
//   S2 prepare_drive resolves the CATALOG interior instead of the fitted trim (a removed part still counts) -> G2 fails (1 case, 9 assertions)
//   S3 WindNoise::render() applies cabin_gain_ before the caller's [0,1] gain clamp                -> R1 fails (1 case, 1 assertion)
#include "rg/cabin_acoustics.h"
#include "rg/garage.h"
#include "rg/tyre_sound.h"
#include "rg/vehicle_catalog.h"
#include "rg/wind_noise.h"

#include <nlohmann/json.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace {
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;
const std::string kRoot = RG_SOURCE_DIR;

rg::CabinAcoustics shipped() {
    std::string err;
    auto t = rg::load_cabin_acoustics(kRoot + "/data/vehicles/cabin_acoustics.json", &err);
    INFO(err);
    REQUIRE(t.has_value());
    return *t;
}

rg::VehicleCatalog shipped_catalog() {
    std::string err;
    auto c = rg::load_vehicle_catalog(kRoot + "/data/vehicles/catalog.json", kRoot, &err);
    INFO(err);
    REQUIRE(c.has_value());
    return *c;
}

std::vector<rg::FittedPart> fitted(const rg::CatalogEntry& e) {
    std::vector<rg::FittedPart> v;
    for (const auto& [slot, key] : e.interior) v.push_back(rg::FittedPart{slot, key, 1.0, ""});
    return v;
}

// The levels of a catalog base car with its stock interior (the garage does the same for a driven car).
rg::CabinLevels stock_levels(const rg::CabinAcoustics& t, const rg::VehicleCatalog& cat, const std::string& id,
                             const std::vector<std::string>& options = {}) {
    const rg::CatalogEntry* e = cat.find(id);
    REQUIRE(e != nullptr);
    const rg::CatalogEntry* base = e->preset_of.empty() ? e : cat.find(e->preset_of);
    REQUIRE(base != nullptr);
    std::string shell, err;
    REQUIRE(t.shell_for(base->id, base->body_type, shell, &err));
    rg::CabinLevels l;
    INFO(err);
    REQUIRE(rg::cabin_levels(t, shell, fitted(*e), options, l, &err));
    return l;
}

struct TempDirs {
    std::string base;
    TempDirs() {
        base = (fs::temp_directory_path() / ("rg_cabin_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count() % 1000000000)))
                   .generic_string();
        fs::create_directories(base + "/user");
        fs::create_directories(base + "/work");
    }
    ~TempDirs() {
        std::error_code ec;
        fs::remove_all(fs::path(base), ec);
    }
};

rg::GarageConfig config_for(const TempDirs& t) {
    rg::GarageConfig c;
    c.repo_root = kRoot;
    c.catalog_path = kRoot + "/data/vehicles/catalog.json";
    c.options_path = kRoot + "/data/vehicles/setup_options.json";
    c.set_path = kRoot + "/data/garage/garage_set.json";
    c.tyre_families_path = kRoot + "/data/tyres/families.json";
    c.user_dir = t.base + "/user";
    c.work_root = t.base + "/work";
    c.engine_map_cache_dir = kRoot + "/out/godot_engine_cache";
    return c;
}

std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    REQUIRE(f);
    return std::string((std::istreambuf_iterator<char>(f)), {});
}

double kmh(double v) { return v / 3.6; }
double rms(const std::vector<float>& v) {
    double s = 0.0;
    for (float x : v) s += double(x) * double(x);
    return v.empty() ? 0.0 : std::sqrt(s / double(v.size()));
}
} // namespace

TEST_CASE("C1 the shipped table parses, every part is tagged and sits in part_masses.json", "[cabin_acoustics]") {
    const auto t = shipped();
    CHECK(t.format == "rg.cabin_acoustics/1");
    CHECK(t.reference_shell == "closed_saloon");
    std::string err;
    auto masses = rg::load_part_mass_table(kRoot + "/data/vehicles/part_masses.json", &err);
    INFO(err);
    REQUIRE(masses.has_value());
    for (const auto& [key, loss] : t.parts) {
        INFO(key);
        CHECK(masses->find(key) != nullptr);
        CHECK(loss.source.find("[AS]") != std::string::npos);
        CHECK(loss.wind_db >= 0.0);
        CHECK(loss.tyre_db >= 0.0);
    }
    for (const auto& [key, part] : t.reference_interior) CHECK(masses->find(part) != nullptr);
    // the lighter the part the less it insulates: the carbon hypercar's parts are all below the saloon's
    CHECK(t.parts.at("sound_deadening_hyper").wind_db < t.parts.at("sound_deadening_sedan").wind_db);
    CHECK(t.parts.at("carpets_hyper").tyre_db < t.parts.at("carpets").tyre_db);
    CHECK(t.parts.at("door_trim_hyper").wind_db < t.parts.at("door_trim_4door").wind_db);
}

TEST_CASE("C2 every catalog car has a shell and the insulating slots name listed parts", "[cabin_acoustics]") {
    const auto t = shipped();
    const auto cat = shipped_catalog();
    for (const rg::CatalogEntry& e : cat.entries) {
        INFO(e.id);
        const rg::CatalogEntry* base = e.preset_of.empty() ? &e : cat.find(e.preset_of);
        REQUIRE(base != nullptr);
        std::string shell, err;
        CHECK(t.shell_for(base->id, base->body_type, shell, &err));
        INFO(err);
        // no silent 0 dB: a part in one of the insulating slots that the table does not list is a data gap
        for (const char* slot : {"sound_deadening", "carpets", "door_trim", "dashboard"}) {
            const auto it = e.interior.find(slot);
            if (it == e.interior.end()) continue;
            INFO(slot << " " << it->second);
            CHECK(t.parts.count(it->second) == 1);
        }
    }
}

TEST_CASE("C3 the reference saloon is exactly 0 dB and gain 1.0, every car with its stock interior resolves", "[cabin_acoustics]") {
    const auto t = shipped();
    const auto cat = shipped_catalog();
    for (const char* id : {"car_sedan", "car_sedan_rwd", "car_sedan_awd", "car_sedan_gen_n2o", "car_toyama_xr", "car_generic_suv", "car_electric",
                           "car_sedan_comfort", "car_sedan_sport", "car_sedan_rwd_drift", "car_sedan_awd_rally", "car_sedan_awd_winter"}) {
        INFO(id);
        const rg::CabinLevels l = stock_levels(t, cat, id);
        CHECK(l.wind_db == 0.0);
        CHECK(l.tyre_db == 0.0);
        CHECK(l.wind_gain == 1.0);
        CHECK(l.tyre_gain == 1.0);
    }
    for (const rg::CatalogEntry& e : cat.entries) {
        const rg::CabinLevels l = stock_levels(t, cat, e.id);
        INFO(e.id << " wind " << l.wind_db << " tyre " << l.tyre_db);
        CHECK(std::isfinite(l.wind_gain));
        CHECK(l.wind_gain > 0.0);
        CHECK(l.tyre_gain > 0.0);
    }
}

TEST_CASE("C4 the hypercar is 8-10 dB louder than the saloon, a stripped saloon 10-12, a small hatchback 2-3", "[cabin_acoustics]") {
    const auto t = shipped();
    const auto cat = shipped_catalog();
    for (const char* id : {"car_hyper", "car_hyper_n2o", "car_hyper_track", "car_hyper_stealth"}) {
        const rg::CabinLevels l = stock_levels(t, cat, id);
        INFO(id << " wind " << l.wind_db << " tyre " << l.tyre_db);
        CHECK(l.wind_db >= 8.0);
        CHECK(l.wind_db <= 10.0);
        CHECK(l.tyre_db >= 8.0);
        CHECK(l.tyre_db <= 10.0);
        CHECK(l.wind_gain == Approx(std::pow(10.0, l.wind_db / 20.0)));
        CHECK(l.wind_gain > 2.5);
    }
    for (const char* id : {"car_city", "car_city_bigbay"}) {
        const rg::CabinLevels l = stock_levels(t, cat, id);
        INFO(id << " wind " << l.wind_db << " tyre " << l.tyre_db);
        CHECK(l.wind_db >= 2.0);
        CHECK(l.wind_db <= 3.0);
        CHECK(l.tyre_db >= 2.0);
        CHECK(l.tyre_db <= 3.0);
    }
    // the saloon with its deadening, carpets and door trim taken out (the garage removes a part: it is absent from the trim)
    const rg::CatalogEntry* sedan = cat.find("car_sedan");
    REQUIRE(sedan != nullptr);
    std::vector<rg::FittedPart> stripped;
    for (const rg::FittedPart& f : fitted(*sedan)) {
        if (f.slot != "sound_deadening" && f.slot != "carpets" && f.slot != "door_trim") stripped.push_back(f);
    }
    rg::CabinLevels l;
    std::string err;
    REQUIRE(rg::cabin_levels(t, "closed_saloon", stripped, {}, l, &err));
    INFO("stripped saloon wind " << l.wind_db << " tyre " << l.tyre_db);
    CHECK(l.wind_db >= 10.0);
    CHECK(l.wind_db <= 12.0);
    CHECK(l.tyre_db >= 10.0);
    CHECK(l.tyre_db <= 12.0);
    // a removed part contributes nothing: the same trim with the deadening alone back is quieter by exactly its loss
    stripped.push_back(rg::FittedPart{"sound_deadening", "sound_deadening_sedan", 1.0, ""});
    rg::CabinLevels with_deadening;
    REQUIRE(rg::cabin_levels(t, "closed_saloon", stripped, {}, with_deadening, &err));
    CHECK(l.wind_db - with_deadening.wind_db == Approx(t.parts.at("sound_deadening_sedan").wind_db));
    CHECK(l.tyre_db - with_deadening.tyre_db == Approx(t.parts.at("sound_deadening_sedan").tyre_db));
    // a part the table does not list (a seat, the audio) has no effect, whatever its factor
    stripped.push_back(rg::FittedPart{"audio", "audio_system", 1.0, ""});
    rg::CabinLevels with_audio;
    REQUIRE(rg::cabin_levels(t, "closed_saloon", stripped, {}, with_audio, &err));
    CHECK(with_audio.wind_db == with_deadening.wind_db);
}

TEST_CASE("C5 shells: an open tourer is loud, its folding top helps; a preset takes its base car's shell", "[cabin_acoustics]") {
    const auto t = shipped();
    const auto cat = shipped_catalog();
    const rg::CabinLevels open = stock_levels(t, cat, "car_runabout");
    const rg::CabinLevels roofed = stock_levels(t, cat, "car_runabout", {"roof"});
    INFO("runabout wind " << open.wind_db << " roofed " << roofed.wind_db << " tyre " << open.tyre_db);
    CHECK(open.wind_db >= 10.0); // no roof, no deadening, no door cards
    CHECK(roofed.wind_db == Approx(open.wind_db - t.model_options.at("roof").wind_db));
    CHECK(roofed.tyre_db == open.tyre_db); // the top does not change the floor path
    // a preset browses as "sports"/"race" but is acoustically its base car
    const rg::CatalogEntry* drift = cat.find("car_sedan_rwd_drift");
    REQUIRE(drift != nullptr);
    CHECK(drift->body_type != cat.find("car_sedan_rwd")->body_type);
    CHECK(stock_levels(t, cat, "car_sedan_rwd_drift").wind_db == stock_levels(t, cat, "car_sedan_rwd").wind_db);
    // a car override beats the body type
    auto tt = t;
    tt.car_shell["car_sedan"] = "open_tourer";
    std::string shell, err;
    REQUIRE(tt.shell_for("car_sedan", "sedan", shell, &err));
    CHECK(shell == "open_tourer");
    CHECK_FALSE(tt.shell_for("car_x", "unobtainium", shell, &err));
    CHECK_THAT(err, ContainsSubstring("unobtainium"));
}

TEST_CASE("C6 a lightened part keeps its factor of the loss, the sum does not depend on the order", "[cabin_acoustics]") {
    const auto t = shipped();
    std::vector<rg::FittedPart> trim{{"dashboard", "dash_full", 0.45, ""}, {"door_trim", "door_trim_4door", 0.35, ""}};
    rg::CabinLoss loss;
    std::string err;
    REQUIRE(t.loss("closed_saloon", trim, {}, loss, &err));
    CHECK(loss.wind_db == Approx(t.parts.at("dash_full").wind_db * 0.45 + t.parts.at("door_trim_4door").wind_db * 0.35));
    std::reverse(trim.begin(), trim.end());
    rg::CabinLoss reversed;
    REQUIRE(t.loss("closed_saloon", trim, {}, reversed, &err));
    CHECK(reversed.wind_db == loss.wind_db);
    CHECK(reversed.tyre_db == loss.tyre_db);
    CHECK_FALSE(t.loss("no_such_shell", trim, {}, reversed, &err));
    CHECK_THAT(err, ContainsSubstring("no_such_shell"));
}

TEST_CASE("C7 the gain is 10^(dB/20) inside the limits and clamped outside", "[cabin_acoustics]") {
    const auto t = shipped();
    CHECK(rg::cabin_gain_from_db(t, 0.0) == 1.0);
    CHECK(rg::cabin_gain_from_db(t, 6.0) == Approx(1.9953).epsilon(1e-4));
    CHECK(rg::cabin_gain_from_db(t, -6.0) == Approx(0.5012).epsilon(1e-4));
    CHECK(rg::cabin_gain_from_db(t, 100.0) == Approx(std::pow(10.0, t.max_gain_db / 20.0)));
    CHECK(rg::cabin_gain_from_db(t, -100.0) == Approx(std::pow(10.0, t.min_gain_db / 20.0)));
    CHECK(rg::cabin_gain_from_db(t, std::nan("")) == 1.0);
}

TEST_CASE("G1 the garage hands every catalog car (presets included) its cabin level", "[cabin_acoustics][garage]") {
    TempDirs d;
    std::string err;
    auto g = rg::Garage::open(config_for(d), &err);
    INFO(err);
    REQUIRE(g != nullptr);
    REQUIRE(g->cabin_acoustics() != nullptr);
    const auto sedan = g->prepare_drive("car_sedan");
    REQUIRE(sedan.ok);
    CHECK(sedan.cabin_error.empty());
    CHECK(sedan.cabin_shell == "closed_saloon");
    CHECK(sedan.cabin.wind_db == 0.0);
    CHECK(sedan.cabin.tyre_db == 0.0);
    CHECK(sedan.cabin.wind_gain == 1.0);
    CHECK(sedan.cabin.tyre_gain == 1.0);
    g->cleanup();
    const auto hyper = g->prepare_drive("car_hyper");
    REQUIRE(hyper.ok);
    CHECK(hyper.cabin_error.empty());
    CHECK(hyper.cabin.wind_db > sedan.cabin.wind_db + 8.0);
    CHECK(hyper.cabin.tyre_db > sedan.cabin.tyre_db + 8.0);
    g->cleanup();
    for (const rg::CatalogEntry& e : g->catalog().entries) {
        const auto drive = g->prepare_drive(e.id);
        INFO(e.id << ": " << drive.error << " " << drive.cabin_error);
        REQUIRE(drive.ok);
        CHECK(drive.cabin_error.empty());
        CHECK(std::isfinite(drive.cabin.wind_gain));
        CHECK(drive.cabin.wind_gain > 0.0);
        CHECK(drive.cabin.tyre_gain > 0.0);
        g->cleanup();
    }
}

TEST_CASE("G2 stripping the sound deadening in the garage makes the next drive louder; a preset that strips is louder than its base", "[cabin_acoustics][garage]") {
    TempDirs d;
    std::string err;
    auto g = rg::Garage::open(config_for(d), &err);
    INFO(err);
    REQUIRE(g != nullptr);
    const auto stock = g->prepare_drive("car_sedan");
    REQUIRE(stock.ok);
    g->cleanup();
    REQUIRE(g->begin_edit("car_sedan", &err));
    REQUIRE(g->set_option("trim_sound_deadening", std::string("removed")).accepted);
    REQUIRE(g->save(&err));
    const auto no_deadening = g->prepare_drive("car_sedan");
    REQUIRE(no_deadening.ok);
    const rg::CabinAcoustics& t = *g->cabin_acoustics();
    CHECK(no_deadening.cabin.wind_db == Approx(t.parts.at("sound_deadening_sedan").wind_db));
    CHECK(no_deadening.cabin.tyre_db == Approx(t.parts.at("sound_deadening_sedan").tyre_db));
    CHECK(no_deadening.cabin.tyre_gain > 2.0);
    g->cleanup();
    // + carpets and door trim: the owner's fully stripped saloon
    REQUIRE(g->begin_edit("car_sedan", &err));
    REQUIRE(g->set_option("trim_carpets", std::string("removed")).accepted);
    REQUIRE(g->set_option("trim_door_trim", std::string("removed")).accepted);
    REQUIRE(g->save(&err));
    const auto bare = g->prepare_drive("car_sedan");
    REQUIRE(bare.ok);
    CHECK(bare.cabin.wind_db > 10.0);
    CHECK(bare.cabin.tyre_db > 10.0);
    CHECK(bare.cabin.wind_db > no_deadening.cabin.wind_db);
    // lightweight door cards keep 35 % of the loss
    g->cleanup();
    REQUIRE(g->begin_edit("car_sedan", &err));
    REQUIRE(g->set_option("trim_sound_deadening", std::string("stock")).accepted);
    REQUIRE(g->set_option("trim_carpets", std::string("stock")).accepted);
    REQUIRE(g->set_option("trim_door_trim", std::string("lightweight")).accepted);
    REQUIRE(g->save(&err));
    const auto light = g->prepare_drive("car_sedan");
    REQUIRE(light.ok);
    CHECK(light.cabin.wind_db == Approx(t.parts.at("door_trim_4door").wind_db * 0.65));
    g->cleanup();
    // the race preset of the RWD saloon strips the deadening: louder than the car it is made from
    const auto base = g->prepare_drive("car_sedan_rwd");
    const auto track = g->prepare_drive("car_sedan_rwd_track");
    REQUIRE(base.ok);
    REQUIRE(track.ok);
    CHECK(track.cabin_shell == base.cabin_shell);
    CHECK(track.cabin.wind_db == Approx(base.cabin.wind_db + t.parts.at("sound_deadening_sedan").wind_db));
    CHECK(track.cabin.tyre_db > base.cabin.tyre_db + 6.0);
    g->cleanup();
}

TEST_CASE("G3 a car with a folding top: the garage's roof switch changes the wind level", "[cabin_acoustics][garage]") {
    TempDirs d;
    std::string err;
    auto g = rg::Garage::open(config_for(d), &err);
    INFO(err);
    REQUIRE(g != nullptr);
    const auto open = g->prepare_drive("car_runabout");
    REQUIRE(open.ok);
    g->cleanup();
    REQUIRE(g->begin_edit("car_runabout", &err));
    REQUIRE(g->set_option("folding_top", true).accepted);
    REQUIRE(g->save(&err));
    const auto roofed = g->prepare_drive("car_runabout");
    REQUIRE(roofed.ok);
    CHECK(roofed.cabin.wind_db < open.cabin.wind_db - 3.0);
    CHECK(roofed.cabin.tyre_db == open.cabin.tyre_db);
    g->cleanup();
}

TEST_CASE("R1 the multiplier reaches the rendered wind and tyre signal, default 1.0 is bit-identical", "[cabin_acoustics][wind_noise][tyre_sound]") {
    rg::WindNoiseConfig wc;
    std::string err;
    REQUIRE(rg::parse_wind_noise_config(read_file(kRoot + "/data/controls/wind_noise.json"), wc, err));
    rg::WindNoise plain(wc, 5), explicit_one(wc, 5), doubled(wc, 5), quiet(wc, 5);
    explicit_one.set_cabin_gain(1.0);
    doubled.set_cabin_gain(2.0);
    quiet.set_cabin_gain(0.5);
    for (rg::WindNoise* w : {&plain, &explicit_one, &doubled, &quiet}) w->set_airspeed(kmh(120.0));
    const auto a = plain.render(8192, 0.7), b = explicit_one.render(8192, 0.7), c = doubled.render(8192, 0.7), q = quiet.render(8192, 0.7);
    CHECK(a == b);
    for (std::size_t i = 0; i < a.size(); ++i) {
        REQUIRE(c[i] == Approx(2.0f * a[i]).epsilon(1e-6));
        REQUIRE(q[i] == Approx(0.5f * a[i]).epsilon(1e-6));
    }
    // the factor comes after the caller's [0,1] clamp: a full-volume setting no longer caps a loud cabin
    rg::WindNoise full(wc, 5), full_loud(wc, 5);
    full_loud.set_cabin_gain(3.0);
    full.set_airspeed(kmh(120.0));
    full_loud.set_airspeed(kmh(120.0));
    CHECK(rms(full_loud.render(8192, 5.0)) == Approx(3.0 * rms(full.render(8192, 1.0))).epsilon(1e-5));
    // mix_into adds to every channel and scales the same way
    rg::WindNoise m1(wc, 5), m2(wc, 5);
    m2.set_cabin_gain(2.0);
    m1.set_airspeed(kmh(150.0));
    m2.set_airspeed(kmh(150.0));
    std::vector<float> b1(4 * 512, 0.0f), b2(4 * 512, 0.0f);
    m1.mix_into(b1.data(), 4, 512, 1.0);
    m2.mix_into(b2.data(), 4, 512, 1.0);
    for (std::size_t i = 0; i < b1.size(); ++i) REQUIRE(b2[i] == Approx(2.0f * b1[i]).epsilon(1e-6));
    // silly values: non-finite -> 1.0, clamped to [0, 64]
    rg::WindNoise odd(wc, 5);
    odd.set_cabin_gain(std::nan(""));
    CHECK(odd.cabin_gain() == 1.0);
    odd.set_cabin_gain(1e9);
    CHECK(odd.cabin_gain() == 64.0);
    odd.set_cabin_gain(-3.0);
    CHECK(odd.cabin_gain() == 0.0);

    // tyre layer: roll hiss on sealed asphalt AND a sliding wheel (squeal), whole layer scaled exactly
    rg::TyreRollConfig tc;
    REQUIRE(rg::parse_tyre_roll_config(read_file(kRoot + "/data/controls/tyre_sound.json"), tc, err));
    auto make = [&](float cabin) {
        auto squeal = std::make_shared<std::vector<std::int16_t>>(4800);
        for (std::size_t i = 0; i < squeal->size(); ++i) (*squeal)[i] = static_cast<std::int16_t>(4000.0 * std::sin(0.3 * double(i)));
        auto bank = std::make_unique<rg::TyreSoundBank>(4, 99, squeal, nullptr, tc);
        bank->set_cabin_gain(cabin);
        for (int w = 0; w < 4; ++w) {
            rg::TyreSoundInput in;
            in.speed = kmh(70.0);
            in.tread_speed = kmh(70.0);
            in.load_n = 4000.0;
            in.slip_angle = w < 2 ? 0.25 : 0.01; // the front pair scrubs
            in.slip_ratio = 0.02;
            in.fy = 3500.0;
            in.sealed = true;
            bank->update(w, in);
        }
        return bank;
    };
    auto t1 = make(1.0f), t2 = make(2.0f), t_default = make(1.0f);
    const auto o1 = t1->render(4096, 0.8f), o2 = t2->render(4096, 0.8f), od = t_default->render(4096, 0.8f);
    CHECK(o1 == od);
    REQUIRE(o1.size() == o2.size());
    bool any = false;
    for (std::size_t i = 0; i < o1.size(); ++i) {
        REQUIRE(o2[i] == 2.0f * o1[i]);
        any |= o1[i] != 0.0f;
    }
    CHECK(any);
    CHECK(t2->cabin_gain() == 2.0f);
}

TEST_CASE("P1 malformed cabin data is rejected", "[cabin_acoustics]") {
    const std::string good = read_file(kRoot + "/data/vehicles/cabin_acoustics.json");
    auto parse_err = [&](const std::string& text) {
        std::string err;
        const auto t = rg::parse_cabin_acoustics(text, "inline", &err);
        CHECK_FALSE(t.has_value());
        return err;
    };
    auto mutated = [&](auto&& edit) {
        auto j = nlohmann::json::parse(good);
        edit(j);
        return j.dump();
    };
    std::string err;
    REQUIRE(rg::parse_cabin_acoustics(good, "inline", &err).has_value());
    CHECK_THAT(parse_err("not json"), ContainsSubstring("not a JSON object"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["format"] = "rg.cabin_acoustics/2"; })), ContainsSubstring("rg.cabin_acoustics/1"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["surprise"] = 1; })), ContainsSubstring("unknown key"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["parts"]["carpets"]["source"] = "recalled from a brochure"; })), ContainsSubstring("tagged"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["parts"]["carpets"].erase("source"); })), ContainsSubstring("source"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["parts"]["carpets"]["tyre_db"] = -1.0; })), ContainsSubstring("dB values"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["parts"]["carpets"]["wind_db"] = "loud"; })), ContainsSubstring("numeric"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["parts"]["carpets"]["extra"] = 1; })), ContainsSubstring("unknown key"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["cabin_shells"]["open_tourer"]["wind_db"] = -99.0; })), ContainsSubstring("dB values"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["body_type_shell"]["sedan"] = "no_such_shell"; })), ContainsSubstring("no_such_shell"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["body_type_shell"] = nlohmann::json::object(); })), ContainsSubstring("body_type_shell"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["car_shell"]["cars"]["car_x"] = "no_such_shell"; })), ContainsSubstring("no_such_shell"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["reference"]["shell"] = "no_such_shell"; })), ContainsSubstring("reference.shell"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["reference"].erase("interior"); })), ContainsSubstring("reference.interior"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["reference"]["interior"]["audio"] = 3; })), ContainsSubstring("reference.interior"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["limits"]["max_gain_db"] = 99.0; })), ContainsSubstring("limits"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j["limits"]["min_gain_db"] = 3.0; })), ContainsSubstring("limits"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j.erase("cabin_shells"); })), ContainsSubstring("cabin_shells"));
    CHECK_THAT(parse_err(mutated([](auto& j) { j.erase("parts"); })), ContainsSubstring("parts"));
    std::string load_err;
    CHECK_FALSE(rg::load_cabin_acoustics(kRoot + "/data/vehicles/no_such_cabin_file.json", &load_err).has_value());
    CHECK_THAT(load_err, ContainsSubstring("cannot open"));
    // the garage refuses a table whose part is not in part_masses.json (a typo would silently be 0 dB)
    {
        TempDirs d;
        const std::string path = d.base + "/cabin.json";
        {
            auto j = nlohmann::json::parse(good);
            j["parts"]["carpetz"] = j["parts"]["carpets"];
            std::ofstream(path) << j.dump();
        }
        auto cfg = config_for(d);
        cfg.cabin_acoustics_path = path;
        std::string gerr;
        CHECK(rg::Garage::open(cfg, &gerr) == nullptr);
        CHECK_THAT(gerr, ContainsSubstring("carpetz"));
    }
}

TEST_CASE("D1 cabin level table of every catalog car", "[.][diag][cabin_acoustics]") {
    const auto t = shipped();
    const auto cat = shipped_catalog();
    for (const rg::CatalogEntry& e : cat.entries) {
        const rg::CabinLevels l = stock_levels(t, cat, e.id);
        std::printf("%-22s wind %+6.2f dB (x%.3f)  tyre %+6.2f dB (x%.3f)\n", e.id.c_str(), l.wind_db, l.wind_gain, l.tyre_db, l.tyre_gain);
    }
}

TEST_CASE("G4 the garage hands each car the profile of its fitted audio system", "[cabin_acoustics][garage][car_speakers]") {
    TempDirs d;
    std::string err;
    auto g = rg::Garage::open(config_for(d), &err);
    INFO(err);
    REQUIRE(g != nullptr);
    const auto hyper = g->prepare_drive("car_hyper"); // stock audio_basic
    REQUIRE(hyper.ok);
    REQUIRE(hyper.speakers.has_value());
    CHECK_FALSE(hyper.speakers->muted);
    CHECK_FALSE(hyper.speakers->is_flat());
    const double basic_hp = hyper.speakers->highpass_hz;
    g->cleanup();
    const auto sedan = g->prepare_drive("car_sedan"); // stock audio_system
    REQUIRE(sedan.speakers.has_value());
    CHECK(sedan.speakers->highpass_hz < basic_hp);
    g->cleanup();
    // the profile follows the FITTED part (G4a: sabotage = the catalog's stock part is used instead)
    REQUIRE(g->begin_edit("car_sedan", &err));
    REQUIRE(g->set_option("trim_audio", std::string("audio_hifi")).accepted);
    REQUIRE(g->save(&err));
    const auto hifi = g->prepare_drive("car_sedan");
    REQUIRE(hifi.ok);
    REQUIRE(hifi.speakers.has_value());
    CHECK(hifi.speakers->is_flat());
    g->cleanup();
    REQUIRE(g->begin_edit("car_sedan", &err));
    REQUIRE(g->set_option("trim_audio", std::string("removed")).accepted);
    REQUIRE(g->save(&err));
    const auto none = g->prepare_drive("car_sedan");
    REQUIRE(none.speakers.has_value());
    CHECK(none.speakers->muted);
    g->cleanup();
}
