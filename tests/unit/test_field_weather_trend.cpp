// The field weather trend (fields plan F3b, docs/fields_plan.md 2.5): climate.json's natural weather, the anomaly
// against the climate's normal, the stage shift and the dryness, and how DefaultFieldLooks uses them.
//
// Recorded sabotages (each made the named case fail, then reverted):
//   T1 field_weather_trend.cpp raw_day_locked memoises by day of the year, not by day index -> "pure function of the date"
//   T2 field_weather_trend.cpp the water indices compare the absolute sums (normal mean 0)     -> "an ordinary year sits on the normal"
//   T3 field_weather_trend.cpp day() uses the day's own raw shift (no running maximum)        -> "the stage date never goes back"
//   T4 field_weather_trend.cpp the water shift has the wrong sign (+ water_shift x index)     -> "a dry summer ripens earlier and browns"
//   T5 field_looks.cpp DefaultFieldLooks asks the calendar for the real date                  -> "the default look follows the stage date"
//   T6 climate.cpp make_physics_climate also adds the statistics                             -> "the session climate has no natural weather"
//   T7 field_streamer.cpp publish leaves grass_dryness at 0                                  -> "the streamer publishes the day's grass dryness"
#include "rg/climate.h"
#include "rg/crop_looks.h"
#include "rg/crops.h"
#include "rg/field_looks.h"
#include "rg/field_streamer.h"
#include "rg/field_weather_trend.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace {

constexpr double kLat = 50.1109, kLon = 8.6821;
const std::string kRoot = RG_SOURCE_DIR;

const rg::ClimateConfig& climate_config() {
    static const auto c = [] {
        std::string err;
        auto v = rg::load_climate_config(kRoot + "/data/world/climate.json", &err);
        INFO(err);
        REQUIRE(v);
        return *v;
    }();
    return c;
}

std::shared_ptr<const rg::CropLooks> looks() {
    static const auto l = [] {
        std::string err;
        auto v = rg::load_crop_looks(kRoot + "/data/world/crop_looks.json", &err);
        INFO(err);
        REQUIRE(v);
        return std::make_shared<const rg::CropLooks>(std::move(*v));
    }();
    return l;
}

std::shared_ptr<const rg::CropConfig> crops() {
    static const auto c = [] {
        std::string err;
        auto v = rg::load_crop_config(kRoot + "/data/world/crops.json", &err);
        INFO(err);
        REQUIRE(v);
        return std::make_shared<const rg::CropConfig>(std::move(*v));
    }();
    return c;
}

std::shared_ptr<const rg::FieldWeatherTrend> make_trend(std::uint64_t seed) {
    std::string err;
    const auto climate = rg::make_trend_climate(climate_config(), kLat, kLon, &err);
    INFO(err);
    REQUIRE(climate);
    REQUIRE(looks()->weather_trend);
    auto t = rg::FieldWeatherTrend::create(*climate, 0x52474d41494eull, seed, *looks()->weather_trend, &err);
    INFO(err);
    REQUIRE(t);
    return t;
}

rg::CivilDate date(int y, int m, int d) { return rg::CivilDate{y, m, d}; }

bool same(const rg::WeatherTrendDay& a, const rg::WeatherTrendDay& b) {
    return a.index == b.index && a.water30_mm == b.water30_mm && a.water90_mm == b.water90_mm && a.gdd_c_days == b.gdd_c_days &&
           a.water30_index == b.water30_index && a.water90_index == b.water90_index && a.shift_days == b.shift_days &&
           a.dryness == b.dryness && a.stage_date.year == b.stage_date.year && a.stage_date.month == b.stage_date.month &&
           a.stage_date.day == b.stage_date.day;
}

} // namespace

TEST_CASE("field trend: the session climate has no natural weather, the trend climate has it in every month", "[fields][field_trend]") {
    const auto& c = climate_config();
    REQUIRE_FALSE(c.weather_statistics_json.empty());
    std::string err;
    const auto session = rg::make_physics_climate(c, kLat, kLon, &err);
    REQUIRE(session);
    for (const auto& s : session->seasons) CHECK_FALSE(s.weather);
    const auto trend = rg::make_trend_climate(c, kLat, kLon, &err);
    INFO(err);
    REQUIRE(trend);
    REQUIRE(trend->seasons.size() == 12);
    for (const auto& s : trend->seasons) CHECK(s.weather);
    rg::ClimateConfig none = c;
    none.weather_statistics_json.clear();
    CHECK_FALSE(rg::make_trend_climate(none, kLat, kLon, &err));
}

TEST_CASE("field trend: the deterministic tanh matches the library one", "[fields][field_trend]") {
    for (double x = -6; x <= 6; x += 0.25) CHECK(std::abs(rg::trend_tanh(x) - std::tanh(x)) < 1e-12);
    CHECK(rg::trend_tanh(50) == 1.0);
    CHECK(rg::trend_tanh(-50) == -1.0);
}

TEST_CASE("field trend: pure function of the date", "[fields][field_trend]") {
    const auto a = make_trend(7);
    const auto b = make_trend(7);
    // a walks forward through two years; b is asked the same dates backwards and out of order.
    std::vector<rg::CivilDate> dates;
    for (rg::CivilDate d = date(2025, 1, 1); d.year < 2027; d = rg::add_days(d, 9)) dates.push_back(d);
    std::vector<rg::WeatherTrendDay> fwd;
    for (const auto& d : dates) fwd.push_back(a->day(d));
    (void)b->day(date(2031, 7, 1));
    for (std::size_t i = dates.size(); i-- > 0;) CHECK(same(b->day(dates[i]), fwd[i]));
    // A different trend seed is a different weather history.
    const auto c = make_trend(8);
    int differ = 0;
    for (std::size_t i = 0; i < dates.size(); ++i) differ += c->day(dates[i]).water30_mm != fwd[i].water30_mm;
    CHECK(differ > static_cast<int>(dates.size()) / 2);
}

TEST_CASE("field trend: an ordinary year sits on the normal", "[fields][field_trend]") {
    // Over 30 trend years the July indices average near 0 and spread both ways; the normal's own degree days at the
    // end of the year match the climate's warmth (Frankfurt: about 1900-2400 K d above 5 C, DWD 1991-2020 [C]).
    const auto t = make_trend(3);
    double sum30 = 0, sum90 = 0;
    int dry = 0, wet = 0;
    const int years = 30;
    for (int y = 0; y < years; ++y) {
        const auto d = t->day(date(2000 + y, 7, 15));
        sum30 += d.water30_index;
        sum90 += d.water90_index;
        dry += d.water90_index < -0.5;
        wet += d.water90_index > 0.5;
    }
    INFO("mean30 " << sum30 / years << " mean90 " << sum90 / years << " dry " << dry << " wet " << wet);
    CHECK(std::abs(sum30 / years) < 0.3);
    CHECK(std::abs(sum90 / years) < 0.3);
    CHECK(dry >= 2);
    CHECK(wet >= 2);
    const auto& n = t->normal();
    INFO("normal degree days at 31 Dec " << n.gdd[364]);
    CHECK(n.gdd[364] > 1500);
    CHECK(n.gdd[364] < 2800);
    for (std::size_t i = 1; i < 365; ++i) CHECK(n.gdd[i] >= n.gdd[i - 1]);
}

TEST_CASE("field trend: the stage date never goes back", "[fields][field_trend]") {
    const auto t = make_trend(5);
    const double cap = t->desc().max_shift_days;
    rg::CivilDate prev_stage = t->day(date(2019, 12, 31)).stage_date;
    double max_abs = 0;
    for (rg::CivilDate d = date(2020, 1, 1); d.year < 2026; d = rg::add_days(d, 1)) {
        const auto x = t->day(d);
        INFO(d.year << "-" << d.month << "-" << d.day);
        CHECK(std::abs(x.shift_days) <= cap);
        max_abs = std::max(max_abs, std::abs(x.shift_days));
        // stage dates compare as days since an epoch
        const double diff = rg::julian_day(x.stage_date, 0) - rg::julian_day(prev_stage, 0);
        CHECK(diff >= 0);
        prev_stage = x.stage_date;
    }
    CHECK(max_abs > 2); // the trend does move stages
}

TEST_CASE("field trend: a dry summer ripens earlier and browns", "[fields][field_trend]") {
    const auto t = make_trend(11);
    int dry_year = 0, wet_year = 0;
    double dry_i = 2, wet_i = -2;
    for (int y = 2000; y < 2030; ++y) {
        const double i = t->day(date(y, 7, 20)).water90_index;
        if (i < dry_i) dry_i = i, dry_year = y;
        if (i > wet_i) wet_i = i, wet_year = y;
    }
    const auto dry = t->day(date(dry_year, 7, 20));
    const auto wet = t->day(date(wet_year, 7, 20));
    INFO("dry " << dry_year << " w90 " << dry.water90_index << " shift " << dry.shift_days << " dryness " << dry.dryness);
    INFO("wet " << wet_year << " w90 " << wet.water90_index << " shift " << wet.shift_days << " dryness " << wet.dryness);
    CHECK(dry.water90_index < -0.5);
    CHECK(wet.water90_index > 0.5);
    CHECK(dry.shift_days > wet.shift_days + 5);
    CHECK(wet.dryness == 0);
    // The 30-day index is not always as dry as the 90-day one; at least one of the driest year's summer days is.
    double max_dry = 0;
    for (int k = 0; k < 60; ++k) max_dry = std::max(max_dry, t->day(rg::add_days(date(dry_year, 6, 20), k)).dryness);
    CHECK(max_dry > 0.3);
}

TEST_CASE("field trend: the default look follows the stage date and the dryness", "[fields][field_trend]") {
    const auto t = make_trend(11);
    std::string err;
    const auto plain = rg::DefaultFieldLooks::create(crops(), looks(), &err);
    const auto trended = rg::DefaultFieldLooks::create(crops(), looks(), &err, t);
    REQUIRE(plain);
    REQUIRE(trended);
    rg::FieldInfo f;
    f.land_use = "farmland";
    int moved = 0, stressed = 0, checked = 0;
    float orchard_stress = -1, maize_stress = -1;
    for (int y = 2000; y < 2030; ++y) {
        const rg::CivilDate d = date(y, 7, 25);
        const auto td = t->day(d);
        for (std::uint64_t id = 1; id <= 40; ++id) {
            f.key.g2m_id = id * 7919;
            rg::FieldAppearance a, b;
            REQUIRE(trended->appearance(f, d, a));
            REQUIRE(plain->appearance(f, td.stage_date, b));
            // The trended look on d is the plain look on the stage date, plus stress.
            CHECK(a.look_id == b.look_id);
            CHECK(a.bbch == b.bbch);
            CHECK(a.rough == b.rough);
            REQUIRE(plain->appearance(f, d, b));
            moved += a.bbch != b.bbch;
            if (a.look_id != 0) {
                ++checked;
                stressed += a.stress > 0;
                CHECK(a.stress <= static_cast<float>(td.dryness) + 1e-6f);
            }
        }
        if (td.dryness > 0.3 && orchard_stress < 0) {
            rg::FieldInfo o;
            o.land_use = "orchard";
            o.key.g2m_id = 99;
            rg::FieldAppearance a;
            REQUIRE(trended->appearance(o, d, a));
            orchard_stress = a.stress;
            o.crop_tag = "maize";
            o.land_use = "farmland";
            REQUIRE(trended->appearance(o, d, a));
            maize_stress = a.stress;
        }
    }
    INFO("moved " << moved << " stressed " << stressed << " of " << checked);
    CHECK(moved > 0);
    CHECK(stressed > 0);
    REQUIRE(orchard_stress >= 0);
    CHECK(orchard_stress < maize_stress);
}

TEST_CASE("field trend: the streamer publishes the day's grass dryness", "[fields][field_trend]") {
    const auto t = make_trend(1);
    std::string err;
    auto chain = std::make_shared<rg::FieldLookChain>();
    auto source = rg::DefaultFieldLooks::create(crops(), looks(), &err, t);
    REQUIRE(source);
    chain->push_back(std::move(source));
    const rg::FieldTileFetch empty = [](const g2m::TileKey&) { return std::make_shared<const g2m::FieldTile>(); };
    const auto run = [&](std::shared_ptr<const rg::FieldWeatherTrend> trend, const rg::CivilDate& d) {
        rg::FieldStreamerConfig cfg;
        cfg.reach_m = 100.0;
        cfg.trend = std::move(trend);
        auto board = std::make_shared<rg::FieldColourBoard>();
        rg::FieldStreamer s(cfg, g2m::geo::UtmZone{32}, empty, chain, looks(), board);
        s.set_focus(476'000.0, 5'550'000.0);
        s.set_day(d);
        for (int i = 0; i < 20 && s.pending(); ++i) s.step();
        REQUIRE(board->version() > 0);
        return board->current();
    };
    // Seed 1: 2018 is a dry summer, 2026 a wet one (the [.][diag] year table).
    const rg::CivilDate dry = date(2018, 7, 20), wet = date(2026, 7, 20);
    const auto sd = run(t, dry);
    const auto td = t->day(dry);
    CHECK(sd->grass_dryness == std::clamp(td.dryness * looks()->weather_trend->grass_dryness, 0.0, 1.0));
    CHECK(sd->grass_dryness > 0.5);
    CHECK(sd->trend_shift_days == td.shift_days);
    CHECK(sd->trend_water30_index == td.water30_index);
    CHECK(run(t, wet)->grass_dryness == 0.0);
    CHECK(run(nullptr, dry)->grass_dryness == 0.0);
}

TEST_CASE("field trend: the look table's weather_trend block is checked", "[fields][field_trend]") {
    const auto text = [] {
        std::ifstream in(kRoot + "/data/world/crop_looks.json", std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), {});
    }();
    const auto dir = std::filesystem::temp_directory_path() / "rg_field_trend_loader";
    std::filesystem::create_directories(dir);
    const auto load = [&](const std::string& from, const std::string& to) {
        std::string t = text;
        const auto at = t.find(from);
        REQUIRE(at != std::string::npos);
        t.replace(at, from.size(), to);
        const auto p = dir / "crop_looks.json";
        std::ofstream(p, std::ios::binary) << t;
        std::string err;
        const auto v = rg::load_crop_looks(p.string(), &err);
        return v ? std::string() : err;
    };
    CHECK(load("\"vineyard\": 0.2", "\"vinyard\": 0.2").find("no look called") != std::string::npos);
    CHECK(load("[150, 180, 250, 280]", "[150, 120, 250, 280]").find("ascending") != std::string::npos);
    CHECK(load("\"grass_dryness\": 1.0", "\"grass_dryness\": 1.0, \"lush\": 1").find("unknown key") != std::string::npos);
    CHECK(load("  \"weather_trend\": \"fields plan", "  \"weather_trend_x\": \"fields plan").find("no source for \"weather_trend\"") !=
          std::string::npos);
    std::filesystem::remove_all(dir);
}

TEST_CASE("field trend: cost of the normal, the first fill and a day", "[.][diag][fields][field_trend]") {
    rg::FieldWeatherTrend::clear_normal_cache();
    const auto t = make_trend(1);
    const auto t0 = std::chrono::steady_clock::now();
    (void)t->normal();
    const auto t1 = std::chrono::steady_clock::now();
    (void)t->day(date(2026, 6, 1));
    const auto t2 = std::chrono::steady_clock::now();
    const auto before = t->records_computed();
    rg::CivilDate d = date(2026, 6, 2);
    const int days = 60;
    for (int k = 0; k < days; ++k, d = rg::add_days(d, 1)) (void)t->day(d);
    const auto t3 = std::chrono::steady_clock::now();
    const auto s = [](auto a, auto b) { return std::chrono::duration<double>(b - a).count(); };
    std::printf("normal %.3f s, first day (fill) %.3f ms (%lld records), next days %.3f ms each (%lld records)\n", s(t0, t1),
                1e3 * s(t1, t2), static_cast<long long>(before), 1e3 * s(t2, t3) / days,
                static_cast<long long>(t->records_computed() - before));
}

TEST_CASE("field trend: year table", "[.][diag][field_trend_table]") {
    std::string err;
    const auto t = make_trend(climate_config().seed);
    std::printf("world seed %llu\nyear   w30(Jul20) w90   shift  dry   | w90(Aug15) shift dry | gddshift(May1) shift\n",
                static_cast<unsigned long long>(climate_config().seed));
    for (int y = 2015; y <= 2035; ++y) {
        const auto a = t->day(date(y, 7, 20));
        const auto b = t->day(date(y, 8, 15));
        const auto c = t->day(date(y, 5, 1));
        std::printf("%d  %+.2f %+.2f %+6.1f %.2f | %+.2f %+6.1f %.2f | %+6.1f %+6.1f\n", y, a.water30_index, a.water90_index, a.shift_days,
                    a.dryness, b.water90_index, b.shift_days, b.dryness, c.gdd_shift_days, c.shift_days);
    }
}

TEST_CASE("field trend: raw sums against the normal", "[.][diag][field_trend_raw]") {
    const auto t = make_trend(1);
    const auto& n = t->normal();
    const std::size_t u = 200; // 20 Jul
    std::printf("normal Jul20: w30 %.1f sd %.1f  w90 %.1f sd %.1f\n", n.water30[u], n.water30_sd[u], n.water90[u], n.water90_sd[u]);
    for (int y = 1992; y <= 2050; y += 2) {
        const auto a = t->day(date(y, 7, 20));
        std::printf("%d w30 %7.1f w90 %7.1f\n", y, a.water30_mm, a.water90_mm);
    }
}

TEST_CASE("field trend: seed and year bias", "[.][diag][field_trend_bias]") {
    for (std::uint64_t seed : {1ull, 2ull, 3ull, 4ull, 1000ull, 0x7472656e645f6e6full}) {
        const auto t = make_trend(seed);
        double early = 0, late = 0, q = 0;
        for (int y = 1991; y < 2001; ++y) early += t->day(date(y, 7, 20)).water30_mm;
        for (int y = 2010; y < 2040; ++y) {
            const double w = t->day(date(y, 7, 20)).water30_mm;
            late += w;
            q += w * w;
        }
        const double m = late / 30;
        std::printf("seed %llu: years 1-10 %.1f  years 20-49 %.1f sd %.1f\n", static_cast<unsigned long long>(seed), early / 10, m,
                    std::sqrt(q / 30 - m * m));
    }
}
