// rg/field_weather_trend.h - the weather trend the default field look reads (fields plan F3b, docs/fields_plan.md 2.5).
// Owner, 2026-11-04: long-term weather trends should influence field colours more than the season does.
//
// A pure, deterministic function of (climate, seed, date): ps::field::DailyWeatherSource runs the climate's natural
// weather (rg::make_trend_climate: climate.json with its weather_statistics block) and gives per game day the
// precipitation, the FAO-56 reference evapotranspiration ET0 and the mean temperature. From those, per day:
//   - water30/water90: precipitation minus ET0 over the last 30 / 90 days (mm);
//   - gdd: degree days above WeatherTrendDesc::gdd_base_c since 1 January.
// Each is compared with the climate's own normal for that day of the year: the mean over normal_years synthetic years
// of the same climate run with fixed other seeds (so the normal depends on the climate only, never on the world seed).
// An ordinary year therefore looks like the plain season colours.
//   - water indices: tanh(anomaly / (scale x the normal's standard deviation)), -1 dry .. +1 wet;
//   - stage shift: the day of the year on which the normal reaches this year's degree days, minus today (a warm year
//     is ahead), weighted by gdd_window, plus -water_shift_days x the 90-day index weighted by water_window (a dry
//     summer ripens early), capped at +-max_shift_days. The stage date is made non-decreasing in time (a stage never
//     goes back): stage(d) = max over the last 2 x cap + 1 days of (day + shift), which is the running maximum over all
//     earlier days because no earlier day can lie more than the cap ahead;
//   - dryness: max(0, -water30 index) weighted by stress_window; the default look turns it into stress per look.
//
// Render-only and in no state hash. The player's weather menu does not feed it. The game year is mapped onto the
// trend's own synthetic years: year Y is trend year max(1, Y - kBaseYear); 29 February shares 28 February's weather.
// Thread safe: every query locks one mutex (the source and the memo are mutable caches). The normal is built on the
// first query (0.38 s of one core for 30 years, measured in the tests) and kept for the process, keyed by the climate.
// Engine-neutral.
#pragma once

#include "rg/crop_looks.h"
#include "rg/sky.h"

#include "ps/environment/climate_desc.h"

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ps::field {
class DailyWeatherSource;
}

namespace rg {

struct WeatherTrendDay {
    std::int64_t index = 0;          // trend day index (day 0 = 1 January of trend year 0)
    int doy = 1;                     // non-leap day of the year 1..365
    double water30_mm = 0, water90_mm = 0, gdd_c_days = 0;
    double water30_index = 0, water90_index = 0; // -1 dry .. +1 wet against the normal
    double gdd_shift_days = 0;       // ahead of the normal in days of normal growth (unweighted, uncapped)
    double raw_shift_days = 0;       // weighted, capped shift of this day alone
    double shift_days = 0;           // the applied shift (non-decreasing stage date), within +-max_shift_days
    CivilDate stage_date;            // the date the crop calendar is asked for: date + round(shift_days)
    double dryness = 0;              // 0..1
};

// The climate's normal per day of the year (index doy - 1).
struct WeatherTrendNormal {
    std::array<double, 365> gdd{}, water30{}, water30_sd{}, water90{}, water90_sd{};
};

class FieldWeatherTrend {
public:
    static constexpr int kBaseYear = 1990; // trend year 1 = 1991 [AS]; earlier game years reuse trend year 1

    // nullptr with a message when the climate cannot run its natural weather (no regimes) or the desc is unusable.
    // `climate_key` names the climate for the process-wide normal cache (callers pass a hash of their climate inputs;
    // the same key must always mean the same climate).
    static std::shared_ptr<const FieldWeatherTrend> create(const ps::environment::ClimateDesc& climate, std::uint64_t climate_key,
                                                           std::uint64_t seed, const WeatherTrendDesc& desc, std::string* error);
    ~FieldWeatherTrend();

    WeatherTrendDay day(const CivilDate& date) const;
    const WeatherTrendNormal& normal() const;     // builds it on first use
    const WeatherTrendDesc& desc() const { return desc_; }
    std::uint64_t seed() const { return seed_; }
    std::int64_t trend_index(const CivilDate& date) const;

    // Measurement (tests): seconds spent building the normal in this process for this climate (0 when cached).
    double normal_build_seconds() const;
    // Records computed by this trend's own source so far (the first-fill cost).
    std::int64_t records_computed() const;

    // Process-wide normal cache (tests): drop every cached normal.
    static void clear_normal_cache();

private:
    struct Raw {
        double water30 = 0, water90 = 0, gdd = 0;
    };
    FieldWeatherTrend(const ps::environment::ClimateDesc& climate, std::uint64_t climate_key, std::uint64_t seed, const WeatherTrendDesc& desc);
    const WeatherTrendNormal& normal_locked() const;
    Raw raw_locked(std::int64_t index) const;
    WeatherTrendDay raw_day_locked(std::int64_t index) const; // everything but shift_days/stage_date

    WeatherTrendDesc desc_;
    std::uint64_t climate_key_ = 0, seed_ = 0;
    std::unique_ptr<ps::environment::ClimateDesc> climate_;
    mutable std::mutex mutex_;
    mutable std::unique_ptr<ps::field::DailyWeatherSource> source_;
    mutable std::shared_ptr<const WeatherTrendNormal> normal_;
    mutable double normal_seconds_ = 0;
    mutable std::map<std::int64_t, WeatherTrendDay> memo_; // raw days by index
};

// The normal of a climate, computed directly (no cache): `years` synthetic years with the fixed normal seeds.
WeatherTrendNormal compute_weather_trend_normal(const ps::environment::ClimateDesc& climate, const WeatherTrendDesc& desc);

// The deterministic tanh the indices use (ps::math::exp; the same bits on every platform).
double trend_tanh(double x);

} // namespace rg
