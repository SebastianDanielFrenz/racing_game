// field_weather_trend.cpp - see rg/field_weather_trend.h.
#include "rg/field_weather_trend.h"

#include "ps/field/weather_record.h"
#include "ps/math/transcendental.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <cmath>

namespace rg {
namespace {

constexpr int kYearDays = 365;
constexpr int kSmoothHalfDays = 7;       // the normal's water mean and variance: circular +-7 day mean [AS]
constexpr double kMinSdMm = 1.0;         // floor on the normal's standard deviation [AS]
constexpr std::uint64_t kNormalSeedBase = 0x7472656e645f6e6full; // "trend_no": the normal's seeds, fixed

std::uint64_t splitmix64(std::uint64_t x) {
    x += 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
}

bool leap_year(int y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }

int nonleap_doy(const CivilDate& d) {
    int doy = day_of_year(d);
    if (leap_year(d.year) && doy >= 60) doy -= 1;
    return doy;
}

// Precipitation minus ET0 and degree days of one record.
double water_of(const ps::field::DailyWeather& r) { return r.precip_mm() - r.et0_mm; }
double gdd_of(const ps::field::DailyWeather& r, double base) { return std::max(0.0, r.tmean_c - base); }

// Trailing sums over the source for day index i (>= 89): water over 30 and 90 days, degree days since 1 January.
void trailing(ps::field::DailyWeatherSource& src, std::int64_t i, double base, double& w30, double& w90, double& gdd) {
    w30 = 0;
    w90 = 0;
    for (std::int64_t k = 0; k < 90; ++k) {
        const double w = water_of(src.record(i - k));
        w90 += w;
        if (k < 30) w30 += w;
    }
    gdd = 0;
    const std::int64_t jan1 = i - i % kYearDays;
    for (std::int64_t j = jan1; j <= i; ++j) gdd += gdd_of(src.record(j), base);
}

void smooth_circular(std::array<double, kYearDays>& v) {
    std::array<double, kYearDays> out{};
    for (int d = 0; d < kYearDays; ++d) {
        double s = 0;
        for (int k = -kSmoothHalfDays; k <= kSmoothHalfDays; ++k) s += v[static_cast<std::size_t>((d + k + kYearDays) % kYearDays)];
        out[static_cast<std::size_t>(d)] = s / (2 * kSmoothHalfDays + 1);
    }
    v = out;
}

std::mutex& cache_mutex() {
    static std::mutex m;
    return m;
}
std::map<std::uint64_t, std::shared_ptr<const WeatherTrendNormal>>& normal_cache() {
    static std::map<std::uint64_t, std::shared_ptr<const WeatherTrendNormal>> c;
    return c;
}

std::uint64_t mix_key(std::uint64_t key, double v) {
    std::uint64_t bits = 0;
    static_assert(sizeof bits == sizeof v);
    std::memcpy(&bits, &v, sizeof bits);
    return splitmix64(key ^ bits);
}

} // namespace

double trend_tanh(double x) {
    if (x > 20) return 1;
    if (x < -20) return -1;
    return 1.0 - 2.0 / (ps::math::exp(2.0 * x) + 1.0);
}

WeatherTrendNormal compute_weather_trend_normal(const ps::environment::ClimateDesc& climate, const WeatherTrendDesc& desc) {
    WeatherTrendNormal n;
    std::array<double, kYearDays> m30{}, q30{}, m90{}, q90{};
    const int years = desc.normal_years;
    for (int y = 0; y < years; ++y) {
        ps::field::DailyWeatherSource src(climate, splitmix64(kNormalSeedBase + static_cast<std::uint64_t>(y)));
        src.prefetch(kYearDays - 89, 2 * kYearDays - 1);
        // Year 1 of each run (year 0 gives the windows their history), summed incrementally.
        double gdd = 0;
        for (int d = 0; d < kYearDays; ++d) {
            const std::int64_t i = kYearDays + d;
            double w30 = 0, w90 = 0;
            for (std::int64_t k = 0; k < 90; ++k) {
                const double w = water_of(src.record(i - k));
                w90 += w;
                if (k < 30) w30 += w;
            }
            gdd += gdd_of(src.record(i), desc.gdd_base_c);
            const auto u = static_cast<std::size_t>(d);
            n.gdd[u] += gdd;
            m30[u] += w30;
            q30[u] += w30 * w30;
            m90[u] += w90;
            q90[u] += w90 * w90;
        }
    }
    const double inv = 1.0 / years;
    std::array<double, kYearDays> v30{}, v90{};
    for (std::size_t u = 0; u < kYearDays; ++u) {
        n.gdd[u] *= inv;
        m30[u] *= inv;
        m90[u] *= inv;
        // Sample variance (n - 1).
        v30[u] = std::max(0.0, (q30[u] - years * m30[u] * m30[u]) / (years - 1));
        v90[u] = std::max(0.0, (q90[u] - years * m90[u] * m90[u]) / (years - 1));
    }
    smooth_circular(m30);
    smooth_circular(m90);
    smooth_circular(v30);
    smooth_circular(v90);
    for (std::size_t u = 0; u < kYearDays; ++u) {
        n.water30[u] = m30[u];
        n.water90[u] = m90[u];
        n.water30_sd[u] = std::max(kMinSdMm, std::sqrt(v30[u]));
        n.water90_sd[u] = std::max(kMinSdMm, std::sqrt(v90[u]));
    }
    return n;
}

std::shared_ptr<const FieldWeatherTrend> FieldWeatherTrend::create(const ps::environment::ClimateDesc& climate, std::uint64_t climate_key,
                                                                   std::uint64_t seed, const WeatherTrendDesc& desc, std::string* error) {
    const auto bad = [&](const std::string& what) -> std::shared_ptr<const FieldWeatherTrend> {
        if (error) *error = "field weather trend: " + what;
        return nullptr;
    };
    if (desc.normal_years < 2) return bad("normal_years must be at least 2");
    try {
        ps::field::DailyWeatherSource probe(climate, seed);
        (void)probe.record(0);
    } catch (const std::exception& e) {
        return bad(e.what());
    }
    std::uint64_t key = mix_key(climate_key, desc.gdd_base_c);
    key = mix_key(key, static_cast<double>(desc.normal_years));
    return std::shared_ptr<const FieldWeatherTrend>(new FieldWeatherTrend(climate, key, seed, desc));
}

FieldWeatherTrend::FieldWeatherTrend(const ps::environment::ClimateDesc& climate, std::uint64_t climate_key, std::uint64_t seed,
                                     const WeatherTrendDesc& desc)
    : desc_(desc), climate_key_(climate_key), seed_(seed), climate_(std::make_unique<ps::environment::ClimateDesc>(climate)),
      source_(std::make_unique<ps::field::DailyWeatherSource>(climate, seed)) {}

FieldWeatherTrend::~FieldWeatherTrend() = default;

void FieldWeatherTrend::clear_normal_cache() {
    std::lock_guard<std::mutex> lock(cache_mutex());
    normal_cache().clear();
}

const WeatherTrendNormal& FieldWeatherTrend::normal() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return normal_locked();
}

const WeatherTrendNormal& FieldWeatherTrend::normal_locked() const {
    if (normal_) return *normal_;
    {
        std::lock_guard<std::mutex> lock(cache_mutex());
        const auto it = normal_cache().find(climate_key_);
        if (it != normal_cache().end()) normal_ = it->second;
    }
    if (!normal_) {
        const auto t0 = std::chrono::steady_clock::now();
        auto n = std::make_shared<const WeatherTrendNormal>(compute_weather_trend_normal(*climate_, desc_));
        normal_seconds_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::lock_guard<std::mutex> lock(cache_mutex());
        normal_ = normal_cache().emplace(climate_key_, std::move(n)).first->second;
    }
    return *normal_;
}

double FieldWeatherTrend::normal_build_seconds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return normal_seconds_;
}

std::int64_t FieldWeatherTrend::records_computed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return source_->computed_count();
}

std::int64_t FieldWeatherTrend::trend_index(const CivilDate& date) const {
    const int year = std::max(1, date.year - kBaseYear);
    return static_cast<std::int64_t>(year) * kYearDays + (nonleap_doy(date) - 1);
}

WeatherTrendDay FieldWeatherTrend::raw_day_locked(std::int64_t index) const {
    if (const auto it = memo_.find(index); it != memo_.end()) return it->second;
    const WeatherTrendNormal& n = normal_locked();
    WeatherTrendDay t;
    t.index = index;
    const auto u = static_cast<std::size_t>(index % kYearDays);
    t.doy = static_cast<int>(u) + 1;
    trailing(*source_, index, desc_.gdd_base_c, t.water30_mm, t.water90_mm, t.gdd_c_days);
    t.water30_index = trend_tanh((t.water30_mm - n.water30[u]) / (desc_.water30_scale_sd * n.water30_sd[u]));
    t.water90_index = trend_tanh((t.water90_mm - n.water90[u]) / (desc_.water90_scale_sd * n.water90_sd[u]));
    // The day of the normal year with this year's degree days (linear between days), minus today.
    double x = 0;
    const double g = t.gdd_c_days;
    if (g >= n.gdd[kYearDays - 1]) {
        x = kYearDays - 1;
    } else if (g > n.gdd[0]) {
        const auto it = std::lower_bound(n.gdd.begin(), n.gdd.end(), g); // first day with normal >= g, index >= 1
        const auto m = static_cast<std::size_t>(it - n.gdd.begin());
        x = static_cast<double>(m - 1) + (g - n.gdd[m - 1]) / (n.gdd[m] - n.gdd[m - 1]);
    }
    t.gdd_shift_days = x - static_cast<double>(u);
    const double doy = t.doy;
    const double s = trend_window_weight(desc_.gdd_window, doy) * t.gdd_shift_days -
                     trend_window_weight(desc_.water_window, doy) * desc_.water_shift_days * t.water90_index;
    t.raw_shift_days = std::clamp(s, -desc_.max_shift_days, desc_.max_shift_days);
    t.dryness = trend_window_weight(desc_.stress_window, doy) * std::max(0.0, -t.water30_index);
    memo_.emplace(index, t);
    return t;
}

WeatherTrendDay FieldWeatherTrend::day(const CivilDate& date) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::int64_t i = trend_index(date);
    WeatherTrendDay t = raw_day_locked(i);
    // Non-decreasing stage date: the maximum of (day + raw shift) over the last 2 x cap + 1 days equals the running
    // maximum over all earlier days, since an earlier day lies at most `cap` ahead of itself.
    const auto back = static_cast<std::int64_t>(std::ceil(2.0 * desc_.max_shift_days));
    double stage = static_cast<double>(i) + t.raw_shift_days;
    for (std::int64_t j = i - back; j < i; ++j) stage = std::max(stage, static_cast<double>(j) + raw_day_locked(j).raw_shift_days);
    t.shift_days = stage - static_cast<double>(i);
    t.stage_date = add_days(date, static_cast<int>(std::lround(t.shift_days)));
    return t;
}

} // namespace rg
