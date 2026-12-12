// Loudness levelling of the radio (rg/loudness.h): the gain law and the BS.1770 meter.
// Recorded sabotages: L1 the peak cap removed (gain = target - lufs only) -> "a boost stops at the peak ceiling" fails;
// L2 attenuation clamped to 0 -> "loud tracks are turned down" fails; L3 K-weighting skipped -> the 1 kHz references still pass but
// the "bass is weighted down" case fails.
#include "rg/loudness.h"
#include "rg/radio_library.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <vector>

namespace {
std::vector<float> sine(double hz, double dbfs, double seconds, int rate, int channels) {
    const double a = std::pow(10.0, dbfs / 20.0);
    std::vector<float> v(static_cast<std::size_t>(seconds * rate) * static_cast<std::size_t>(channels));
    for (std::size_t i = 0; i < v.size() / static_cast<std::size_t>(channels); ++i)
        for (int c = 0; c < channels; ++c) v[i * static_cast<std::size_t>(channels) + static_cast<std::size_t>(c)] = static_cast<float>(a * std::sin(2.0 * 3.14159265358979 * hz * double(i) / rate));
    return v;
}
double measure(const std::vector<float>& v, int rate, int ch) {
    rg::LoudnessMeter m(rate, ch);
    m.add(v.data(), v.size() / static_cast<std::size_t>(ch));
    return m.integrated_lufs();
}
} // namespace

TEST_CASE("loudness: BS.1770 references (1 kHz sine at -20 dBFS)", "[loudness][radio]") {
    CHECK(measure(sine(1000, -20, 20, 48000, 1), 48000, 1) == Catch::Approx(-23.0).margin(0.1)); // mono: one channel, weight 1
    CHECK(measure(sine(1000, -20, 20, 48000, 2), 48000, 2) == Catch::Approx(-20.0).margin(0.1)); // stereo: two channels add 3 dB
    CHECK(measure(sine(1000, -20, 20, 44100, 2), 44100, 2) == Catch::Approx(-20.0).margin(0.1)); // other rates: derived coefficients
    CHECK(measure(sine(1000, -20, 20, 96000, 2), 96000, 2) == Catch::Approx(-20.0).margin(0.1));
    CHECK(measure(sine(1000, -23, 20, 48000, 2), 48000, 2) == Catch::Approx(-23.0).margin(0.1)); // the EBU reference
    // K-weighting: a 40 Hz tone at the same level reads quieter than 1 kHz (L3)
    CHECK(measure(sine(40, -20, 20, 48000, 2), 48000, 2) < -22.0);
}

TEST_CASE("loudness: gating, silence and peak", "[loudness][radio]") {
    // 10 s of tone, 10 s of near-silence: the quiet half is gated away, the result stays that of the tone
    auto v = sine(1000, -20, 10, 48000, 2);
    auto q = sine(1000, -80, 10, 48000, 2);
    v.insert(v.end(), q.begin(), q.end());
    CHECK(measure(v, 48000, 2) == Catch::Approx(-20.0).margin(0.1));
    const std::vector<float> zero(48000 * 4, 0.0F);
    CHECK(std::isinf(measure(zero, 48000, 2)));
    CHECK(std::isinf(measure(sine(1000, -20, 0.2, 48000, 2), 48000, 2))); // shorter than one 400 ms block: nothing to gate
    rg::LoudnessMeter m(48000, 2);
    const auto t = sine(1000, -6, 1, 48000, 2);
    m.add(t.data(), t.size() / 2);
    CHECK(m.sample_peak_dbfs() == Catch::Approx(-6.0).margin(0.02));
    CHECK(m.headroom_db() == Catch::Approx(6.0).margin(0.02));
    // one call or many give the same result
    rg::LoudnessMeter a(48000, 2), b(48000, 2);
    const auto s = sine(1000, -20, 3, 48000, 2);
    a.add(s.data(), s.size() / 2);
    for (std::size_t i = 0; i < s.size() / 2; i += 777) b.add(s.data() + i * 2, std::min<std::size_t>(777, s.size() / 2 - i));
    CHECK(a.integrated_lufs() == Catch::Approx(b.integrated_lufs()).margin(1e-9));
}

TEST_CASE("loudness: the gain law levels to the target and never boosts past the peak ceiling", "[loudness][radio]") {
    const rg::LoudnessLaw law; // -6 LUFS, 0 dBFS
    // attenuation: a loud track (-3 LUFS, peak -0.5 dBFS) is turned down by 3 dB (L2)
    CHECK(rg::loudness_gain_db(law, -3.0, 0.5) == Catch::Approx(-3.0));
    // boost with room: -10 LUFS, peak -8 dBFS -> +4 dB, the peak ends at -4 dBFS
    CHECK(rg::loudness_gain_db(law, -10.0, 8.0) == Catch::Approx(4.0));
    // boost capped: -14 LUFS would want +8 dB, but the peak is at -2 dBFS: only +2 (L1)
    CHECK(rg::loudness_gain_db(law, -14.0, 2.0) == Catch::Approx(2.0));
    // a track already at the ceiling cannot be boosted at all, a clipped-down one is attenuated by its own target
    CHECK(rg::loudness_gain_db(law, -12.0, 0.0) == Catch::Approx(0.0));
    // a custom ceiling
    rg::LoudnessLaw soft = law;
    soft.peak_ceiling_dbfs = -1.0;
    CHECK(rg::loudness_gain_db(soft, -14.0, 2.0) == Catch::Approx(1.0));
    // not measured: no gain at all (never a guess)
    CHECK(std::isnan(rg::loudness_gain_db(law, std::nan(""), 3.0)));
    CHECK(std::isnan(rg::loudness_gain_db(law, -10.0, std::nan(""))));
    // end to end: levelled then peak never above the ceiling
    for (double lufs = -30; lufs <= 0; lufs += 1.7)
        for (double head = 0; head <= 15; head += 1.3) {
            const double g = rg::loudness_gain_db(law, lufs, head);
            CHECK(g <= law.target_lufs - lufs + 1e-9);
            CHECK(-head + g <= law.peak_ceiling_dbfs + 1e-9);
        }
}

TEST_CASE("loudness: the shipped query table uses -6 LUFS / 0 dBFS and the service level pair", "[loudness][radio]") {
    std::string err;
    auto q = rg::load_radio_query_table(std::string(RG_SOURCE_DIR) + "/data/radio/mood_queries.json", &err);
    INFO(err);
    REQUIRE(q);
    CHECK(q->law().target_lufs == -6.0);
    CHECK(q->law().peak_ceiling_dbfs == 0.0);
    // a service row: level = [lufs, ceiling lufs]; a track without a measurement has no gain
    auto lib = rg::parse_service_library(R"({"fields":["title","root","path","level"],"songs":[["A","m","a.opus",[-12.5,-9.0]],["B","m","b.opus",null]]})", &err);
    REQUIRE(lib);
    REQUIRE(lib->tracks.size() == 2);
    CHECK(lib->tracks[0].level_lufs == -12.5);
    CHECK(lib->tracks[0].level_ceiling_lufs == -9.0);
    CHECK(rg::loudness_gain_db(q->law(), lib->tracks[0].level_lufs, lib->tracks[0].level_ceiling_lufs - lib->tracks[0].level_lufs) == Catch::Approx(3.5)); // capped by the peak (-6.5 would be 6.5)
    CHECK(std::isnan(lib->tracks[1].level_lufs));
}
