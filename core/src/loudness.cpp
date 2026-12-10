#include "rg/loudness.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rg {

double loudness_gain_db(const LoudnessLaw& law, double lufs, double headroom_db) {
    if (!std::isfinite(lufs) || !std::isfinite(headroom_db)) return std::numeric_limits<double>::quiet_NaN();
    const double want = law.target_lufs - lufs;
    const double top = law.peak_ceiling_dbfs + headroom_db; // the boost that brings the peak exactly to the ceiling
    return std::clamp(std::min(want, top), law.min_gain_db, law.max_gain_db);
}

namespace {
constexpr double kPi = 3.14159265358979323846;
}

LoudnessMeter::LoudnessMeter(int sample_rate, int channels)
    : rate_(std::max(8000, sample_rate)), channels_(std::clamp(channels, 1, 2)) {
    // BS.1770 K-weighting, coefficients derived for any rate (the standard's 48 kHz values fall out at 48000).
    {   // stage 1: high shelf, +4 dB
        const double f0 = 1681.974450955533, G = 3.999843853973347, Q = 0.7071752369554196;
        const double K = std::tan(kPi * f0 / rate_);
        const double Vh = std::pow(10.0, G / 20.0), Vb = std::pow(Vh, 0.4996667741545416);
        const double a0 = 1.0 + K / Q + K * K;
        shelf_.b0 = (Vh + Vb * K / Q + K * K) / a0;
        shelf_.b1 = 2.0 * (K * K - Vh) / a0;
        shelf_.b2 = (Vh - Vb * K / Q + K * K) / a0;
        shelf_.a1 = 2.0 * (K * K - 1.0) / a0;
        shelf_.a2 = (1.0 - K / Q + K * K) / a0;
    }
    {   // stage 2: RLB high-pass
        const double f0 = 38.13547087602444, Q = 0.5003270373238773;
        const double K = std::tan(kPi * f0 / rate_);
        const double a0 = 1.0 + K / Q + K * K;
        hp_.b0 = 1.0; hp_.b1 = -2.0; hp_.b2 = 1.0;
        hp_.a1 = 2.0 * (K * K - 1.0) / a0;
        hp_.a2 = (1.0 - K / Q + K * K) / a0;
    }
    block_frames_ = static_cast<std::size_t>(std::llround(0.4 * rate_));
    hop_frames_ = static_cast<std::size_t>(std::llround(0.1 * rate_));
    sq_.assign(block_frames_ * static_cast<std::size_t>(channels_), 0.0);
}

void LoudnessMeter::add(const float* in, std::size_t frames) {
    for (std::size_t f = 0; f < frames; ++f) {
        double wsum = 0;
        for (int c = 0; c < channels_; ++c) {
            const double x = in[f * static_cast<std::size_t>(channels_) + static_cast<std::size_t>(c)];
            peak_ = std::max(peak_, std::fabs(x));
            // direct form II transposed, two stages
            double y = shelf_.b0 * x + shelf_.z1[c];
            shelf_.z1[c] = shelf_.b1 * x - shelf_.a1 * y + shelf_.z2[c];
            shelf_.z2[c] = shelf_.b2 * x - shelf_.a2 * y;
            const double w = y;
            y = hp_.b0 * w + hp_.z1[c];
            hp_.z1[c] = hp_.b1 * w - hp_.a1 * y + hp_.z2[c];
            hp_.z2[c] = hp_.b2 * w - hp_.a2 * y;
            double& slot = sq_[ring_pos_ * static_cast<std::size_t>(channels_) + static_cast<std::size_t>(c)];
            window_sum_[c] -= slot;
            slot = y * y;
            window_sum_[c] += slot;
            wsum += window_sum_[c];
        }
        ring_pos_ = (ring_pos_ + 1) % block_frames_;
        if (ring_fill_ < block_frames_) ++ring_fill_;
        if (++since_hop_ >= hop_frames_) {
            since_hop_ = 0;
            if (ring_fill_ >= block_frames_) block_ms_.push_back(std::max(0.0, wsum) / static_cast<double>(block_frames_)); // channel weights 1.0
        }
    }
}

double LoudnessMeter::integrated_lufs() const {
    auto lk = [](double ms) { return -0.691 + 10.0 * std::log10(ms); };
    std::vector<double> kept;
    for (double ms : block_ms_) if (ms > 0 && lk(ms) > -70.0) kept.push_back(ms);
    if (kept.empty()) return -std::numeric_limits<double>::infinity();
    double mean = 0;
    for (double ms : kept) mean += ms;
    mean /= static_cast<double>(kept.size());
    const double rel = lk(mean) - 10.0;
    double sum = 0;
    std::size_t n = 0;
    for (double ms : kept) if (lk(ms) > rel) { sum += ms; ++n; }
    if (n == 0) return -std::numeric_limits<double>::infinity();
    return lk(sum / static_cast<double>(n));
}

double LoudnessMeter::sample_peak_dbfs() const {
    return peak_ > 0 ? 20.0 * std::log10(peak_) : -std::numeric_limits<double>::infinity();
}

} // namespace rg
