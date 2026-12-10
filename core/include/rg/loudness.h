#pragma once
// Loudness levelling for the radio (owner 2026-12-11: "every track is levelled to -6 LUFS unless that loses precision", i.e. a
// boost never takes the peak above 0 dBFS). Engine-neutral.
//  - loudness_gain_db: the per-track gain law, gain = min(target - LUFS, ceiling_dbfs - peak_dbfs). Attenuation is always allowed
//    (the pipeline is float, nothing is lost); a boost stops where the peak reaches the ceiling.
//  - LoudnessMeter: ITU-R BS.1770-4 integrated loudness (K-weighting, 400 ms blocks at 75 % overlap, -70 LUFS absolute gate,
//    -10 LU relative gate) plus the sample peak, on interleaved float PCM of 1 or 2 channels at any sample rate.
#include <cstddef>
#include <vector>

namespace rg {

struct LoudnessLaw {
    double target_lufs = -6.0;
    double peak_ceiling_dbfs = 0.0;
    double min_gain_db = -60.0, max_gain_db = 40.0; // sanity clamp only
};

// `headroom_db` = ceiling distance of the track's peak: -peak_dbfs for a measured sample peak (a service gives lufs + headroom as its
// "ceiling"). NaN inputs (an unmeasured track) return NaN: no guessed gain.
double loudness_gain_db(const LoudnessLaw& law, double lufs, double headroom_db);

class LoudnessMeter {
public:
    LoudnessMeter(int sample_rate, int channels);
    // Interleaved samples (`frames` x channels).
    void add(const float* interleaved, std::size_t frames);
    // Integrated loudness in LUFS; -infinity when nothing passes the gates (silence / too short).
    double integrated_lufs() const;
    double sample_peak() const { return peak_; }          // linear, absolute
    double sample_peak_dbfs() const;                      // -infinity for silence
    double headroom_db() const { return -sample_peak_dbfs(); }

private:
    struct Biquad { double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1[2] = {0, 0}, z2[2] = {0, 0}; };
    int rate_, channels_;
    Biquad shelf_, hp_;
    std::size_t block_frames_, hop_frames_;
    std::vector<std::vector<double>> ring_; // per channel: squared K-weighted samples of the current window
    std::size_t ring_fill_ = 0, since_hop_ = 0;
    std::vector<double> block_ms_; // mean-square sum over channels, per 400 ms block
    double peak_ = 0;
    std::vector<double> sq_; // running squared samples (ring) per channel
    std::size_t ring_pos_ = 0;
    double window_sum_[2] = {0, 0};
};

} // namespace rg
