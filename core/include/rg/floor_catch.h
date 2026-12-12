// rg/floor_catch.h - catches a car that has fallen out of the world (RACE-18: driving from baked ground into a tile
// with no height data leaves NoData holes without collision; the old FallDetector measures against the terrain
// height, which is FLT_MAX there, so it never fired). Engine-neutral, pure decision logic, allocation-free after
// construction; the Session feeds it once per tick and acts on the result.
//
// Rule: while the chassis has no wheel contact for >= no_contact_s AND is more than drop_m below the z of the last
// grounded sample, it is "out of the world". The answer is the pose it had rewind_s before it last touched ground
// (so it is placed on the road, not on the very edge of the hole); the caller relocates the car there at rest.
// After a catch the guard stays disarmed until a wheel touches ground again.
// Thresholds live in the world config (physics.floor_catch), never here.
#pragma once

#include <array>
#include <cstddef>
#include <optional>

namespace rg {

struct FloorCatchConfig {
    bool enabled = true;
    double drop_m = 40.0;       // metres below the last grounded z
    double no_contact_s = 1.0;  // seconds without any wheel contact
    double rewind_s = 2.0;      // placed back this far before the last grounded sample
    double sample_s = 0.25;     // grounded history sampling period
};

struct FloorCatchPose {
    double x = 0.0, y = 0.0, yaw_rad = 0.0;
};

class FloorCatch {
public:
    explicit FloorCatch(const FloorCatchConfig& cfg = {}) : cfg_(cfg) {}

    // time_s: sim time. Returns the pose to relocate to on the tick the car is caught, else nullopt.
    std::optional<FloorCatchPose> update(double time_s, double x, double y, double z, double yaw_rad, bool any_contact) {
        if (!cfg_.enabled) return std::nullopt;
        if (any_contact) {
            armed_ = true;
            last_contact_t_ = time_s;
            last_contact_z_ = z;
            have_ground_ = true;
            if (count_ == 0 || time_s - newest().t >= cfg_.sample_s) push({time_s, x, y, yaw_rad});
            return std::nullopt;
        }
        if (!armed_ || !have_ground_) return std::nullopt;
        if (time_s - last_contact_t_ < cfg_.no_contact_s) return std::nullopt;
        if (!(z < last_contact_z_ - cfg_.drop_m)) return std::nullopt;
        armed_ = false;
        const double want = last_contact_t_ - cfg_.rewind_s;
        const Sample* pick = &oldest();
        for (std::size_t i = 0; i < count_; ++i) {
            const Sample& s = at(i);
            if (s.t <= want) pick = &s;
        }
        return FloorCatchPose{pick->x, pick->y, pick->yaw};
    }

    [[nodiscard]] double last_grounded_z() const { return last_contact_z_; }
    [[nodiscard]] bool armed() const { return armed_; }

private:
    struct Sample {
        double t = 0.0, x = 0.0, y = 0.0, yaw = 0.0;
    };
    static constexpr std::size_t kCap = 64; // 16 s of history at the default sampling period
    void push(const Sample& s) {
        buf_[(head_ + count_) % kCap] = s;
        if (count_ < kCap) ++count_;
        else head_ = (head_ + 1) % kCap;
    }
    const Sample& at(std::size_t i) const { return buf_[(head_ + i) % kCap]; }
    const Sample& oldest() const { return at(0); }
    const Sample& newest() const { return at(count_ - 1); }

    FloorCatchConfig cfg_;
    std::array<Sample, kCap> buf_{};
    std::size_t head_ = 0, count_ = 0;
    bool armed_ = true, have_ground_ = false;
    double last_contact_t_ = 0.0, last_contact_z_ = 0.0;
};

} // namespace rg
