// rg/wake_trail.h - a wake with history (tyre smoke S1, RACE-17). physics_sim's ps::aero::sample_air cone has no memory: it
// always points along the car's CURRENT velocity. A smoke cloud behind a drifting car must follow the path the car DROVE.
// Every car therefore keeps a fixed ring buffer of trail samples (position, velocity, time), one per `trail_spacing_m`, and
// the air velocity at a point is entrainment along the velocity the car had at the NEAREST trail segment.
//
// The law is physics_sim's cone with the trail as the axis (same WakeDesc numbers: radius, expansion, deficit, turbulence):
//   d      = arc length along the trail from the car to the point nearest to p      (physics: distance along -v)
//   radial = lateral distance to the trail / (radius_m + expansion d)
//   shape  = (1 - radial^2)^2 (1 - d/L) (1 - age/age_max) onset^2 (3 - 2 onset),  age_max = L / ground speed at that sample
// On a straight run at constant speed age = d / speed, so (1-d/L)(1-age/age_max) = (1-d/L)^2 and the result equals
// sample_air (test "wake trail: a straight run matches ps::aero::sample_air"). On a curve the air stays where the car left
// it and ages with TIME, and a car that slowed down leaves older air than d/L alone says. The physics drafting is untouched
// (a physics wake with history would move hashes - a separate physics_sim item).
//
// Fixed capacity: everything is allocated in the constructor; update() and sample() never allocate.
#pragma once

#include "ps/aero/aerodynamics.h"

#include <cstdint>
#include <span>
#include <vector>

namespace rg {

struct WakeInput {
    std::uint64_t id = 0; // stable car id (0 is the "none" id)
    ps::Vec3 position{}, velocity{};
    ps::aero::WakeDesc desc;
};

class WakeTrail {
public:
    void configure(int capacity);
    void clear();
    // Called once per frame with the car's current state. Pushes a sample when the car has moved `spacing_m`.
    void update(const WakeInput& in, double spacing_m, double time_s);
    // Adds this trail's entrainment at p to the accumulators (same combination rule as sample_air).
    void accumulate(const ps::Vec3& p, const ps::Vec3& wind, double now_s, ps::Vec3& entrained, double& weight, double& turb_complement) const;
    [[nodiscard]] bool active() const { return active_; }
    [[nodiscard]] std::uint64_t id() const { return id_; }
    [[nodiscard]] std::size_t samples() const { return count_; }
    [[nodiscard]] const ps::Vec3& head() const { return head_pos_; }

private:
    struct Sample { ps::Vec3 pos, vel; double t = 0; };
    [[nodiscard]] const Sample& at(std::size_t i) const { return ring_[(newest_ + ring_.size() - i) % ring_.size()]; }
    std::vector<Sample> ring_;
    std::size_t newest_ = 0, count_ = 0;
    std::uint64_t id_ = 0;
    bool active_ = false;
    ps::aero::WakeDesc desc_;
    ps::Vec3 head_pos_{}, head_vel_{};
    double head_t_ = 0;
    bool touched_ = false; // set by update, cleared by the field's sweep
    friend class WakeField;
};

struct WakeFieldConfig {
    double spacing_m = 0.5;
    int max_samples = 160;
    int max_trails = 24;
};

// All trails of the scene. update() maps the frame's sources onto trails by id (a new id takes a free slot, a source that
// is gone frees its slot), pushes samples; sample() answers the air velocity and turbulence at a point.
class WakeField {
public:
    explicit WakeField(const WakeFieldConfig& cfg);
    void update(std::span<const WakeInput> sources, double time_s);
    [[nodiscard]] ps::aero::AirSample sample(const ps::Vec3& p, const ps::Vec3& wind, std::uint64_t exclude_id = 0) const;
    [[nodiscard]] std::size_t active_trails() const;
    [[nodiscard]] const WakeTrail* find(std::uint64_t id) const;
    [[nodiscard]] double time() const { return time_s_; }

private:
    WakeFieldConfig cfg_;
    std::vector<WakeTrail> trails_;
    double time_s_ = 0;
};

} // namespace rg
