// rg/smoke_sim.h - the tyre smoke puff simulation (S1, RACE-17). Engine-neutral, presentation only, no Godot, no physics write.
// The Godot side uploads the density grid (rg/smoke_grid.h) and draws it; an Unreal port reuses this file.
//
// A puff has position, velocity, radius, mass, age and tint. Emission comes from the existing law (rg/tyre_smoke.h: rate, colour,
// zone placement, exit speed), at the contact patch, carrying the wheel's ground speed. Motion per step:
//   - drag toward the local air velocity: the weather wind plus the cars' wake with history (rg/wake_trail.h);
//   - buoyancy rise_mps2 x exp(-age / buoyancy_decay_s) (the plume cools);
//   - curl-noise turbulence (divergence free, so the cloud billows instead of jittering) scaled by the sampled wake turbulence;
//   - growth: the radius follows the size curve, the MASS stays constant (the cloud gets thinner), only the last fade_out_s thins it out.
// Collision: ground (height callback), every nearby car's body box / hull (slides along it), the static world (SDF), and every
// car's cabin box (a puff inside one is REMOVED). All of it with fixed pools: nothing allocates per frame.
#pragma once

#include "rg/smoke_collision.h"
#include "rg/tyre_smoke.h"
#include "rg/wake_trail.h"

#include <cstdint>
#include <span>
#include <vector>

namespace rg {

struct SmokePuff {
    ps::Vec3 pos{}, vel{};
    float radius = 0, radius0 = 0, radius1 = 0; // now, at birth, at the end of life
    float mass = 0, mass0 = 0;
    float age = 0, life = 0;
    float opacity = 0;
    float tint[3] = {1, 1, 1};
    std::uint16_t car = 0; // the emitting car's slot (the density grid groups by it)
    bool alive = false;
};

// One wheel's emission request for this frame.
struct SmokeEmitSpec {
    std::uint16_t car = 0;
    ps::Vec3 position{};       // contact patch centre
    ps::Vec3 lateral_axis{};   // unit, across the tread
    double tread_half_width_m = 0.1;
    ps::Vec3 velocity{};       // the patch's ground velocity (world)
    ps::Vec3 up{0, 0, 1};
    TyreSmokeOutput out;       // from TyreSmokeWheel::update
};

// Per-wheel emission remainder (carry the fractional particles across frames).
struct SmokeEmitterState {
    double carry = 0;
};

struct SmokeStepInputs {
    double time_s = 0;
    ps::Vec3 wind{};
    const WakeField* wake = nullptr;
    std::span<const SmokeCarCollider> cars;
    SmokeGround ground;
    const SmokeSdf* sdf = nullptr;
};

struct SmokeStats {
    std::uint32_t alive = 0, emitted = 0, dropped_pool_full = 0, removed_cabin = 0, removed_age = 0, collided = 0;
    double mass = 0;
};

class SmokeSim {
public:
    // `capacity` puffs, fixed for the life of the object: the scene budget (TyreSmokeConfig::scene_particle_budget).
    SmokeSim(const TyreSmokeConfig& cfg, std::size_t capacity, std::uint64_t seed = 1);
    void clear();
    // Spawns puffs for one wheel this frame; returns how many. Never exceeds the pool (counted in dropped_pool_full) or the budget.
    int emit(const SmokeEmitSpec& spec, SmokeEmitterState& state, double dt_s);
    // Adds one puff directly (tests, bursts). False when the pool is full.
    bool spawn(const SmokePuff& puff);
    void step(double dt_s, const SmokeStepInputs& in);
    [[nodiscard]] std::span<const SmokePuff> puffs() const { return puffs_; } // the whole pool; check `alive`
    [[nodiscard]] const SmokeStats& stats() const { return stats_; }
    [[nodiscard]] double total_mass() const;
    [[nodiscard]] std::size_t alive() const { return alive_; }
    [[nodiscard]] std::size_t capacity() const { return puffs_.size(); }
    // The curl-noise field (test hook): velocity at p, time t, unit amplitude.
    [[nodiscard]] static ps::Vec3 curl_noise(const ps::Vec3& p, double t, double scale_m, double time_s);

private:
    double rand01();
    const TyreSmokeConfig cfg_;
    std::vector<SmokePuff> puffs_;
    std::size_t alive_ = 0, next_free_ = 0;
    std::uint64_t rng_;
    SmokeStats stats_;
};

} // namespace rg
