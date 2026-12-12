// smoke_sim.cpp - rg/smoke_sim.h.
#include "rg/smoke_sim.h"

#include <algorithm>
#include <cmath>

namespace rg {

namespace {
constexpr double kPi = 3.14159265358979323846;
double sq_reach(const SmokeCarCollider& c) { const double r = c.bound_radius + 1.0; return r * r; }
}

SmokeSim::SmokeSim(const TyreSmokeConfig& cfg, std::size_t capacity, std::uint64_t seed)
    : cfg_(cfg), puffs_(std::max<std::size_t>(capacity, 1)), rng_(seed * 0x9E3779B97F4A7C15ull + 1) {}

void SmokeSim::clear() {
    for (SmokePuff& p : puffs_) p.alive = false;
    alive_ = 0;
    next_free_ = 0;
    stats_ = {};
}

double SmokeSim::rand01() {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 7;
    rng_ ^= rng_ << 17;
    return static_cast<double>(rng_ >> 11) * (1.0 / 9007199254740992.0);
}

bool SmokeSim::spawn(const SmokePuff& puff) {
    if (alive_ >= puffs_.size()) {
        ++stats_.dropped_pool_full;
        return false;
    }
    std::size_t i = next_free_;
    for (std::size_t n = 0; n < puffs_.size(); ++n, i = (i + 1) % puffs_.size())
        if (!puffs_[i].alive) break;
    puffs_[i] = puff;
    puffs_[i].alive = true;
    puffs_[i].mass0 = puff.mass0 > 0 ? puff.mass0 : puff.mass;
    next_free_ = (i + 1) % puffs_.size();
    ++alive_;
    ++stats_.emitted;
    return true;
}

int SmokeSim::emit(const SmokeEmitSpec& spec, SmokeEmitterState& state, double dt_s) {
    const TyreSmokeOutput& o = spec.out;
    if (o.rate_per_s <= 0.0) { state.carry = 0.0; return 0; }
    state.carry += o.rate_per_s * dt_s;
    const int want = static_cast<int>(state.carry);
    state.carry -= want;
    int made = 0;
    const double half_angle = cfg_.exit_spread_deg * kPi / 180.0;
    const ps::Vec3 fwd = spec.velocity.length() > 1e-6 ? spec.velocity.normalized() : ps::Vec3{};
    for (int n = 0; n < want; ++n) {
        SmokePuff p;
        const double lat = (o.lateral_centre + (rand01() * 2.0 - 1.0) * o.lateral_half) * spec.tread_half_width_m;
        p.pos = spec.position + spec.lateral_axis * lat + spec.up * (cfg_.size_start_m * 0.5 * o.size_scale);
        // Exit velocity: part of the patch's ground speed, in a cone about the travel direction, plus a little up.
        const double a = rand01() * 2.0 * kPi, r = std::sqrt(rand01()) * std::tan(half_angle);
        const ps::Vec3 side = cross(fwd, spec.up).normalized();
        ps::Vec3 dir = (fwd + side * (r * std::cos(a)) + spec.up * (r * std::sin(a))).normalized();
        if (dir.length_squared() < 0.5) dir = spec.up;
        p.vel = dir * o.exit_speed_mps;
        p.radius0 = static_cast<float>(cfg_.size_start_m * 0.5 * o.size_scale);
        p.radius1 = static_cast<float>(cfg_.size_end_m * 0.5 * o.size_scale);
        p.radius = p.radius0;
        p.opacity = static_cast<float>(o.opacity);
        p.mass = p.mass0 = static_cast<float>(cfg_.puff_mass_per_opacity * o.opacity);
        p.life = static_cast<float>(cfg_.lifetime_s * (0.85 + 0.15 * rand01()) /* never above lifetime_s: pool x lifetime bounds the cloud */);
        for (int c = 0; c < 3; ++c) p.tint[c] = static_cast<float>(o.rgb[c]);
        p.car = spec.car;
        if (spawn(p)) ++made;
    }
    return made;
}

double SmokeSim::total_mass() const {
    double m = 0.0;
    for (const SmokePuff& p : puffs_)
        if (p.alive) m += p.mass;
    return m;
}

// A divergence-free field: the curl of a vector potential built from sinusoids at two scales.
ps::Vec3 SmokeSim::curl_noise(const ps::Vec3& p, double t, double scale_m, double time_s) {
    const double k = 2.0 * kPi / std::max(scale_m, 1e-3);
    const double w = 2.0 * kPi / std::max(time_s, 1e-3);
    ps::Vec3 out{};
    for (int o = 0; o < 2; ++o) {
        const double kk = k * (o == 0 ? 1.0 : 2.3), amp = o == 0 ? 1.0 : 0.45, ph = w * t * (o == 0 ? 1.0 : 1.7) + 1.3 * o;
        // A = (sin(ky*y + kz*z + a), sin(kz*z + kx*x + b), sin(kx*x + ky*y + c)) with detuned wavenumbers.
        const double kx = kk * 1.0, ky = kk * 0.83, kz = kk * 1.17;
        const double cx = std::cos(ky * p.y + kz * p.z + ph), cy = std::cos(kz * p.z + kx * p.x + ph * 0.7 + 2.0), cz = std::cos(kx * p.x + ky * p.y + ph * 1.3 + 4.0);
        // curl A = (dAz/dy - dAy/dz, dAx/dz - dAz/dx, dAy/dx - dAx/dy)
        out += ps::Vec3{ky * cz - kz * cy, kz * cx - kx * cz, kx * cy - ky * cx} * (amp / kk);
    }
    return out;
}

void SmokeSim::step(double dt_s, const SmokeStepInputs& in) {
    const double dt = std::clamp(dt_s, 0.0, 0.1);
    SmokeStats s;
    s.dropped_pool_full = stats_.dropped_pool_full;
    s.emitted = stats_.emitted;
    s.removed_cabin = stats_.removed_cabin;
    s.removed_age = stats_.removed_age;
    s.collided = stats_.collided;
    const double drag_k = 1.0 - std::exp(-cfg_.drag_per_s * dt);
    const double vmax = cfg_.max_puff_speed_mps;
    for (SmokePuff& p : puffs_) {
        if (!p.alive) continue;
        p.age += static_cast<float>(dt);
        if (p.age >= p.life) {
            p.alive = false;
            --alive_;
            ++s.removed_age;
            continue;
        }
        const double u = p.age / p.life;
        // growth with constant mass; thinning only in the last fade_out_s
        const double grow = (1.0 - std::exp(-3.0 * u)) / (1.0 - std::exp(-3.0));
        p.radius = static_cast<float>(p.radius0 + (p.radius1 - p.radius0) * grow);
        const double left = p.life - p.age;
        p.mass = cfg_.fade_out_s > 0.0 && left < cfg_.fade_out_s ? static_cast<float>(p.mass0 * left / cfg_.fade_out_s) : p.mass0;

        // air: wind + wake with history, plus the curl turbulence
        ps::aero::AirSample air{in.wind, 0.0};
        if (in.wake) air = in.wake->sample(p.pos, in.wind);
        const double turb = std::clamp(cfg_.curl_base_turbulence + air.turbulence, 0.0, 1.0);
        const ps::Vec3 eddy = curl_noise(p.pos, in.time_s, cfg_.curl_scale_m * (0.5 + 0.5 * p.radius), cfg_.curl_time_s) * (cfg_.curl_amplitude_mps * turb);
        const ps::Vec3 target = air.wind_world + eddy;
        p.vel += (target - p.vel) * drag_k;
        p.vel.z += cfg_.rise_mps2 * std::exp(-p.age / cfg_.buoyancy_decay_s) * dt;
        const double sp = p.vel.length();
        if (sp > vmax) p.vel *= vmax / sp;
        p.pos += p.vel * dt;

        const double rc = std::min(p.radius * cfg_.collision_radius_fraction, cfg_.collision_radius_max_m);
        bool removed = false;
        // cabin: any car, own or foreign
        for (const SmokeCarCollider& car : in.cars) {
            if (!car.has_cabin) continue;
            const double dd = (p.pos - car.pose.position).length_squared();
            if (dd > sq_reach(car)) continue;
            if (car.in_cabin(p.pos, cfg_.cabin_margin_m)) { removed = true; break; }
        }
        if (removed) {
            p.alive = false;
            --alive_;
            ++s.removed_cabin;
            continue;
        }
        auto slide = [&](const ps::Vec3& n, double penetration) {
            p.pos += n * penetration;
            const double vn = dot(p.vel, n);
            if (vn < 0.0) {
                const ps::Vec3 vt = p.vel - n * vn;
                p.vel = vt * (1.0 - cfg_.collision_friction) - n * (vn * cfg_.collision_bounce);
            }
            ++s.collided;
        };
        if (in.ground.valid()) {
            const double g = in.ground.eval(p.pos.x, p.pos.y);
            if (p.pos.z - rc < g) slide(in.ground.normal(p.pos.x, p.pos.y), g + rc - p.pos.z > 0 ? (g + rc - p.pos.z) : 0.0);
        }
        for (const SmokeCarCollider& car : in.cars) {
            const ps::Vec3 d = p.pos - car.pose.position;
            const double reach = car.bound_radius + rc + 0.5;
            if (d.length_squared() > reach * reach) continue;
            ps::Vec3 n{};
            const double dist = car.distance(p.pos, &n) - rc;
            if (dist < 0.0) slide(n, -dist);
        }
        if (in.sdf && in.sdf->valid() && !in.sdf->all_clear() && in.sdf->contains(p.pos)) {
            ps::Vec3 n{};
            const double dist = in.sdf->sample(p.pos, &n) - rc;
            if (dist < 0.0) slide(n, -dist);
        }
        ++s.alive;
        s.mass += p.mass;
    }
    s.alive = static_cast<std::uint32_t>(alive_);
    stats_ = s;
}

} // namespace rg
