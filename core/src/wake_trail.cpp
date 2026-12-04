// wake_trail.cpp - rg/wake_trail.h.
#include "rg/wake_trail.h"

#include <algorithm>
#include <cmath>

namespace rg {

namespace {
double sq(double v) { return v * v; }
constexpr double kMinSpeed = 0.5; // physics_sim: a wind-relative source slower than this makes no wake
}

void WakeTrail::configure(int capacity) {
    ring_.assign(static_cast<std::size_t>(std::max(capacity, 4)), Sample{});
    clear();
}

void WakeTrail::clear() {
    count_ = 0;
    newest_ = 0;
    active_ = false;
    id_ = 0;
    touched_ = false;
}

void WakeTrail::update(const WakeInput& in, double spacing_m, double time_s) {
    desc_ = in.desc;
    // The ring must cover the wake length whatever the configured spacing.
    const double need = in.desc.length_m / static_cast<double>(ring_.size() - 3);
    const double spacing = std::max(spacing_m, need);
    const bool fresh = !active_ || id_ != in.id;
    if (fresh) {
        count_ = 0;
        newest_ = 0;
        id_ = in.id;
        active_ = true;
    } else if (count_ > 0 && (in.position - at(0).pos).length() > 4.0 * std::max(in.desc.length_m, 1.0)) {
        count_ = 0; // a teleport (relocation, floating origin glitch): the old trail is meaningless
    }
    head_pos_ = in.position;
    head_vel_ = in.velocity;
    head_t_ = time_s;
    touched_ = true;
    if (count_ == 0 || (in.position - at(0).pos).length() >= spacing) {
        newest_ = (newest_ + 1) % ring_.size();
        ring_[newest_] = Sample{in.position, in.velocity, time_s};
        if (count_ < ring_.size()) ++count_;
    }
}

void WakeTrail::accumulate(const ps::Vec3& p, const ps::Vec3& wind, double now_s, ps::Vec3& entrained, double& weight,
                           double& turb_complement) const {
    if (!active_ || desc_.length_m <= 0.0) return;
    const double L = desc_.length_m;
    const double reach = L + desc_.radius_m + desc_.expansion * L;
    if ((p - head_pos_).length_squared() > reach * reach) return;

    // Nearest point of the polyline head -> s0 -> s1 -> ... within the wake length.
    double best_lat2 = 1e300, best_d = 0.0, best_t = 0.0;
    ps::Vec3 best_vel{};
    double cum = 0.0;
    ps::Vec3 a = head_pos_, va = head_vel_;
    double ta = head_t_;
    for (std::size_t i = 0; i <= count_ && cum < L; ++i) {
        ps::Vec3 b;
        ps::Vec3 vb;
        double tb;
        if (i < count_) {
            const Sample& s = at(i);
            b = s.pos; vb = s.vel; tb = s.t;
        } else {
            break;
        }
        const ps::Vec3 ab = b - a;
        const double len2 = ab.length_squared();
        const double len = std::sqrt(len2);
        double u = len2 > 1e-18 ? std::clamp(dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
        const ps::Vec3 q = a + ab * u;
        const double lat2 = (p - q).length_squared();
        if (lat2 < best_lat2) {
            best_lat2 = lat2;
            best_d = cum + u * len;
            best_vel = va + (vb - va) * u;
            best_t = ta + (tb - ta) * u;
        }
        cum += len;
        a = b; va = vb; ta = tb;
    }
    if (best_lat2 >= 1e299) return;
    const ps::Vec3 v = best_vel - wind;
    const double speed = v.length();
    if (speed < kMinSpeed) return;
    const double distance = best_d;
    if (distance <= 0.0 || distance >= L) return;
    const double radius = desc_.radius_m + desc_.expansion * distance;
    const double radial = std::sqrt(best_lat2) / radius;
    if (radial >= 1.0) return;
    const double age = std::max(0.0, now_s - best_t);
    const double age_max = L / std::max(best_vel.length(), kMinSpeed); // the air was left where the CAR was: ground speed, not wind-relative
    if (age >= age_max) return;
    const double onset = std::min(1.0, distance / desc_.radius_m);
    const double shape = sq(1.0 - sq(radial)) * (1.0 - distance / L) * (1.0 - age / age_max) * onset * onset * (3.0 - 2.0 * onset);
    const double strength = desc_.deficit * shape;
    entrained += v * strength;
    weight += strength;
    turb_complement *= 1.0 - desc_.turbulence * shape;
}

WakeField::WakeField(const WakeFieldConfig& cfg) : cfg_(cfg) {
    trails_.resize(static_cast<std::size_t>(std::max(cfg.max_trails, 1)));
    for (WakeTrail& t : trails_) t.configure(cfg.max_samples);
}

void WakeField::update(std::span<const WakeInput> sources, double time_s) {
    time_s_ = time_s;
    for (WakeTrail& t : trails_) t.touched_ = false;
    for (const WakeInput& in : sources) {
        if (in.id == 0) continue;
        WakeTrail* slot = nullptr;
        for (WakeTrail& t : trails_)
            if (t.active_ && t.id_ == in.id) { slot = &t; break; }
        if (!slot)
            for (WakeTrail& t : trails_)
                if (!t.active_) { slot = &t; break; }
        if (!slot) continue; // more cars than trails: the caller sends the nearest first
        slot->update(in, cfg_.spacing_m, time_s);
    }
    for (WakeTrail& t : trails_)
        if (t.active_ && !t.touched_) t.clear();
}

ps::aero::AirSample WakeField::sample(const ps::Vec3& p, const ps::Vec3& wind, std::uint64_t exclude_id) const {
    ps::Vec3 entrained{};
    double weight = 0.0, turb_c = 1.0;
    for (const WakeTrail& t : trails_) {
        if (!t.active_ || (exclude_id != 0 && t.id_ == exclude_id)) continue;
        t.accumulate(p, wind, time_s_, entrained, weight, turb_c);
    }
    return {wind + entrained / std::max(1.0, weight / 0.75), 1.0 - turb_c};
}

std::size_t WakeField::active_trails() const {
    std::size_t n = 0;
    for (const WakeTrail& t : trails_) n += t.active_ ? 1 : 0;
    return n;
}

const WakeTrail* WakeField::find(std::uint64_t id) const {
    for (const WakeTrail& t : trails_)
        if (t.active_ && t.id_ == id) return &t;
    return nullptr;
}

} // namespace rg
