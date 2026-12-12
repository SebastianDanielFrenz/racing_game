// smoke_collision.cpp - rg/smoke_collision.h.
#include "rg/smoke_collision.h"

#include "rg/building_footprints.h"
#include "json_util.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace rg {

namespace {

double sq(double v) { return v * v; }

std::vector<ps::Vec3> fibonacci_dirs(int n) {
    std::vector<ps::Vec3> d(static_cast<std::size_t>(n));
    const double golden = 3.14159265358979323846 * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < n; ++i) {
        const double z = 1.0 - 2.0 * (i + 0.5) / n;
        const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
        d[static_cast<std::size_t>(i)] = {r * std::cos(golden * i), r * std::sin(golden * i), z};
    }
    return d;
}

// Distance from p to an AABB (0 inside).
double aabb_distance(const ps::Vec3& p, const ps::Vec3& lo, const ps::Vec3& hi) {
    const double dx = std::max({lo.x - p.x, 0.0, p.x - hi.x});
    const double dy = std::max({lo.y - p.y, 0.0, p.y - hi.y});
    const double dz = std::max({lo.z - p.z, 0.0, p.z - hi.z});
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// Signed distance to a box (centre c, half h) of a point p in the box's frame; outward normal.
double box_distance(const ps::Vec3& p, const SmokeBodyBox& b, ps::Vec3* normal) {
    const ps::Vec3 l = p - b.centre;
    const double qx = std::abs(l.x) - b.half.x, qy = std::abs(l.y) - b.half.y, qz = std::abs(l.z) - b.half.z;
    const double ox = std::max(qx, 0.0), oy = std::max(qy, 0.0), oz = std::max(qz, 0.0);
    const double outside = std::sqrt(ox * ox + oy * oy + oz * oz);
    if (outside > 0.0) {
        if (normal) *normal = ps::Vec3{l.x < 0 ? -ox : ox, l.y < 0 ? -oy : oy, l.z < 0 ? -oz : oz} / outside;
        return outside;
    }
    const double m = std::max({qx, qy, qz});
    if (normal) {
        if (m == qx) *normal = {l.x < 0 ? -1.0 : 1.0, 0, 0};
        else if (m == qy) *normal = {0, l.y < 0 ? -1.0 : 1.0, 0};
        else *normal = {0, 0, l.z < 0 ? -1.0 : 1.0};
    }
    return m;
}

} // namespace

ps::Vec3 SmokeGround::normal(double x, double y, double h) const {
    const double dx = (eval(x + h, y) - eval(x - h, y)) / (2 * h);
    const double dy = (eval(x, y + h) - eval(x, y - h)) / (2 * h);
    return ps::Vec3{-dx, -dy, 1.0}.normalized();
}

// ---------------------------------------------------------------- hull

SmokeHull make_smoke_hull(const std::vector<std::vector<ps::Vec3>>& pieces, int directions) {
    SmokeHull h;
    h.dirs = fibonacci_dirs(std::max(directions, 12));
    for (const auto& pts : pieces) {
        if (pts.empty()) continue;
        SmokeHull::Piece p;
        p.lo = p.hi = pts.front();
        p.h.assign(h.dirs.size(), -1e30f);
        for (const ps::Vec3& q : pts) {
            p.lo = {std::min(p.lo.x, q.x), std::min(p.lo.y, q.y), std::min(p.lo.z, q.z)};
            p.hi = {std::max(p.hi.x, q.x), std::max(p.hi.y, q.y), std::max(p.hi.z, q.z)};
            for (std::size_t i = 0; i < h.dirs.size(); ++i) p.h[i] = std::max(p.h[i], static_cast<float>(dot(h.dirs[i], q)));
        }
        h.pieces.push_back(std::move(p));
    }
    return h;
}

std::optional<SmokeHull> load_smoke_hull_json(const std::string& path, int directions, std::string* err) {
    auto fail = [&](const std::string& m) -> std::optional<SmokeHull> {
        if (err) *err = path + ": " + m;
        return std::nullopt;
    };
    const auto text = detail::read_text_file(path);
    if (!text) return fail("cannot read");
    const auto doc = detail::parse_json(*text);
    if (!doc || !doc->is_object()) return fail("not a JSON object");
    const auto it = doc->find("pieces");
    if (it == doc->end() || !it->is_array() || it->empty()) return fail("\"pieces\" must be a non-empty array");
    std::vector<std::vector<ps::Vec3>> pieces;
    for (const auto& piece : *it) {
        if (!piece.is_array() || piece.size() < 4) return fail("a piece needs at least 4 points");
        std::vector<ps::Vec3> pts;
        for (const auto& pt : piece) {
            if (!pt.is_array() || pt.size() != 3 || !pt[0].is_number() || !pt[1].is_number() || !pt[2].is_number()) return fail("a point must be [x, y, z]");
            pts.push_back({pt[0].get<double>(), pt[1].get<double>(), pt[2].get<double>()});
        }
        pieces.push_back(std::move(pts));
    }
    return make_smoke_hull(pieces, directions);
}

double SmokeHull::radius() const {
    double r = 0;
    for (const Piece& p : pieces) {
        const double x = std::max(std::abs(p.lo.x), std::abs(p.hi.x)), y = std::max(std::abs(p.lo.y), std::abs(p.hi.y)),
                     z = std::max(std::abs(p.lo.z), std::abs(p.hi.z));
        r = std::max(r, std::sqrt(x * x + y * y + z * z));
    }
    return r;
}

double SmokeHull::distance(const ps::Vec3& p, ps::Vec3* normal) const {
    double best = 1e30;
    for (const Piece& pc : pieces) {
        if (aabb_distance(p, pc.lo, pc.hi) > best) continue;
        double d = -1e30;
        std::size_t arg = 0;
        for (std::size_t i = 0; i < dirs.size(); ++i) {
            const double v = dot(dirs[i], p) - pc.h[i];
            if (v > d) { d = v; arg = i; }
        }
        if (d < best) {
            best = d;
            if (normal) *normal = dirs[arg];
        }
    }
    return best;
}

// ---------------------------------------------------------------- cars

void SmokeCarCollider::finalize() {
    const double bx = std::abs(body.centre.x) + body.half.x, by = std::abs(body.centre.y) + body.half.y, bz = std::abs(body.centre.z) + body.half.z;
    bound_radius = std::sqrt(bx * bx + by * by + bz * bz);
    if (hull) bound_radius = std::max(bound_radius, hull->radius());
}

bool SmokeCarCollider::in_cabin(const ps::Vec3& world_p, double margin_m) const {
    if (!has_cabin) return false;
    const ps::Vec3 l = pose.orientation.inverse().rotate(world_p - pose.position) - cabin.centre;
    return std::abs(l.x) <= cabin.half.x + margin_m && std::abs(l.y) <= cabin.half.y + margin_m && std::abs(l.z) <= cabin.half.z + margin_m;
}

double SmokeCarCollider::distance(const ps::Vec3& world_p, ps::Vec3* world_normal) const {
    const ps::Vec3 l = pose.orientation.inverse().rotate(world_p - pose.position);
    ps::Vec3 n{};
    const double d = hull && !hull->empty() ? hull->distance(l, &n) : box_distance(l, body, &n);
    if (world_normal) *world_normal = pose.orientation.rotate(n);
    return d;
}

// ---------------------------------------------------------------- SDF

SmokeSdf::SmokeSdf(int nx, int ny, int nz, double cell_m, double max_distance_m)
    : nx_(nx), ny_(ny), nz_(nz), cell_(cell_m), max_d_(max_distance_m) {
    const std::size_t n = static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny) * static_cast<std::size_t>(nz);
    d_.assign(n, static_cast<float>(max_distance_m));
    work_.assign(n, 0.f);
    solid_.assign(n, 0);
}

bool SmokeSdf::contains(const ps::Vec3& p) const {
    if (!valid_) return false;
    return p.x >= origin_.x && p.y >= origin_.y && p.z >= origin_.z && p.x <= origin_.x + nx_ * cell_ && p.y <= origin_.y + ny_ * cell_ &&
           p.z <= origin_.z + nz_ * cell_;
}

namespace {
// Two-pass 3D chamfer transform (weights 1, sqrt2, sqrt3 in cells) over a grid whose sources hold 0 and others a large value.
void chamfer(std::vector<float>& d, int nx, int ny, int nz, float cell) {
    const float w1 = cell, w2 = cell * 1.41421356f, w3 = cell * 1.73205081f;
    auto idx = [&](int i, int j, int k) { return static_cast<std::size_t>((k * ny + j) * nx + i); };
    auto relax = [&](int i, int j, int k, int di, int dj, int dk, float w, float& v) {
        const int a = i + di, b = j + dj, c = k + dk;
        if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= nz) return;
        v = std::min(v, d[idx(a, b, c)] + w);
    };
    for (int k = 0; k < nz; ++k)
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                float v = d[idx(i, j, k)];
                if (v <= 0.f) continue;
                relax(i, j, k, -1, 0, 0, w1, v); relax(i, j, k, 0, -1, 0, w1, v); relax(i, j, k, 0, 0, -1, w1, v);
                relax(i, j, k, -1, -1, 0, w2, v); relax(i, j, k, 1, -1, 0, w2, v); relax(i, j, k, -1, 0, -1, w2, v);
                relax(i, j, k, 1, 0, -1, w2, v); relax(i, j, k, 0, -1, -1, w2, v); relax(i, j, k, 0, 1, -1, w2, v);
                relax(i, j, k, -1, -1, -1, w3, v); relax(i, j, k, 1, -1, -1, w3, v); relax(i, j, k, -1, 1, -1, w3, v);
                relax(i, j, k, 1, 1, -1, w3, v);
                d[idx(i, j, k)] = v;
            }
    for (int k = nz - 1; k >= 0; --k)
        for (int j = ny - 1; j >= 0; --j)
            for (int i = nx - 1; i >= 0; --i) {
                float v = d[idx(i, j, k)];
                if (v <= 0.f) continue;
                relax(i, j, k, 1, 0, 0, w1, v); relax(i, j, k, 0, 1, 0, w1, v); relax(i, j, k, 0, 0, 1, w1, v);
                relax(i, j, k, 1, 1, 0, w2, v); relax(i, j, k, -1, 1, 0, w2, v); relax(i, j, k, 1, 0, 1, w2, v);
                relax(i, j, k, -1, 0, 1, w2, v); relax(i, j, k, 0, 1, 1, w2, v); relax(i, j, k, 0, -1, 1, w2, v);
                relax(i, j, k, 1, 1, 1, w3, v); relax(i, j, k, -1, 1, 1, w3, v); relax(i, j, k, 1, -1, 1, w3, v);
                relax(i, j, k, -1, -1, 1, w3, v);
                d[idx(i, j, k)] = v;
            }
}
} // namespace

void SmokeSdf::build(const ps::Vec3& centre, ISmokeStaticSource& source, double probe_fraction, SmokeSdfStats* stats) {
    begin(centre);
    while (!advance(source, probe_fraction, 1 << 30, stats)) {}
}

void SmokeSdf::begin(const ps::Vec3& centre) {
    next_centre_ = {std::round(centre.x / cell_) * cell_, std::round(centre.y / cell_) * cell_, std::round(centre.z / cell_) * cell_};
    next_origin_ = next_centre_ - ps::Vec3{nx_ * cell_ * 0.5, ny_ * cell_ * 0.5, nz_ * cell_ * 0.5};
    std::fill(solid_.begin(), solid_.end(), std::uint8_t{0});
    building_ = true;
    whole_checked_ = false;
    whole_empty_ = false;
    cursor_ = 0;
    solid_count_ = 0;
    acc_ = {};
    acc_probe_ms_ = 0;
}

bool SmokeSdf::advance(ISmokeStaticSource& source, double probe_fraction, int max_probes, SmokeSdfStats* stats) {
    using clock = std::chrono::steady_clock;
    if (!building_) return true;
    const auto t0 = clock::now();
    constexpr int kBlock = 8;
    // Whole grid first: nothing there, nothing to do (the usual open road).
    if (!whole_checked_) {
        const ps::Vec3 whole_half{nx_ * cell_ * 0.5, ny_ * cell_ * 0.5, nz_ * cell_ * 0.5};
        whole_empty_ = source.region_empty(next_centre_, whole_half);
        whole_checked_ = true;
    }
    const int bnx = (nx_ + kBlock - 1) / kBlock, bny = (ny_ + kBlock - 1) / kBlock, bnz = (nz_ + kBlock - 1) / kBlock;
    int probes = 0;
    if (!whole_empty_) {
        while (cursor_ < bnx * bny * bnz && probes < max_probes) {
            const int bi = (cursor_ % bnx) * kBlock, bj = ((cursor_ / bnx) % bny) * kBlock, bk = (cursor_ / (bnx * bny)) * kBlock;
            ++cursor_;
            ++acc_.blocks;
            const int ei = std::min(bi + kBlock, nx_), ej = std::min(bj + kBlock, ny_), ek = std::min(bk + kBlock, nz_);
            const ps::Vec3 lo = next_origin_ + ps::Vec3{bi * cell_, bj * cell_, bk * cell_};
            const ps::Vec3 hi = next_origin_ + ps::Vec3{ei * cell_, ej * cell_, ek * cell_};
            // The block is probed with a margin so geometry just outside it still reaches the distance transform.
            if (source.region_empty((lo + hi) * 0.5, (hi - lo) * 0.5 + ps::Vec3{cell_ * 0.5, cell_ * 0.5, cell_ * 0.5})) { ++acc_.empty_blocks; continue; }
            for (int k = bk; k < ek; ++k)
                for (int j = bj; j < ej; ++j)
                    for (int i = bi; i < ei; ++i) {
                        ++probes;
                        const ps::Vec3 c = next_origin_ + ps::Vec3{(i + 0.5) * cell_, (j + 0.5) * cell_, (k + 0.5) * cell_};
                        if (source.cell_solid(c, probe_fraction * cell_)) {
                            solid_[static_cast<std::size_t>((k * ny_ + j) * nx_ + i)] = 1;
                            ++solid_count_;
                        }
                    }
        }
        acc_.probed_cells += probes;
    }
    acc_probe_ms_ += std::chrono::duration<double, std::milli>(clock::now() - t0).count();
    if (!whole_empty_ && cursor_ < bnx * bny * bnz) return false;
    finish(stats);
    return true;
}

void SmokeSdf::finish(SmokeSdfStats* stats) {
    using clock = std::chrono::steady_clock;
    const auto t1 = clock::now();
    centre_ = next_centre_;
    origin_ = next_origin_;
    acc_.solid_cells = solid_count_;
    clear_ = solid_count_ == 0;
    if (clear_) {
        std::fill(d_.begin(), d_.end(), static_cast<float>(max_d_));
    } else {
        const float big = static_cast<float>(max_d_ + 4 * cell_ + 1e3);
        // Outside: distance to the nearest solid cell; inside: minus the distance to the nearest free cell.
        for (std::size_t i = 0; i < d_.size(); ++i) d_[i] = solid_[i] ? 0.f : big;
        chamfer(d_, nx_, ny_, nz_, static_cast<float>(cell_));
        for (std::size_t i = 0; i < d_.size(); ++i) work_[i] = solid_[i] ? big : 0.f;
        chamfer(work_, nx_, ny_, nz_, static_cast<float>(cell_));
        for (std::size_t i = 0; i < d_.size(); ++i) {
            const float v = solid_[i] ? -(work_[i] - 0.5f * static_cast<float>(cell_)) : d_[i] - 0.5f * static_cast<float>(cell_);
            d_[i] = std::min(v, static_cast<float>(max_d_));
        }
    }
    valid_ = true;
    building_ = false;
    acc_.build_ms = acc_probe_ms_;
    acc_.transform_ms = std::chrono::duration<double, std::milli>(clock::now() - t1).count();
    if (stats) *stats = acc_;
}

double SmokeSdf::sample(const ps::Vec3& p, ps::Vec3* normal) const {
    if (normal) *normal = {0, 0, 1};
    if (!valid_ || clear_ || !contains(p)) return max_d_;
    const double fx = (p.x - origin_.x) / cell_ - 0.5, fy = (p.y - origin_.y) / cell_ - 0.5, fz = (p.z - origin_.z) / cell_ - 0.5;
    const int i0 = std::clamp(static_cast<int>(std::floor(fx)), 0, nx_ - 2), j0 = std::clamp(static_cast<int>(std::floor(fy)), 0, ny_ - 2),
              k0 = std::clamp(static_cast<int>(std::floor(fz)), 0, nz_ - 2);
    const double tx = std::clamp(fx - i0, 0.0, 1.0), ty = std::clamp(fy - j0, 0.0, 1.0), tz = std::clamp(fz - k0, 0.0, 1.0);
    double c[2][2][2];
    for (int a = 0; a < 2; ++a)
        for (int b = 0; b < 2; ++b)
            for (int e = 0; e < 2; ++e) c[a][b][e] = at(i0 + a, j0 + b, k0 + e);
    auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };
    double v[2][2];
    for (int a = 0; a < 2; ++a)
        for (int b = 0; b < 2; ++b) v[a][b] = lerp(c[a][b][0], c[a][b][1], tz);
    const double dv = lerp(lerp(v[0][0], v[0][1], ty), lerp(v[1][0], v[1][1], ty), tx);
    if (normal) {
        double gx = 0, gy = 0, gz = 0;
        for (int b = 0; b < 2; ++b)
            for (int e = 0; e < 2; ++e) {
                const double wy = b ? ty : 1 - ty, wz = e ? tz : 1 - tz;
                gx += (c[1][b][e] - c[0][b][e]) * wy * wz;
            }
        for (int a = 0; a < 2; ++a)
            for (int e = 0; e < 2; ++e) {
                const double wx = a ? tx : 1 - tx, wz = e ? tz : 1 - tz;
                gy += (c[a][1][e] - c[a][0][e]) * wx * wz;
            }
        for (int a = 0; a < 2; ++a)
            for (int b = 0; b < 2; ++b) {
                const double wx = a ? tx : 1 - tx, wy = b ? ty : 1 - ty;
                gz += (c[a][b][1] - c[a][b][0]) * wx * wy;
            }
        const ps::Vec3 g{gx, gy, gz};
        if (g.length_squared() > 1e-12) *normal = g.normalized();
    }
    return dv;
}

// ---------------------------------------------------------------- physics source

PhysicsStaticSource::PhysicsStaticSource(const ps::IRigidBackend& backend, SmokeGround ground, double ground_tolerance_m,
                                         std::span<const ps::BodyId> ignore)
    : backend_(backend), ground_(ground), tol_(ground_tolerance_m), ignore_(ignore.begin(), ignore.end()) {}

bool PhysicsStaticSource::any_solid(const ps::ShapeDesc& shape, const ps::Vec3& centre) {
    ++queries_;
    ps::Pose pose;
    pose.position = centre;
    hits_.clear();
    backend_.collide_shape_into(shape, pose, hits_);
    for (const ps::ShapeContactHit& h : hits_) {
        if (!backend_.is_static(h.body)) continue;
        if (std::find(ignore_.begin(), ignore_.end(), h.body) != ignore_.end()) continue;
        if (ground_.valid() && h.normal.z > 0.7 && std::abs(h.point.z - ground_.eval(h.point.x, h.point.y)) < tol_) continue; // the road itself
        return true;
    }
    return false;
}

bool PhysicsStaticSource::region_empty(const ps::Vec3& centre, const ps::Vec3& half) {
    return !any_solid(ps::BoxShape{half}, centre);
}

bool PhysicsStaticSource::cell_solid(const ps::Vec3& centre, double probe_radius) {
    return any_solid(ps::SphereShape{probe_radius}, centre);
}

// ---------------------------------------------------------------- buildings

bool BuildingsStaticSource::region_empty(const ps::Vec3& centre, const ps::Vec3& half) {
    const double lo[3] = {centre.x - half.x, centre.y - half.y, centre.z - half.z};
    const double hi[3] = {centre.x + half.x, centre.y + half.y, centre.z + half.z};
    if (obstacles_) return obstacles_->region_empty(lo, hi);
    if (footprints_) return footprints_->region_empty(lo, hi);
    return true;
}

bool BuildingsStaticSource::cell_solid(const ps::Vec3& centre, double probe_radius) {
    if (obstacles_) return obstacles_->solid_at(centre.x, centre.y, centre.z, probe_radius);
    if (footprints_) return footprints_->near_point(centre.x, centre.y, centre.z, probe_radius);
    return false;
}

} // namespace rg
