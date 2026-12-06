// smoke_grid.cpp - rg/smoke_grid.h.
#include "rg/smoke_grid.h"

#include <algorithm>
#include <cmath>

namespace rg {

double smoke_grid_cell_size(const TyreSmokeConfig& cfg, double d) {
    d = std::max(d, 0.0);
    return cfg.grid_cell_min_m + (cfg.grid_cell_max_m - cfg.grid_cell_min_m) * d / (d + cfg.grid_lod_distance_m);
}

std::uint8_t smoke_grid_encode_density(double density, double full) {
    if (!(density > 0.0) || !(full > 0.0)) return 0;
    return static_cast<std::uint8_t>(std::sqrt(std::clamp(density / full, 0.0, 1.0)) * 255.0 + 0.5);
}

double smoke_grid_decode_density(std::uint8_t byte, double full) {
    const double a = static_cast<double>(byte) / 255.0;
    return a * a * full;
}

double smoke_grid_edge_fade(int i, int j, int k, int nx, int ny, int nz, int edge_cells) {
    if (edge_cells <= 0) return 1.0;
    const int d = std::min(std::min(i, nx - 1 - i), std::min(std::min(j, ny - 1 - j), std::min(k, nz - 1 - k)));
    if (d >= edge_cells) return 1.0;
    const double t = static_cast<double>(d) / static_cast<double>(edge_cells);
    return t * t * (3.0 - 2.0 * t);
}

SmokeGrid::SmokeGrid(int nx, int ny, int nz) : nx_(nx), ny_(ny), nz_(nz) {
    const std::size_t n = static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny) * static_cast<std::size_t>(nz);
    density_.assign(n, 0.f);
    tint_.assign(n * 3, 0.f);
    rgba_.assign(n * 4, 0);
    tf_.nx = nx;
    tf_.ny = ny;
    tf_.nz = nz;
}

double SmokeGrid::total_mass() const {
    double s = 0.0;
    for (const float d : density_) s += d;
    return s * tf_.cell_m * tf_.cell_m * tf_.cell_m;
}

bool SmokeGrid::build(const SmokeSim& sim, const TyreSmokeConfig& cfg, std::uint16_t car, double yaw_rad, double camera_distance_m,
                      std::span<const SmokeCarCollider> cars, const ps::Vec3& focus, double focus_radius_m) {
    std::fill(density_.begin(), density_.end(), 0.f);
    std::fill(tint_.begin(), tint_.end(), 0.f);
    std::fill(rgba_.begin(), rgba_.end(), std::uint8_t{0});
    stats_ = {};
    empty_ = true;
    tf_.cos_yaw = std::cos(yaw_rad);
    tf_.sin_yaw = std::sin(yaw_rad);

    // Bounding box of the car's puffs in the yaw-aligned frame (grid axes), then centre the fixed-size grid on it.
    bool any = false;
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    const double c = tf_.cos_yaw, s = tf_.sin_yaw;
    const double focus_r2 = focus_radius_m * focus_radius_m;
    auto include = [&](const SmokePuff& p) {
        if (!p.alive || p.car != car) return;
        if (focus_radius_m > 0.0 && (p.pos - focus).length_squared() > focus_r2) return;
        any = true;
        const double gx = c * p.pos.x + s * p.pos.y, gy = -s * p.pos.x + c * p.pos.y, gz = p.pos.z;
        lo[0] = std::min(lo[0], gx); hi[0] = std::max(hi[0], gx);
        lo[1] = std::min(lo[1], gy); hi[1] = std::max(hi[1], gy);
        lo[2] = std::min(lo[2], gz); hi[2] = std::max(hi[2], gz);
    };
    for (const SmokePuff& p : sim.puffs()) include(p);
    // A focus that finds no puff (the car already left its smoke) falls back to the whole cloud.
    if (!any && focus_radius_m > 0.0) {
        focus_radius_m = 0.0;
        for (const SmokePuff& p : sim.puffs()) include(p);
    }
    if (!any) return false;
    // Cell size: the distance LOD is the floor, but it grows so the focused plume plus the Gaussian-kernel margin fits the
    // fixed cell count. A hard box face must never cut the plume (owner: a wall at the car's side, a diagonal band edge).
    const int rmax = std::max(1, static_cast<int>(cfg.grid_kernel_max_radius_cells));
    const int N[3] = {nx_, ny_, nz_};
    double cell = smoke_grid_cell_size(cfg, camera_distance_m);
    double margin[3];
    for (int a = 0; a < 3; ++a) {
        margin[a] = std::min(static_cast<double>(rmax) + 1.0, 0.5 * static_cast<double>(N[a] - 1));
        const double room = std::max(1.0, static_cast<double>(N[a]) - 2.0 * margin[a]);
        cell = std::max(cell, (hi[a] - lo[a]) / room);
    }
    // Cap the growth (S2c): a coarse cell smears young puffs (peak density falls with the cube of the splat width), so a
    // long plume is clipped at the box and the edge fade hides the cut. The cap never goes below the distance LOD cell.
    cell = std::min(cell, std::max(cfg.grid_cell_cap_m, smoke_grid_cell_size(cfg, camera_distance_m)));
    tf_.cell_m = cell;
    const double ext[3] = {N[0] * cell, N[1] * cell, N[2] * cell};
    double o[3];
    // x/y: centred on the (focused) cloud, snapped so a still cloud does not shimmer.
    o[0] = std::floor(0.5 * (lo[0] + hi[0]) / cell) * cell - 0.5 * ext[0];
    o[1] = std::floor(0.5 * (lo[1] + hi[1]) / cell) * cell - 0.5 * ext[1];
    // z: the bottom sits the kernel margin below the lowest puff, never half the cells underground.
    o[2] = std::floor((lo[2] - margin[2] * cell) / cell) * cell;
    // grid origin in world space: grid (gx, gy, gz) -> world
    tf_.origin = {0, 0, 0};
    tf_.origin = tf_.to_world(o[0], o[1], o[2]); // world position of grid coordinates (o0, o1, o2)

    const double sigma_frac = cfg.grid_sigma_fraction;
    const double vol = cell * cell * cell;
    const std::size_t plane = density_.size();
    for (const SmokePuff& p : sim.puffs()) {
        if (!p.alive || p.car != car || p.mass <= 0.f) continue;
        ++stats_.puffs;
        const double gx = c * p.pos.x + s * p.pos.y - o[0], gy = -s * p.pos.x + c * p.pos.y - o[1], gz = p.pos.z - o[2];
        // sigma: the puff's own, at least 0.6 cell (else the splat aliases), at most what fits the kernel cut-off
        const double sigma = std::clamp(sigma_frac * p.radius, 0.6 * cell, std::max(0.6 * cell, 0.5 * rmax * cell));
        const int r = std::min(static_cast<int>(std::ceil(2.5 * sigma / cell)), rmax);
        const double g[3] = {gx / cell, gy / cell, gz / cell};
        const int c0[3] = {static_cast<int>(std::floor(g[0])), static_cast<int>(std::floor(g[1])), static_cast<int>(std::floor(g[2]))};
        constexpr int kMaxSpan = 14;
        double w[3][kMaxSpan];
        double wsum_full[3];
        const int span = 2 * r + 2; // cells c0 - r .. c0 + r + 1
        for (int a2 = 0; a2 < 3; ++a2) {
            wsum_full[a2] = 0.0;
            for (int t = 0; t < span; ++t) {
                const double cc = (c0[a2] - r + t + 0.5) * cell;
                const double dd = cc - g[a2] * cell;
                w[a2][t] = std::exp(-0.5 * dd * dd / (sigma * sigma));
                wsum_full[a2] += w[a2][t];
            }
        }
        const double norm = p.mass / (wsum_full[0] * wsum_full[1] * wsum_full[2] * vol);
        // x range inside the grid (rows are contiguous: the inner loop vectorises)
        const int tx0 = std::max(0, -(c0[0] - r)), tx1 = std::min(span, N[0] - (c0[0] - r));
        if (tx0 >= tx1) { stats_.clipped_mass += p.mass; continue; }
        float wx[kMaxSpan];
        double wx_sum = 0.0;
        for (int t = tx0; t < tx1; ++t) { wx[t] = static_cast<float>(w[0][t]); wx_sum += w[0][t]; }
        const int i_first = c0[0] - r + tx0;
        double inside = 0.0;
        for (int tz = 0; tz < span; ++tz) {
            const int k = c0[2] - r + tz;
            if (k < 0 || k >= N[2]) continue;
            for (int ty = 0; ty < span; ++ty) {
                const int j = c0[1] - r + ty;
                if (j < 0 || j >= N[1]) continue;
                const float a_row = static_cast<float>(norm * w[1][ty] * w[2][tz]);
                const std::size_t row = static_cast<std::size_t>((k * ny_ + j) * nx_ + i_first);
                float* dr = &density_[row];
                float* t0 = &tint_[row];
                float* t1 = &tint_[plane + row];
                float* t2 = &tint_[2 * plane + row];
                const float c_r = p.tint[0], c_g = p.tint[1], c_b = p.tint[2];
                const int n = tx1 - tx0;
                for (int t = 0; t < n; ++t) {
                    const float d = a_row * wx[tx0 + t];
                    dr[t] += d;
                    t0[t] += d * c_r;
                    t1[t] += d * c_g;
                    t2[t] += d * c_b;
                }
                inside += static_cast<double>(a_row) * wx_sum * vol;
            }
        }
        stats_.splatted_mass += inside;
        stats_.clipped_mass += p.mass - inside;
    }
    auto idx = [&](int i, int j, int k) { return static_cast<std::size_t>((k * ny_ + j) * nx_ + i); };

    // Cabin zeroing: cell centre plus half a cell of margin, any car whose box overlaps the grid.
    for (const SmokeCarCollider& car_c : cars) {
        if (!car_c.has_cabin) continue;
        // Bounding sphere vs grid box reject
        const ps::Vec3 gc = tf_.to_grid(car_c.pose.position);
        const double reach = car_c.bound_radius + cell;
        if (gc.x < -reach || gc.x > ext[0] + reach || gc.y < -reach || gc.y > ext[1] + reach || gc.z < -reach || gc.z > ext[2] + reach) continue;
        const ps::Quat inv = car_c.pose.orientation.inverse();
        for (int k = 0; k < nz_; ++k)
            for (int j = 0; j < ny_; ++j)
                for (int i = 0; i < nx_; ++i) {
                    const std::size_t id = idx(i, j, k);
                    if (density_[id] == 0.f) continue;
                    const ps::Vec3 w = tf_.to_world((i + 0.5) * cell, (j + 0.5) * cell, (k + 0.5) * cell);
                    const ps::Vec3 l = inv.rotate(w - car_c.pose.position) - car_c.cabin.centre;
                    const double m = 0.5 * cell;
                    if (std::abs(l.x) <= car_c.cabin.half.x + m && std::abs(l.y) <= car_c.cabin.half.y + m && std::abs(l.z) <= car_c.cabin.half.z + m) {
                        stats_.cabin_zeroed_mass += density_[id] * vol;
                        density_[id] = 0.f;
                        tint_[id] = tint_[plane + id] = tint_[2 * plane + id] = 0.f;
                    }
                }
    }

    // Byte output: tint (density weighted) and density, faded to 0 over the outer cells so no box face is ever visible.
    const double full = cfg.grid_density_full;
    const int edge_cells = std::max(0, static_cast<int>(cfg.grid_edge_fade_cells));
    for (int k = 0; k < nz_; ++k)
        for (int j = 0; j < ny_; ++j)
            for (int i = 0; i < nx_; ++i) {
                const std::size_t id = idx(i, j, k);
                const float d = density_[id];
                if (d <= 0.f) continue;
                for (int ch = 0; ch < 3; ++ch)
                    rgba_[id * 4 + static_cast<std::size_t>(ch)] = static_cast<std::uint8_t>(
                        std::clamp(tint_[static_cast<std::size_t>(ch) * plane + id] / d, 0.f, 1.f) * 255.f + 0.5f);
                const double fade = smoke_grid_edge_fade(i, j, k, nx_, ny_, nz_, edge_cells);
                rgba_[id * 4 + 3] = smoke_grid_encode_density(d * fade, full);
            }
    empty_ = false;
    return true;
}

} // namespace rg
