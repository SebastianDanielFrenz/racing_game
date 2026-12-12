// rg/smoke_grid.h - the density grid of one smoking car (S1, RACE-17): the puffs of that car splatted as Gaussians into density and
// tint, ready to upload as a 3D texture. The grid is car-aligned in yaw and follows the smoke's bounding box; the cell size grows with
// the camera distance (JSON: grid_cell_min_m .. grid_cell_max_m, grid_lod_distance_m). Cells inside ANY overlapping car's cabin box are
// forced to 0 (cell centre plus half a cell of margin), a second guard so no smoke ever shows in a cockpit.
//
// Mass: every puff adds exactly its mass (the kernel is normalised over the cells it covers inside the grid), so
// sum(density) x cell volume = the puffs' mass minus what lies outside the grid (clipped_mass) minus what the cabin zeroed
// (cabin_zeroed_mass).
#pragma once

#include "rg/smoke_sim.h"

#include <cstdint>
#include <vector>

namespace rg {

struct SmokeGridTransform {
    ps::Vec3 origin{};     // world position of the grid's min corner (cell (0,0,0) corner)
    double cos_yaw = 1, sin_yaw = 0; // grid x axis = (cos, sin, 0), y axis = (-sin, cos, 0), z = up
    double cell_m = 0.2;
    int nx = 0, ny = 0, nz = 0;
    [[nodiscard]] ps::Vec3 to_world(double gx, double gy, double gz) const {
        return origin + ps::Vec3{cos_yaw * gx - sin_yaw * gy, sin_yaw * gx + cos_yaw * gy, gz};
    }
    [[nodiscard]] ps::Vec3 to_grid(const ps::Vec3& w) const {
        const ps::Vec3 d = w - origin;
        return {cos_yaw * d.x + sin_yaw * d.y, -sin_yaw * d.x + cos_yaw * d.y, d.z};
    }
};

struct SmokeGridStats {
    double splatted_mass = 0, clipped_mass = 0, cabin_zeroed_mass = 0;
    int puffs = 0;
};

class SmokeGrid {
public:
    SmokeGrid(int nx, int ny, int nz);
    // Builds the grid of `car` (the emitter slot) from the sim's puffs. `camera_distance_m` picks the cell size; `yaw_rad` the alignment.
    // Allocation-free. Returns false (and an empty grid) when the car has no puffs.
    // `focus`/`focus_radius_m` (optional): only puffs within this radius of the emitting car shape the box. A long
    // high-speed trail otherwise pushes the fixed-size box far behind the car and the near smoke is clipped away.
    bool build(const SmokeSim& sim, const TyreSmokeConfig& cfg, std::uint16_t car, double yaw_rad, double camera_distance_m,
               std::span<const SmokeCarCollider> cars, const ps::Vec3& focus = {}, double focus_radius_m = 0.0);
    [[nodiscard]] const SmokeGridTransform& transform() const { return tf_; }
    [[nodiscard]] const SmokeGridStats& stats() const { return stats_; }
    // density (mass per m^3), x fastest, then y, then z.
    [[nodiscard]] std::span<const float> density() const { return density_; }
    // 4 bytes per cell: tint r, g, b and density / grid_density_full (clamped), the layout of an RGBA8 3D texture.
    [[nodiscard]] std::span<const std::uint8_t> rgba() const { return rgba_; }
    [[nodiscard]] double total_mass() const; // sum(density) x cell volume
    [[nodiscard]] bool empty() const { return empty_; }

private:
    int nx_, ny_, nz_;
    SmokeGridTransform tf_;
    SmokeGridStats stats_;
    std::vector<float> density_, tint_; // tint: 3 planes (r, g, b), density-weighted
    std::vector<std::uint8_t> rgba_;
    bool empty_ = true;
};

// The cell size for a camera distance: min + (max - min) x d / (d + lod_distance).
[[nodiscard]] double smoke_grid_cell_size(const TyreSmokeConfig& cfg, double camera_distance_m);
// Smoothstep fade (1 -> 0) over `edge_cells` cells from every box face: 0 on the face, 1 from `edge_cells` inwards.
// The byte output multiplies the density channel with it so no box face can ever show as a straight cut.
// Alpha byte = sqrt(density / full) x 255 so thin smoke survives 8 bits; the shader squares it back.
[[nodiscard]] std::uint8_t smoke_grid_encode_density(double density, double full);
[[nodiscard]] double smoke_grid_decode_density(std::uint8_t byte, double full);
[[nodiscard]] double smoke_grid_edge_fade(int i, int j, int k, int nx, int ny, int nz, int edge_cells);

} // namespace rg
