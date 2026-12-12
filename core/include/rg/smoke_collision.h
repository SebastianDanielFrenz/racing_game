// rg/smoke_collision.h - what a smoke puff collides with (tyre smoke S1, RACE-17), all engine-neutral and allocation-free per query:
//  - the ground: a height callback (the game's terrain/road source), normal by finite difference;
//  - every car near the puff: a body box or a chassis hull (physics_sim data/collision/*_hull.json), tested analytically each step because cars
//    move; plus each car's cabin box, inside which a puff is REMOVED (one car's smoke never gets into another car's cockpit);
//  - the static world (decks, walls, barriers, bridges of the physics world, buildings footprints): a local signed-distance field
//    (SmokeSdf) built on the sim thread at a low rate from an ISmokeStaticSource, then sampled per puff on the render side.
// Backend queries are sim-thread only, so the SDF is the hand-over: SmokeSdf::build runs where the World may be queried, the puffs
// only read the finished grid.
#pragma once

#include "ps/backend/i_rigid_backend.h"
#include "ps/math/pose.h"
#include "ps/math/vec3.h"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace rg {

struct TyreSmokeConfig;

// The ground under a puff: a callback so any height source fits (flat plane, streamed terrain, road mesh).
struct SmokeGround {
    double (*height)(const void* ctx, double x, double y) = nullptr;
    const void* ctx = nullptr;
    [[nodiscard]] bool valid() const { return height != nullptr; }
    [[nodiscard]] double eval(double x, double y) const { return height(ctx, x, y); }
    // Up-pointing unit normal by central differences over `h` metres.
    [[nodiscard]] ps::Vec3 normal(double x, double y, double h = 0.25) const;
};

// A box in a car's body frame (ISO: x forward, y left, z up, origin = the chassis body origin).
struct SmokeBodyBox {
    ps::Vec3 centre{}, half{};
};

// A chassis hull as planes: each convex piece is the intersection of half-spaces n_i . x <= h_i over a fixed set of directions
// (the support values of the piece's points), so the signed distance to a piece is max_i(n_i . x - h_i) - exact in face regions,
// a slight underestimate near edges. Pieces carry an AABB for the cheap reject.
struct SmokeHull {
    struct Piece { ps::Vec3 lo, hi; std::vector<float> h; };
    std::vector<ps::Vec3> dirs;
    std::vector<Piece> pieces;
    [[nodiscard]] bool empty() const { return pieces.empty(); }
    [[nodiscard]] double radius() const; // bounding radius around the body origin
    // Signed distance (negative inside) and the outward normal in the BODY frame at local point p.
    [[nodiscard]] double distance(const ps::Vec3& p, ps::Vec3* normal) const;
};
[[nodiscard]] SmokeHull make_smoke_hull(const std::vector<std::vector<ps::Vec3>>& pieces, int directions);
[[nodiscard]] std::optional<SmokeHull> load_smoke_hull_json(const std::string& path, int directions, std::string* err);

// One car as the smoke sees it this frame. `hull` (not owned, may be null) wins over `body` for the body shape.
struct SmokeCarCollider {
    std::uint64_t id = 0;
    ps::Pose pose{};
    SmokeBodyBox body{};
    const SmokeHull* hull = nullptr;
    bool has_cabin = false;
    SmokeBodyBox cabin{}; // body frame
    double bound_radius = 0; // from finalize(): the body's bounding sphere about pose.position
    void finalize();
    [[nodiscard]] bool in_cabin(const ps::Vec3& world_p, double margin_m) const;
    // Signed distance of the body shape (negative inside) and the outward world normal.
    [[nodiscard]] double distance(const ps::Vec3& world_p, ps::Vec3* world_normal) const;
};

// The static world sampled on a grid.
class ISmokeStaticSource {
public:
    virtual ~ISmokeStaticSource() = default;
    // Conservative: false if ANY static geometry may lie inside the world box (centre, half extents).
    virtual bool region_empty(const ps::Vec3& centre, const ps::Vec3& half) = 0;
    // True when solid geometry overlaps a sphere at `centre`.
    virtual bool cell_solid(const ps::Vec3& centre, double probe_radius) = 0;
};

struct SmokeSdfStats {
    double build_ms = 0, transform_ms = 0;
    int solid_cells = 0, probed_cells = 0, empty_blocks = 0, blocks = 0;
};

class SmokeSdf {
public:
    SmokeSdf() = default;
    SmokeSdf(int nx, int ny, int nz, double cell_m, double max_distance_m);
    // Rebuild around `centre` (cells snapped to the grid), all at once. Allocation-free once constructed.
    void build(const ps::Vec3& centre, ISmokeStaticSource& source, double probe_fraction, SmokeSdfStats* stats = nullptr);
    // The same build spread over sim ticks: begin() once, then advance() every tick until it returns true (done; the distance field is
    // switched over in the last call, which also runs the ~1 ms distance transform; a reader on another thread needs a second object: build
    // into one, publish the other).
    // Each call probes at most `max_probes` cells (whole 8^3 blocks) - about 0.4 us per probe against the physics backend.
    void begin(const ps::Vec3& centre);
    [[nodiscard]] bool advance(ISmokeStaticSource& source, double probe_fraction, int max_probes, SmokeSdfStats* stats = nullptr);
    [[nodiscard]] bool building() const { return building_; }
    [[nodiscard]] bool valid() const { return valid_; }
    // True when the field holds no solid cell (a sample is then +max_distance everywhere).
    [[nodiscard]] bool all_clear() const { return valid_ && clear_; }
    [[nodiscard]] bool contains(const ps::Vec3& p) const;
    // Signed distance (m) at p: negative inside geometry; max_distance outside the grid; *normal = the gradient (unit) when non-null.
    [[nodiscard]] double sample(const ps::Vec3& p, ps::Vec3* normal) const;
    [[nodiscard]] const ps::Vec3& centre() const { return centre_; }
    [[nodiscard]] double extent_x() const { return nx_ * cell_; }
    [[nodiscard]] std::size_t cells() const { return d_.size(); }

private:
    [[nodiscard]] float at(int i, int j, int k) const { return d_[static_cast<std::size_t>((k * ny_ + j) * nx_ + i)]; }
    int nx_ = 0, ny_ = 0, nz_ = 0;
    double cell_ = 0.5, max_d_ = 4.0;
    ps::Vec3 origin_{}, centre_{};
    bool valid_ = false, clear_ = true;
    bool building_ = false, whole_checked_ = false, whole_empty_ = false;
    ps::Vec3 next_centre_{}, next_origin_{};
    int cursor_ = 0, solid_count_ = 0;
    SmokeSdfStats acc_;
    double acc_probe_ms_ = 0;
    void finish(SmokeSdfStats* stats);
    std::vector<float> d_, work_;
    std::vector<std::uint8_t> solid_;
};

// The physics world's static bodies as an SDF source: a box or sphere overlap through IRigidBackend::collide_shape_into (sim thread
// only). Dynamic bodies (cars) are skipped - they are tested analytically; hits that are the road itself (an up-facing contact
// within `ground_tolerance_m` of the ground height) and bodies in `ignore` (e.g. terrain pool bodies) do not count.
class PhysicsStaticSource final : public ISmokeStaticSource {
public:
    PhysicsStaticSource(const ps::IRigidBackend& backend, SmokeGround ground, double ground_tolerance_m, std::span<const ps::BodyId> ignore = {});
    bool region_empty(const ps::Vec3& centre, const ps::Vec3& half) override;
    bool cell_solid(const ps::Vec3& centre, double probe_radius) override;
    [[nodiscard]] std::uint64_t queries() const { return queries_; }

private:
    bool any_solid(const ps::ShapeDesc& shape, const ps::Vec3& centre);
    const ps::IRigidBackend& backend_;
    SmokeGround ground_;
    double tol_;
    std::vector<ps::BodyId> ignore_;
    std::vector<ps::ShapeContactHit> hits_;
    std::uint64_t queries_ = 0;
};

// Combined source: a cell is solid when EITHER source says so, a region empty only when BOTH are. Used to add the
// buildings (loaded footprints, not in the physics world) next to PhysicsStaticSource.
class CompositeStaticSource final : public ISmokeStaticSource {
public:
    CompositeStaticSource(ISmokeStaticSource& a, ISmokeStaticSource& b) : a_(a), b_(b) {}
    bool region_empty(const ps::Vec3& centre, const ps::Vec3& half) override { return a_.region_empty(centre, half) && b_.region_empty(centre, half); }
    bool cell_solid(const ps::Vec3& centre, double probe_radius) override { return a_.cell_solid(centre, probe_radius) || b_.cell_solid(centre, probe_radius); }

private:
    ISmokeStaticSource& a_;
    ISmokeStaticSource& b_;
};

class BuildingFootprints;
class BuildingObstacles;

// The game's building footprints as a smoke SDF source (the physics world has no buildings). Outlines + height, already
// used for the cinematic camera obstacles. A tile that has not loaded counts as empty, never as a wall.
class BuildingsStaticSource final : public ISmokeStaticSource {
public:
    explicit BuildingsStaticSource(const BuildingFootprints& footprints) : footprints_(&footprints) {}
    explicit BuildingsStaticSource(const BuildingObstacles& obstacles) : obstacles_(&obstacles) {}
    bool region_empty(const ps::Vec3& centre, const ps::Vec3& half) override;
    bool cell_solid(const ps::Vec3& centre, double probe_radius) override;

private:
    const BuildingFootprints* footprints_ = nullptr;
    const BuildingObstacles* obstacles_ = nullptr;
};

} // namespace rg
