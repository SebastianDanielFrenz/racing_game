// rg/smoke_runtime.h - the hand-over from the smoke simulation to the renderer (tyre smoke S2, RACE-17).
//
// The simulation and the splat run on the session's stepping thread (the "sim thread", never the render thread), one
// render frame behind. The render thread only reads the finished density-grid buffers and uploads them. The hand-over
// is a lock-free single-writer/single-reader triple buffer (ps_godot::TripleBuffer, the same mechanism Session uses for
// the physics FrameSnapshot): a frame a reader sees is always one complete published frame, never a half-written one, and
// no lock is held while the renderer reads or uploads.
//
// The buffer's storage is allocated once (configure() / the first larger grid); tick() only clears, fills and publishes,
// so the simulation never allocates per frame. Engine-neutral: an Unreal port reads the same SmokeGridFrame.
#pragma once

#include "rg/smoke_collision.h"
#include "rg/smoke_grid.h"
#include "rg/smoke_sim.h"
#include "rg/tyre_smoke.h"
#include "rg/wake_trail.h"
#include "triple_buffer.h"

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace rg {

// One car's finished density grid: the transform to world space, the dims, and the RGBA8 bytes (r,g,b tint, alpha =
// density / grid_density_full). `rgba` is sized nx*ny*nz*4 and owned by the frame (reused across frames).
struct SmokeGridSlot {
    bool valid = false;      // false: this slot was not built this frame
    bool empty = true;       // built, but the car had no puffs
    std::uint16_t car = 0;
    SmokeGridTransform tf{};
    std::vector<std::uint8_t> rgba;
    [[nodiscard]] std::size_t cells() const { return static_cast<std::size_t>(tf.nx) * static_cast<std::size_t>(tf.ny) * static_cast<std::size_t>(tf.nz); }
};

inline constexpr int kSmokeMaxGrids = 8;

struct SmokeGridFrame {
    std::uint64_t tick = 0;
    int count = 0; // slots [0, count) were written this frame
    std::array<SmokeGridSlot, kSmokeMaxGrids> grids;
};

// Lock-free hand-over. Writer (sim thread): write(), fill, publish(). Reader (render thread): read(). This wrapper is
// the unit-testable torn-read boundary; the header-only TripleBuffer does the atomic slot exchange.
class SmokeGridBuffer {
public:
    SmokeGridFrame& write() { return buffer_.write_slot(); }
    void publish() { buffer_.publish(); }
    const SmokeGridFrame& read() { return buffer_.read(); }

private:
    ps_godot::TripleBuffer<SmokeGridFrame> buffer_;
};

// One wheel's per-tick input: the emission geometry plus the law's input. The law output is computed inside tick().
struct SmokeWheelInput {
    std::uint16_t car = 0;
    ps::Vec3 position{};      // contact patch centre, session coordinates
    ps::Vec3 lateral_axis{};  // unit, across the tread
    double tread_half_width_m = 0.1;
    ps::Vec3 velocity{};      // patch ground velocity
    ps::Vec3 up{0, 0, 1};
    TyreSmokeInput law;
};

struct SmokeGridRequest {
    std::uint16_t car = 0;
    double yaw_rad = 0.0;
    double camera_distance_m = 0.0;
    ps::Vec3 focus{};              // the emitting car's position: keeps the fixed-size grid on the visible near smoke
    double focus_radius_m = 0.0;   // 0 = use the whole cloud
};

struct SmokeTickInput {
    std::uint64_t tick = 0;
    double time_s = 0.0;
    double dt_s = 0.0;
    ps::Vec3 wind{};
    std::span<const ps::aero::WakeSource> wakes;
    std::span<const SmokeCarCollider> cars;
    SmokeGround ground;
    std::span<const SmokeWheelInput> wheels;
    std::span<const SmokeGridRequest> grids;
};

struct SmokeRuntimeStats {
    double sim_ms = 0, splat_ms = 0, sdf_ms = 0;
    std::uint32_t alive = 0, emitted = 0;
    bool sdf_valid = false, sdf_building = false;
    int sdf_solid_cells = 0;
};

// Owns the scene's SmokeSim, WakeField, per-wheel law state, the SDF scheduler and the render buffer. Everything is
// preallocated in configure(); tick() never allocates.
class SmokeRuntime {
public:
    void configure(const TyreSmokeConfig& cfg);
    void clear();
    [[nodiscard]] bool configured() const { return configured_; }
    // The static-world source the SDF scheduler probes (physics + buildings, composed by the caller). May be null.
    void set_static_source(ISmokeStaticSource* source) { static_source_ = source; }

    // One smoke tick on the sim thread. Uses the finished FrameSnapshot of the same or the previous physics tick.
    void tick(const SmokeTickInput& in);
    // Publish an (empty) frame without stepping, e.g. after a teardown, so the renderer stops drawing stale smoke.
    void publish_empty(std::uint64_t tick);

    // Render thread: the latest complete frame.
    const SmokeGridFrame& frame() { return buffer_.read(); }

    [[nodiscard]] const SmokeRuntimeStats& stats() const { return stats_; }
    [[nodiscard]] const SmokeSim& sim() const { return *sim_; }
    [[nodiscard]] std::size_t capacity() const { return sim_ ? sim_->capacity() : 0; }

private:
    void schedule_sdf(const ps::Vec3& cloud_centre, double time_s);
    void splat_and_publish(std::uint64_t tick, std::span<const SmokeGridRequest> requests, double time_s);

    bool configured_ = false;
    TyreSmokeConfig cfg_{};
    std::unique_ptr<SmokeSim> sim_;
    WakeField wake_{WakeFieldConfig{}};
    std::vector<TyreSmokeWheel> wheel_law_;
    std::vector<SmokeEmitterState> wheel_carry_;
    std::vector<SmokeGrid> grids_;
    std::vector<WakeInput> wake_inputs_;
    ISmokeStaticSource* static_source_ = nullptr;
    SmokeSdf sdf_active_, sdf_building_;
    bool have_active_sdf_ = false, sdf_started_ = false;
    double last_sdf_time_ = -1.0e9;
    ps::Vec3 sdf_centre_{};
    SmokeRuntimeStats stats_{};
    std::uint64_t tick_seen_ = 0;
    SmokeGridBuffer buffer_;
};

} // namespace rg
