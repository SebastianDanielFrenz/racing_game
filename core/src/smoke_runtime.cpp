// smoke_runtime.cpp - rg/smoke_runtime.h.
#include "rg/smoke_runtime.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace rg {

namespace {
using Clock = std::chrono::steady_clock;
double ms_since(const Clock::time_point& a) { return std::chrono::duration<double, std::milli>(Clock::now() - a).count(); }

std::uint64_t source_id(const ps::BodyId& id) {
    return id.valid() ? (static_cast<std::uint64_t>(id.generation) << 32) | static_cast<std::uint64_t>(id.index) : 0;
}

// Average position of one car's puffs; false when it has none.
bool cloud_centre(const SmokeSim& sim, std::uint16_t car, ps::Vec3& out, int& count) {
    ps::Vec3 sum{};
    count = 0;
    for (const SmokePuff& p : sim.puffs()) {
        if (!p.alive || p.car != car) continue;
        sum += p.pos;
        ++count;
    }
    if (count == 0) return false;
    out = sum * (1.0 / count);
    return true;
}
} // namespace

void SmokeRuntime::configure(const TyreSmokeConfig& cfg) {
    cfg_ = cfg;
    sim_ = std::make_unique<SmokeSim>(cfg_, static_cast<std::size_t>(std::max(cfg_.scene_particle_budget, 1.0)));
    wake_ = WakeField(WakeFieldConfig{cfg_.trail_spacing_m, static_cast<int>(cfg_.trail_max_samples), static_cast<int>(cfg_.trail_max_cars)});
    const int max_wheels = 8;
    wheel_law_.assign(static_cast<std::size_t>(max_wheels), TyreSmokeWheel{});
    wheel_carry_.assign(static_cast<std::size_t>(max_wheels), SmokeEmitterState{});
    const int grid_count = std::max(1, static_cast<int>(cfg_.grid_max_grids));
    grids_.clear();
    grids_.reserve(static_cast<std::size_t>(grid_count));
    for (int i = 0; i < grid_count; ++i)
        grids_.emplace_back(static_cast<int>(cfg_.grid_cells_x), static_cast<int>(cfg_.grid_cells_y), static_cast<int>(cfg_.grid_cells_z));
    wake_inputs_.reserve(static_cast<std::size_t>(std::max(1.0, cfg_.trail_max_cars)));
    sdf_active_ = SmokeSdf(static_cast<int>(cfg_.sdf_cells_x), static_cast<int>(cfg_.sdf_cells_y), static_cast<int>(cfg_.sdf_cells_z), cfg_.sdf_cell_m,
                           cfg_.sdf_max_distance_m);
    sdf_building_ = SmokeSdf(static_cast<int>(cfg_.sdf_cells_x), static_cast<int>(cfg_.sdf_cells_y), static_cast<int>(cfg_.sdf_cells_z), cfg_.sdf_cell_m,
                             cfg_.sdf_max_distance_m);
    have_active_sdf_ = false;
    sdf_started_ = false;
    last_sdf_time_ = -1.0e9;
    configured_ = true;
    stats_ = {};
    publish_empty(0);
}

void SmokeRuntime::clear() {
    if (sim_) sim_->clear();
    wake_ = WakeField(WakeFieldConfig{cfg_.trail_spacing_m, static_cast<int>(cfg_.trail_max_samples), static_cast<int>(cfg_.trail_max_cars)});
    for (TyreSmokeWheel& w : wheel_law_) w.reset();
    for (SmokeEmitterState& c : wheel_carry_) c = {};
    have_active_sdf_ = false;
    sdf_started_ = false;
    last_sdf_time_ = -1.0e9;
    stats_ = {};
    publish_empty(0);
}

void SmokeRuntime::schedule_sdf(const ps::Vec3& centre, double time_s) {
    if (!static_source_ || !configured_) return;
    const double interval = std::max(cfg_.sdf_rebuild_interval_s, 0.0);
    const double moved = std::sqrt((centre.x - sdf_centre_.x) * (centre.x - sdf_centre_.x) + (centre.y - sdf_centre_.y) * (centre.y - sdf_centre_.y));
    const bool want = !have_active_sdf_ || (!sdf_started_ && time_s - last_sdf_time_ >= interval) || moved > std::max(2.0, 0.5 * cfg_.sdf_cells_x * cfg_.sdf_cell_m);
    if (!sdf_started_ && want) {
        sdf_building_.begin(centre);
        sdf_started_ = true;
        sdf_centre_ = centre;
    }
    if (!sdf_started_) return;
    const auto t0 = Clock::now();
    const bool done = sdf_building_.advance(*static_source_, cfg_.sdf_probe_radius_fraction, static_cast<int>(cfg_.sdf_probes_per_step));
    stats_.sdf_ms = ms_since(t0);
    if (done) {
        std::swap(sdf_active_, sdf_building_);
        have_active_sdf_ = true;
        sdf_started_ = false;
        last_sdf_time_ = time_s;
        sdf_centre_ = centre;
    }
}

void SmokeRuntime::publish_empty(std::uint64_t tick) {
    SmokeGridFrame& f = buffer_.write();
    f.tick = tick;
    f.count = 0;
    for (SmokeGridSlot& s : f.grids) s.valid = false;
    buffer_.publish();
}

void SmokeRuntime::tick(const SmokeTickInput& in) {
    if (!configured_ || !sim_) return;
    tick_seen_ = in.tick;
    const double dt = std::clamp(in.dt_s, 0.0, 0.1);

    // Wakes with history: map the published sources onto trails once per tick.
    wake_inputs_.clear();
    for (const ps::aero::WakeSource& src : in.wakes)
        wake_inputs_.push_back(WakeInput{source_id(src.owner), src.position_world, src.velocity_world, src.desc});
    wake_.update(std::span<const WakeInput>(wake_inputs_), in.time_s);

    // Emission: the law per wheel, then the puffs.
    const auto t_sim0 = Clock::now();
    const std::size_t wheels = std::min(in.wheels.size(), wheel_law_.size());
    for (std::size_t i = 0; i < wheels; ++i) {
        const SmokeWheelInput& w = in.wheels[i];
        SmokeEmitSpec spec;
        spec.car = w.car;
        spec.position = w.position;
        spec.lateral_axis = w.lateral_axis;
        spec.tread_half_width_m = w.tread_half_width_m;
        spec.velocity = w.velocity;
        spec.up = w.up;
        spec.out = wheel_law_[i].update(w.law, cfg_, TyreSmokeShare{}, dt);
        sim_->emit(spec, wheel_carry_[i], dt);
    }
    ps::Vec3 cloud{};
    int cloud_n = 0;
    if (!wheels || !cloud_centre(*sim_, in.wheels.empty() ? 0 : in.wheels[0].car, cloud, cloud_n)) {
        if (wheels && cloud_n == 0) cloud = in.wheels[0].position;
    }
    schedule_sdf(cloud, in.time_s);

    SmokeStepInputs step;
    step.time_s = in.time_s;
    step.wind = in.wind;
    step.wake = &wake_;
    step.cars = in.cars;
    step.ground = in.ground;
    step.sdf = have_active_sdf_ ? &sdf_active_ : nullptr;
    sim_->step(dt, step);
    stats_.sim_ms = ms_since(t_sim0);
    stats_.alive = sim_->stats().alive;
    stats_.emitted = sim_->stats().emitted;
    stats_.sdf_valid = have_active_sdf_ && sdf_active_.valid();
    stats_.sdf_building = sdf_started_;
    stats_.sdf_solid_cells = 0;

    // Splat each requested car into its grid, then copy into the render buffer in place.
    const auto t_splat0 = Clock::now();
    const int slot_count = std::min(static_cast<int>(in.grids.size()), std::min(static_cast<int>(grids_.size()), kSmokeMaxGrids));
    SmokeGridFrame& f = buffer_.write();
    f.tick = in.tick;
    f.count = slot_count;
    for (int i = 0; i < slot_count; ++i) {
        const SmokeGridRequest& r = in.grids[static_cast<std::size_t>(i)];
        SmokeGrid& g = grids_[static_cast<std::size_t>(i)];
        const bool built = g.build(*sim_, cfg_, r.car, r.yaw_rad, r.camera_distance_m, in.cars, r.focus, r.focus_radius_m);
        SmokeGridSlot& s = f.grids[static_cast<std::size_t>(i)];
        s.valid = true;
        s.empty = !built;
        s.car = r.car;
        s.tf = g.transform();
        const std::size_t bytes = g.rgba().size();
        if (s.rgba.size() != bytes) s.rgba.assign(bytes, std::uint8_t{0}); // only when the grid dims change
        if (bytes) std::memcpy(s.rgba.data(), g.rgba().data(), bytes);
    }
    for (int i = slot_count; i < kSmokeMaxGrids; ++i) f.grids[static_cast<std::size_t>(i)].valid = false;
    buffer_.publish();
    stats_.splat_ms = ms_since(t_splat0);
}

} // namespace rg
