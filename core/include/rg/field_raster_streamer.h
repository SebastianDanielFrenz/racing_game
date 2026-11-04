// rg/field_raster_streamer.h - keeps the id raster pages around the camera (fields plan F4, design decision 6; the
// farm's RegionState worker in godot_ext/src/farm/rg_field_region.cpp without the Godot parts). One worker thread: the
// toroid window of pages of both levels around the camera, nearest first (the near level before the far one), one page
// rasterised per round from the latest rg::FieldGeometry, finished pages left in a mailbox for the main thread to
// upload (take_pages).
//
// Layers. Page (level, px, py) lives in layer id_layer_of(), direct mapped on the toroid, so a window of toroid x
// toroid pages fills the level's layers exactly once; moving the camera replaces the pages at the window's trailing
// edge. The worker remembers per layer the key it built and its signature (FieldRaster::page_signature: the hash of
// the (id, slot, outline) of the fields the page was made from). A new geometry changes no page whose signature is the
// same - a slot is stable while its field stays resident, but a freed slot can be reused by another field, and the
// pages that touched either field are exactly the ones whose signature moves.
//
// Mailbox. A finished page replaces an older one for the same layer that was not taken yet; take_pages() hands out the
// oldest first and drops a page whose layer wants another key by now. A page is {key, layer, bytes}; the renderer
// uploads the bytes to the layer and id_slot_texel(key) to the slot table.
//
// Engine-neutral. Threads: set_camera/set_geometry/take_pages/stats from any thread; step() from one thread (the
// worker once start() ran).
#pragma once

#include "rg/field_geometry.h"
#include "rg/field_raster.h"
#include "rg/field_raster_config.h"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

namespace rg {

struct FieldRasterPage {
    FieldPageKey key;
    std::int32_t layer = 0;
    std::vector<std::uint8_t> bytes; // id_texels^2 * 4, see rg/field_raster.h
};

struct FieldRasterStats {
    struct Level {
        std::uint64_t rasters = 0;
        double raster_ms_mean = 0.0, raster_ms_max = 0.0;
    };
    std::size_t wanted = 0;     // layers the camera wants a page in (both levels)
    std::size_t resident = 0;   // layers whose page is built and is the wanted key
    std::size_t pending = 0;    // pages still to build
    std::size_t mailbox = 0;    // finished pages not taken yet
    std::uint64_t rasters = 0;  // pages built, all time
    std::uint64_t skipped_same_signature = 0; // pages a new geometry left alone because their signature did not change
    std::uint64_t geometries = 0, steps = 0;
    Level level[2];
};

class FieldRasterStreamer {
public:
    explicit FieldRasterStreamer(FieldRasterConfig config);
    ~FieldRasterStreamer(); // stop()

    // Absolute UTM metres of the zone.
    void set_camera(double easting_m, double northing_m);
    // The geometry the pages are made from; null = no fields (every page goes empty). Nothing is built before the first
    // call. The same pointer again is no change.
    void set_geometry(std::shared_ptr<const FieldGeometry> geometry);

    // One round: replans when the camera's page window or the geometry changed, then builds the nearest page that
    // is missing or whose signature moved. Returns true when it built one.
    bool step();
    // True when step() has work: inputs changed or pages are still to build.
    [[nodiscard]] bool pending() const;

    // Up to `max` finished pages, oldest first, appended to `out`; returns how many.
    std::size_t take_pages(std::size_t max, std::vector<FieldRasterPage>& out);

    void start();
    void stop();

    [[nodiscard]] FieldRasterStats stats() const;
    [[nodiscard]] const FieldRasterConfig& config() const { return config_; }

private:
    struct Held {
        bool valid = false;
        FieldPageKey key;
        std::uint64_t signature = 0;
    };
    struct Want {
        std::int32_t layer = 0;
        FieldPageKey key;
        double dist2 = 0.0;
    };
    void replan(double east_m, double north_m, bool geometry_changed);

    FieldRasterConfig config_;

    // Inputs (mu_).
    mutable std::mutex mu_;
    std::optional<std::pair<double, double>> camera_;
    std::shared_ptr<const FieldGeometry> geometry_in_;
    bool have_geometry_ = false;
    std::uint64_t input_serial_ = 1, geometry_serial_ = 1;
    std::uint64_t seen_serial_ = 0;
    std::optional<std::pair<FieldPageKey, FieldPageKey>> notified_pages_; // the camera's pages the worker was last woken for
    std::vector<FieldRasterPage> mailbox_;
    std::vector<FieldPageKey> wanted_keys_; // per layer, what the camera wants now (valid where wanted_valid_)
    std::vector<char> wanted_valid_;
    FieldRasterStats stats_;
    double ms_sum_[2] = {0.0, 0.0};

    // Worker state (step() only).
    std::uint64_t seen_geometry_serial_ = 0;
    std::unique_ptr<FieldRaster> raster_;
    std::optional<std::pair<FieldPageKey, FieldPageKey>> planned_pages_; // the camera's pages the todo list was planned for
    std::vector<Held> held_;          // per layer
    std::vector<Want> todo_;          // layers to build, nearest first
    FieldRaster::Scratch scratch_;
    std::vector<std::uint32_t> cand_;
    std::vector<std::uint8_t> bytes_;

    std::condition_variable cv_;
    std::thread thread_;
    bool stop_ = false; // mu_
};

} // namespace rg
