// rg/field_streamer.h - keeps the fields around the camera and publishes their colours (fields plan F3, docs/fields_plan.md
// 2.3/2.4). One worker thread: g2m.fields.geom tiles within `reach_m` of the focus (plus FieldIndex's neighbour ring)
// into an rg::FieldIndex, the look chain asked through an rg::FieldTableFeed for the game day, and a FieldColourSnapshot
// published to a FieldColourBoard whenever the tile set or a row changed. The terrain's colour hook and the renderer's
// recolour pass read the board (rg/field_colours.h).
//
// Tiles: nearest first, at most `fetches_per_step` blocking fetches before the next publish, so colour appears while the
// rest still loads. Tiles more than one tile outside the wanted set are dropped. A failed fetch (null) is retried after
// `retry_s`. step() is the whole work of one round and may be called directly (tests) instead of start().
//
// Engine-neutral. Threads: set_focus/set_day/set_enabled/stats from any thread; step() from one thread (the worker
// once start() ran).
#pragma once

#include "rg/crop_looks.h"
#include "rg/field_colours.h"
#include "rg/field_index.h"
#include "rg/field_looks.h"
#include "rg/field_table_feed.h"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <thread>

namespace rg {

struct FieldStreamerConfig {
    double reach_m = 3000.0;      // field_render.far_reach_m [AS] (docs/fields_plan.md 2.4)
    double reselect_m = 256.0;    // the wanted tile set is recomputed once the focus moved this far
    int fetches_per_step = 4;
    double retry_s = 2.0;
    FieldTableConfig table;
    // F3b: the weather trend whose day values go into every snapshot (grass dryness, stats); null = none. The first
    // publish builds the trend's normal on the worker (rg/field_weather_trend.h).
    std::shared_ptr<const FieldWeatherTrend> trend;
};

// The decoded tile (an absent one = an empty tile), or null on a failed fetch. Blocking; called on the worker.
using FieldTileFetch = std::function<std::shared_ptr<const g2m::FieldTile>(const g2m::TileKey&)>;

struct FieldStreamerStats {
    std::size_t tiles_wanted = 0, tiles_resident = 0, tiles_failed = 0;
    std::size_t fields = 0;        // resident distinct fields
    std::size_t coloured = 0;      // of them with a colour in the last snapshot
    std::size_t overflow = 0;      // fields left without a table slot
    std::uint64_t fetches = 0, publishes = 0, steps = 0;
    std::uint64_t board_version = 0;
    double last_step_ms = 0.0;
};

class FieldStreamer {
public:
    // Null chain/looks/board/fetch is a programming error (std::invalid_argument).
    FieldStreamer(FieldStreamerConfig config, g2m::geo::UtmZone zone, FieldTileFetch fetch,
                  std::shared_ptr<const FieldLookChain> chain, std::shared_ptr<const CropLooks> looks,
                  std::shared_ptr<FieldColourBoard> board);
    ~FieldStreamer(); // stop()

    // Absolute UTM metres of the zone.
    void set_focus(double easting_m, double northing_m);
    void set_day(const CivilDate& day);
    // Off: drops every tile and publishes an empty board once; on again reloads.
    void set_enabled(bool enabled);

    // One round (see the file comment). Returns true when it published.
    bool step();
    // True when step() has work: inputs changed, tiles missing, or a retry due.
    [[nodiscard]] bool pending() const;

    void start();
    void stop();

    [[nodiscard]] FieldStreamerStats stats() const;
    // The field table (fields plan F4): the renderer copies changed layers (layer_version / copy_layer, both thread
    // safe) into the GPU table. Null before the first round with a focus and a day, and after set_enabled(false); a
    // holder keeps the table alive past that. A slot is the id raster's row (rg/field_geometry.h).
    [[nodiscard]] std::shared_ptr<const FieldTableFeed> table_feed() const;
    [[nodiscard]] const FieldStreamerConfig& config() const { return config_; }

private:
    void wake();
    void publish(const CivilDate& day);

    FieldStreamerConfig config_;
    g2m::geo::UtmZone zone_;
    FieldTileFetch fetch_;
    std::shared_ptr<const FieldLookChain> chain_;
    std::shared_ptr<const CropLooks> looks_;
    std::shared_ptr<FieldColourBoard> board_;

    // Inputs (mu_).
    mutable std::mutex mu_;
    std::optional<std::pair<double, double>> focus_;
    std::optional<CivilDate> day_;
    bool enabled_ = true;
    std::uint64_t input_serial_ = 1; // bumps on every input change
    FieldStreamerStats stats_;

    // Worker state (step() only).
    std::uint64_t seen_serial_ = 0;
    std::optional<std::pair<double, double>> selected_at_; // focus the wanted set was computed for
    std::vector<g2m::TileKey> wanted_;                     // nearest first
    std::map<g2m::TileKey, std::chrono::steady_clock::time_point> failed_; // key -> retry time
    std::set<g2m::TileKey> resident_keys_;
    bool was_enabled_ = true;
    bool dirty_ = false; // index or day changed since the last publish
    FieldIndex index_;
    std::shared_ptr<FieldTableFeed> feed_; // written by the worker under mu_, read by table_feed()
    std::shared_ptr<const FieldGeometry> geometry_; // the last published one, reused while its content hash is unchanged
    std::uint64_t published_index_revision_ = ~0ull;

    std::condition_variable cv_;
    std::thread thread_;
    bool stop_ = false; // mu_
};

} // namespace rg
