// rg/field_map.h - the map's field layer (fields plan F6, docs/fields_plan.md 2.7; docs/full_map.md 4): every field's
// far colour (its table row's T0 colour, the same FieldColourSnapshot the F3 colour tier paints into the terrain) as
// RGBA map tiles, one per level-2 tile (1024 m), so the minimap and later the full map draw fields under the roads.
//
// Engine-neutral. A texel takes the field FieldIndex::field_at gives for the texel centre (g2m::field_polygon_contains,
// boundary inside, the lowest id winning on overlap): the colour tier's rule, so the map and the ground agree. A texel
// whose field has no colour (no source holds it, or the table was full) stays transparent, as the colour tier keeps the
// terrain's colour there; a higher id under it does not show through.
//
// Colour: the row's bytes are sqrt of linear light (rg/crop_looks.h mix_rgb); a map texture is sRGB, so a byte b becomes
// srgb_encode((b / 255)^2). Rows run north first (image order), columns west to east.
//
// FieldMapView is the worker: the adapter calls request() every frame (cheap; the same view and board version is a
// no-op) and poll()s for a new frame. A tile is built only where the field index is complete (FieldIndex::complete_at),
// so a tile never shows a field half streamed in; it is rebuilt only when the fields touching it or their colours changed
// (FieldMapTile::content_key).
#pragma once

#include "rg/field_colours.h"
#include "rg/field_raster_config.h"

#include "g2m/core/tile_key.h"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace rg {

struct FieldMapTile {
    g2m::TileKey key{};            // level 2
    std::uint64_t content_key = 0; // FNV-1a over the key, the texel count and every (field id, colour) touching the tile
    std::int32_t texels = 0;
    std::shared_ptr<const std::vector<std::uint8_t>> rgba; // texels * texels * 4, north row first
    std::size_t fields = 0;        // fields touching the tile
    std::size_t coloured_texels = 0;
};

// The sRGB byte of a row byte (sqrt of linear light).
[[nodiscard]] std::uint8_t field_map_srgb(std::uint8_t row_byte);

// The content key a tile of `key` would have under `snapshot` (0 without an index). Equal keys give equal bytes.
[[nodiscard]] std::uint64_t field_map_content_key(const g2m::TileKey& key, const FieldColourSnapshot& snapshot, std::int32_t texels);

// Builds the tile of the level-2 `key` from `snapshot` (an empty, fully transparent tile without an index). Pure.
[[nodiscard]] FieldMapTile build_field_map_tile(const g2m::TileKey& key, const FieldColourSnapshot& snapshot, std::int32_t texels);

// The level-2 tiles a view of `radius_m` around (cx, cy) session metres touches (the square around the circle), nearest
// tile centre first, ties by (y, x).
[[nodiscard]] std::vector<g2m::TileKey> field_map_tiles_for(g2m::geo::UtmZone zone, double e0, double n0, double cx, double cy,
                                                            double radius_m);

struct FieldMapFrame {
    std::uint64_t revision = 0;   // increases with every published frame
    std::uint64_t board_version = 0;
    double center_x = 0.0, center_y = 0.0, radius_m = 0.0; // the request it answers
    std::vector<FieldMapTile> tiles; // the view's complete tiles, in field_map_tiles_for order
    std::size_t incomplete_tiles = 0; // view tiles left out: the field index is not complete there yet
};

class FieldMapView {
public:
    FieldMapView(std::shared_ptr<const FieldColourBoard> board, g2m::geo::UtmZone zone, double e0, double n0,
                 FieldMapConfig config = {});
    ~FieldMapView();
    FieldMapView(const FieldMapView&) = delete;
    FieldMapView& operator=(const FieldMapView&) = delete;

    // Non-blocking: the latest request wins. The worker also re-reads the board when its version moves.
    void request(double cx, double cy, double radius_m);
    // The newest frame not yet polled.
    bool poll(FieldMapFrame& out);
    // Blocks until a frame answering the latest request under the board's current version exists (or a stop); tests.
    bool wait(FieldMapFrame& out);
    [[nodiscard]] std::size_t tile_builds() const { return builds_.load(std::memory_order_relaxed); }

private:
    void worker_main();

    std::shared_ptr<const FieldColourBoard> board_;
    g2m::geo::UtmZone zone_;
    double e0_, n0_;
    FieldMapConfig config_;

    mutable std::mutex mutex_;
    std::condition_variable cv_;
    bool stop_ = false;
    bool has_request_ = false;
    std::array<double, 3> request_{};
    std::uint64_t request_serial_ = 0;  // bumps with every request that differs from the last
    std::uint64_t answered_serial_ = 0;
    std::uint64_t answered_version_ = 0;
    bool has_frame_ = false;
    FieldMapFrame frame_;
    std::atomic<std::size_t> builds_{0};
    std::thread worker_; // last
};

} // namespace rg
