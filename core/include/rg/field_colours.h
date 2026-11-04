// rg/field_colours.h - the colour tier of the fields plan (F3, docs/fields_plan.md 2.3): every field's far colour (its
// table row's T0 colour, rg/field_looks.h) baked into the terrain chunk vertex colours by the chunk colour hook on the
// build threads. No texture and no fetch; edges as fine as the chunk's vertices.
//
// FieldColourBoard holds the latest FieldColourSnapshot (a frozen copy of the resident field index plus one colour per
// field). The feed (rg/field_streamer.h) publishes; the colour hook and the renderer's recolour pass read. A published
// snapshot never changes, so a reader keeps its shared_ptr for as long as it needs it.
//
// Vertex kind: terrain.gdshader reads COLOR.a as the vertex kind, 1 natural ground and 0 road. A field vertex gets
// kFieldKindAlpha (0.8): between natural ground and a field the interpolated alpha stays in [0.8, 1], between a field
// and a road it passes the road blend exactly as natural ground does. Its RGB are the row's bytes, sqrt of linear light
// (rg/crop_looks.h mix_rgb), so the shader squares them as the farm's region renderer does.
#pragma once

#include "rg/field_geometry.h"
#include "rg/field_index.h"
#include "rg/sky.h"
#include "rg/terrain_render.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <unordered_map>

namespace rg {

inline constexpr std::uint8_t kFieldKindAlpha = 204;  // 0.8: terrain.gdshader's field vertex kind
inline constexpr std::uint8_t kNaturalKindAlpha = 255; // natural ground (rg/terrain_colours.h)

struct FieldColourSnapshot {
    std::uint64_t version = 0;               // set by FieldColourBoard::publish, 1, 2, 3, ...
    CivilDate day{};
    std::shared_ptr<const FieldIndex> index; // null = no fields
    // The outlines of the resident fields that have a table slot, for the id raster (fields plan F4, rg/field_geometry.h);
    // null = no fields. Shared with the previous snapshot while no field, slot or outline changed.
    std::shared_ptr<const FieldGeometry> geometry;
    // Field id -> 0xRRGGBB (the row's T0 bytes). A resident field without an entry (no source holds it, or the table
    // was full) keeps the terrain's own colour. Lookup only, never iterated.
    std::unordered_map<std::uint64_t, std::uint32_t> rgb;
    // The weather trend of `day` (fields plan F3b, rg/field_weather_trend.h), 0 without one: the terrain grass layer's
    // dryness 0..1 (the trend's dryness x WeatherTrendDesc::grass_dryness) and, for stats, the applied stage shift and the
    // two water indices.
    double grass_dryness = 0.0;
    double trend_shift_days = 0.0, trend_water30_index = 0.0, trend_water90_index = 0.0;

    [[nodiscard]] std::optional<std::uint32_t> colour_of(std::uint64_t field_id) const;
};

class FieldColourBoard {
public:
    // Never null: an empty snapshot (version 0) before the first publish.
    [[nodiscard]] std::shared_ptr<const FieldColourSnapshot> current() const;
    // Publishes `snapshot` under the next version (overwriting its version field) and returns that version.
    std::uint64_t publish(FieldColourSnapshot snapshot);
    // Publishes a snapshot without fields (the layer turned off): every field vertex goes back to the terrain's colour.
    std::uint64_t clear();
    [[nodiscard]] std::uint64_t version() const { return version_.load(std::memory_order_acquire); }

private:
    mutable std::mutex mu_;
    std::shared_ptr<const FieldColourSnapshot> current_ = std::make_shared<const FieldColourSnapshot>();
    std::atomic<std::uint64_t> version_{0};
};

struct FieldColourCount {
    std::size_t candidates = 0; // fields whose box touches the chunk
    std::size_t coloured = 0;   // vertices given a field colour
};

// Gives every natural-ground vertex (alpha kNaturalKindAlpha) of `chunk` that lies in a coloured field that field's
// colour and kFieldKindAlpha. Road vertices and vertices in no coloured field keep what the base hook wrote. The point
// test is g2m::field_polygon_contains on the vertex's grid millimetres (mesh.origin + position, floored), the lowest
// id winning on overlap, as FieldIndex::field_at. Pure: the same chunk and snapshot give the same bytes.
FieldColourCount apply_field_colours(RenderChunk& chunk, const FieldColourSnapshot& snapshot);

// False when re-running the colour hook under `snapshot` cannot change `chunk`'s bytes: no vertex carries
// kFieldKindAlpha (nothing painted to take back) and no field box of the snapshot touches the chunk (nothing to
// paint). The renderer's recolour pass skips such chunks without re-running the hook.
[[nodiscard]] bool field_colours_may_change(const RenderChunk& chunk, const FieldColourSnapshot& snapshot);

} // namespace rg
