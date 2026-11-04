// rg/field_table_feed.h - keeps the field table (fields plan F2, docs/fields_plan.md 3.1): one 16-byte row
// (rg/field_looks.h) per field of a FieldIndex, in table layers of `width` x `height` RGBA8 texels, 4 texels a field,
// with a version per layer so the renderer uploads only changed layers. The colour tier (F3) reads rows by field id,
// the id raster (F4) stores slot + 1 per texel.
//
// update() re-asks the look chain for every field on a day change, for fields that arrived since the last call and for
// the keys a source reports through changed_since(); a field that left frees its slot (the row is cleared). A new
// field takes the lowest free slot, new fields in ascending id. Slots are stable while a field stays resident.
//
// The feed only reads: the index and the chain are const, so attaching it changes nothing it reads from (the
// no-feedback rule, plan 3.2). Threads: update() on one thread (the feed worker); the read accessors from any thread.
#pragma once

#include "rg/field_index.h"
#include "rg/field_looks.h"

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <vector>

namespace rg {

struct FieldTableConfig {
    std::int32_t layers = 16, width = 512, height = 16; // the farm's table (region_config.h)
    std::int32_t fields_per_layer() const { return (width / 4) * height; }
    std::int32_t max_fields() const { return fields_per_layer() * layers; }
};

struct FieldTableStats {
    std::size_t resident = 0;        // fields with a slot
    std::size_t overflow = 0;        // fields of the index left without a slot (table full)
    std::size_t unheld = 0;          // resident fields no source holds (an empty row)
    std::uint64_t asks = 0;          // chain asks, all time
    std::uint64_t rows_changed = 0;  // rows whose bytes changed, all time
    std::uint64_t updates = 0;
};

class FieldTableFeed {
public:
    // nullptr arguments are a programming error (std::invalid_argument).
    FieldTableFeed(FieldTableConfig config, std::shared_ptr<const FieldLookChain> chain, std::shared_ptr<const CropLooks> looks);

    // Brings the table to `index` on `day`. Returns the number of rows whose bytes changed.
    std::size_t update(const FieldIndex& index, const CivilDate& day);

    const FieldTableConfig& config() const { return config_; }
    // The field's slot (row), -1 when it has none.
    std::int32_t slot_of(std::uint64_t field_id) const;
    // True when the field has a slot and some source holds it (its row is not the empty row). The update() thread only.
    [[nodiscard]] bool held(std::uint64_t field_id) const;
    FieldRow row(std::int32_t slot) const;
    std::uint64_t layer_version(std::int32_t layer) const;
    // Copies a layer (width x height texels, 4 bytes each, row-major) and returns its version.
    std::uint64_t copy_layer(std::int32_t layer, std::vector<std::uint8_t>& out) const;
    FieldTableStats stats() const;

private:
    struct SourceMark {
        std::uint64_t revision = 0;
    };
    void write_row(std::int32_t slot, const FieldRow& bytes); // mu_ held

    FieldTableConfig config_;
    std::shared_ptr<const FieldLookChain> chain_;
    std::shared_ptr<const CropLooks> looks_;

    // Feed thread only.
    std::uint64_t index_revision_ = ~0ull;
    bool has_day_ = false;
    CivilDate day_{};
    std::vector<SourceMark> marks_;   // per chain source
    std::set<std::int32_t> free_;     // free slots, ascending
    std::set<std::uint64_t> unheld_;  // resident fields no source holds
    std::vector<FieldKey> scratch_keys_;

    mutable std::mutex mu_;
    std::map<std::uint64_t, std::int32_t> slots_; // field id -> slot
    std::vector<std::uint8_t> table_;             // max_fields * 16
    std::vector<std::uint64_t> versions_;         // per layer
    std::uint64_t counter_ = 0;
    FieldTableStats stats_;
};

} // namespace rg
