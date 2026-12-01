// rg/gate_priority.h - which physics tile fetches run at g2m::world::Priority::Gate.
// The physics streamer requests its gate keys first, but the loader keeps many fetches in flight and the terrain
// service ran all of them at one priority: gate tiles queued behind ring, prefetch and look-ahead work (corridor trace,
// relocation gate: fetch p50 56 ms, queue p50 7.0 s, 193 L0 tiles worked for a 54-tile gate). Session publishes the
// streamer's gate set after every update; a fetch for a key in it (or, for road tiles, an L2 tile owning one) runs at
// Gate, every other physics fetch at Physics. Before the first publish every fetch keeps the fallback priority.
// Thread-safe: publish() on the session thread, the lookups on loader workers.
#pragma once

#include "g2m/core/tile_key.h"
#include "g2m/world/terrain_service.h"

#include <algorithm>
#include <cstdint>
#include <mutex>
#include <span>
#include <vector>

namespace rg {

class GatePriorityKeys {
public:
    GatePriorityKeys() {
        scratch_.reserve(256);
    }

    // `gate_l0`: the streamer's gate keys (L0), any order. Cheap when unchanged (the common tick): no allocation once
    // the vectors have grown to the gate size.
    void publish(std::span<const g2m::TileKey> gate_l0) {
        scratch_.clear();
        for (const g2m::TileKey& k : gate_l0) scratch_.push_back(k.packed());
        std::sort(scratch_.begin(), scratch_.end());
        std::lock_guard lock(mu_);
        if (published_ && scratch_ == l0_) return;
        l0_.assign(scratch_.begin(), scratch_.end());
        l2_.clear();
        for (const g2m::TileKey& k : gate_l0) l2_.push_back(k.parent().parent().packed());
        std::sort(l2_.begin(), l2_.end());
        l2_.erase(std::unique(l2_.begin(), l2_.end()), l2_.end());
        published_ = true;
    }

    // Forget the set: every fetch is back on the fallback priority.
    void clear() {
        std::lock_guard lock(mu_);
        l0_.clear();
        l2_.clear();
        published_ = false;
    }

    [[nodiscard]] g2m::world::Priority for_l0(const g2m::TileKey& key, g2m::world::Priority fallback) const {
        return lookup(l0_, key.packed(), fallback);
    }
    [[nodiscard]] g2m::world::Priority for_l2(const g2m::TileKey& l2, g2m::world::Priority fallback) const {
        return lookup(l2_, l2.packed(), fallback);
    }

private:
    g2m::world::Priority lookup(const std::vector<std::uint64_t>& set, std::uint64_t packed,
                                g2m::world::Priority fallback) const {
        std::lock_guard lock(mu_);
        if (!published_) return fallback;
        return std::binary_search(set.begin(), set.end(), packed) ? g2m::world::Priority::Gate
                                                                  : g2m::world::Priority::Physics;
    }

    mutable std::mutex mu_;
    bool published_ = false;
    std::vector<std::uint64_t> l0_, l2_; // sorted packed keys
    std::vector<std::uint64_t> scratch_; // publish() only (session thread)
};

} // namespace rg
