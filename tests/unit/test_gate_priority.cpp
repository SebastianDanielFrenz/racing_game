// rg::GatePriorityKeys: which physics tile fetches run at Gate (published gate set) and which at Physics.
#include "rg/gate_priority.h"

#include <catch2/catch_test_macros.hpp>

#include <vector>

using g2m::TileKey;
using g2m::world::Priority;

namespace {
TileKey l0(std::int32_t x, std::int32_t y) {
    TileKey k;
    k.zone = g2m::geo::UtmZone{32};
    k.level = 0;
    k.x = x;
    k.y = y;
    return k;
}
} // namespace

TEST_CASE("GatePriorityKeys: before the first publish every key keeps the fallback", "[world][gate_priority]") {
    rg::GatePriorityKeys g;
    CHECK(g.for_l0(l0(100, 200), Priority::Gate) == Priority::Gate);
    CHECK(g.for_l0(l0(100, 200), Priority::Physics) == Priority::Physics);
    CHECK(g.for_l2(l0(100, 200).parent().parent(), Priority::Gate) == Priority::Gate);
}

TEST_CASE("GatePriorityKeys: gate keys and their L2 owners ask at Gate, every other key at Physics", "[world][gate_priority]") {
    // Sabotage check: returning the fallback for a non-gate key leaves the ring at Gate and fails the Physics checks.
    rg::GatePriorityKeys g;
    const std::vector<TileKey> gate{l0(101, 201), l0(100, 200), l0(102, 202)};
    g.publish(gate);
    for (const TileKey& k : gate) {
        CHECK(g.for_l0(k, Priority::Gate) == Priority::Gate);
        CHECK(g.for_l2(k.parent().parent(), Priority::Physics) == Priority::Gate);
    }
    CHECK(g.for_l0(l0(103, 200), Priority::Gate) == Priority::Physics);
    CHECK(g.for_l2(l0(400, 800).parent().parent(), Priority::Gate) == Priority::Physics);

    // A new set replaces the old one.
    const std::vector<TileKey> moved{l0(500, 900)};
    g.publish(moved);
    CHECK(g.for_l0(l0(100, 200), Priority::Gate) == Priority::Physics);
    CHECK(g.for_l0(l0(500, 900), Priority::Physics) == Priority::Gate);

    g.clear();
    CHECK(g.for_l0(l0(500, 900), Priority::Physics) == Priority::Physics);
    CHECK(g.for_l0(l0(500, 900), Priority::Gate) == Priority::Gate);
}
