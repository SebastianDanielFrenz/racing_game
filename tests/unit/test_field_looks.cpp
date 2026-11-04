// The field look seam (fields plan F2, docs/fields_plan.md section 3): data/world/crop_looks.json, the 16-byte table row,
// the look-source chain, DefaultFieldLooks and the FieldTableFeed.
//
// Recorded sabotages (each made the named case fail, then reverted):
//   L1 field_looks.cpp FieldLookChain::appearance walks the sources back to front -> "the first source that holds a field answers"
//   L2 field_table_feed.cpp write_row bumps the layer version without comparing bytes -> "a layer version moves only when its bytes do"
//   L3 field_table_feed.cpp a leaving field keeps its slot (free_ not refilled)      -> "leavers free their slot and clear their row"
//   L4 field_looks.cpp row_normal_heading_byte packs the row direction, not its normal -> "golden rows"
//   L5 crop_looks.cpp colour_of mixes in display space (no squaring)                 -> "golden rows"
//   L6 crop_looks.cpp look_id returns the index, not index + 1                        -> "look ids are the sorted index plus one" (and 8 more)
#include "rg/crop_looks.h"
#include "rg/crops.h"
#include "rg/field_index.h"
#include "rg/field_looks.h"
#include "rg/field_table_feed.h"

#include "g2m/layer/field_rules.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace {

using g2m::geom::Ring;

std::shared_ptr<const rg::CropLooks> looks() {
    static const auto l = [] {
        std::string err;
        auto v = rg::load_crop_looks(std::string(RG_SOURCE_DIR) + "/data/world/crop_looks.json", &err);
        INFO(err);
        REQUIRE(v);
        return std::make_shared<const rg::CropLooks>(std::move(*v));
    }();
    return l;
}

std::shared_ptr<const rg::CropConfig> crops() {
    static const auto c = [] {
        std::string err;
        auto v = rg::load_crop_config(std::string(RG_SOURCE_DIR) + "/data/world/crops.json", &err);
        INFO(err);
        REQUIRE(v);
        return std::make_shared<const rg::CropConfig>(std::move(*v));
    }();
    return c;
}

std::shared_ptr<const rg::DefaultFieldLooks> default_source() {
    std::string err;
    auto s = rg::DefaultFieldLooks::create(crops(), looks(), &err);
    INFO(err);
    REQUIRE(s);
    return s;
}

g2m::TileKey key(std::int32_t x, std::int32_t y) {
    g2m::TileKey k;
    k.zone = g2m::geo::UtmZone{32};
    k.level = 2;
    k.x = x;
    k.y = y;
    return k;
}

constexpr std::int64_t kT = 1024 * 1000;
constexpr std::int32_t kX = 453, kY = 5428;

// A small square field of farmland at the i-th place of a grid inside tile (kX, kY).
g2m::FieldRecord field(std::int64_t osm, int i, std::string landuse = "farmland") {
    g2m::FieldRecord r;
    r.osm_id = osm;
    r.id = *g2m::pack_field_id(r.source, osm, 0);
    const std::int64_t w = kX * kT + 10'000 + (i % 30) * 30'000, s = kY * kT + 10'000 + (i / 30) * 30'000;
    r.polygon.outer = Ring{{w, s}, {w + 20'000, s}, {w + 20'000, s + 10'000}, {w, s + 10'000}};
    g2m::normalise_field_ring(r.polygon.outer, true);
    const int code = g2m::builtin_field_rules_de().landuse_code(landuse);
    REQUIRE(code >= 0);
    r.landuse = static_cast<std::uint8_t>(code);
    g2m::finalize_field_record(r, g2m::builtin_field_rules_de());
    r.flags |= g2m::field_flag::Owned;
    return r;
}

std::shared_ptr<const g2m::FieldTile> tile(const std::vector<g2m::FieldRecord>& recs) {
    auto t = std::make_shared<g2m::FieldTile>();
    t->key = key(kX, kY);
    t->fields = recs;
    std::sort(t->fields.begin(), t->fields.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    return t;
}

// A test source holding a fixed set of fields with a fixed look; bumps its revision on set().
class StubSource final : public rg::FieldLookSource {
public:
    explicit StubSource(std::uint16_t look_id) : look_id_(look_id) {}
    void hold(std::uint64_t id, float bbch) {
        held_[id] = bbch;
        changed_.push_back({++revision_, id});
    }
    bool appearance(const rg::FieldInfo& f, const rg::CivilDate&, rg::FieldAppearance& out) const override {
        const auto it = held_.find(f.key.g2m_id);
        if (it == held_.end()) return false;
        out = {};
        out.look_id = look_id_;
        out.bbch = it->second;
        out.cover = 0.5f;
        out.has_detail = true;
        ++asks;
        return true;
    }
    std::uint64_t revision() const override { return revision_; }
    void changed_since(std::uint64_t since, std::vector<rg::FieldKey>& out) const override {
        for (const auto& [rev, id] : changed_)
            if (rev > since) out.push_back({id});
    }
    mutable int asks = 0;

private:
    std::uint16_t look_id_;
    std::map<std::uint64_t, float> held_;
    std::vector<std::pair<std::uint64_t, std::uint64_t>> changed_;
    std::uint64_t revision_ = 0;
};

rg::FieldRow row_of(const rg::FieldTableFeed& feed, std::uint64_t id) { return feed.row(feed.slot_of(id)); }

} // namespace

TEST_CASE("field looks: crop_looks.json loads with every crop's look", "[fields][field_looks]") {
    const auto& l = *looks();
    CHECK(l.crops.size() == 14);
    CHECK(static_cast<int>(l.crops.size()) <= rg::CropLooks::kMaxLooks);
    for (const rg::CropDef& c : crops()->crops) {
        INFO(c.id << " -> " << c.look);
        CHECK(l.look_id(c.look) != 0);
    }
    CHECK(crops()->find("maize")->look == "grain_maize");
    CHECK(crops()->find("winter_wheat")->look == "winter_wheat");
    for (const rg::CropLook& look : l.crops) {
        INFO(look.name);
        REQUIRE(look.stages.size() >= 2);
        for (std::size_t i = 1; i < look.stages.size(); ++i) CHECK(look.stages[i].bbch > look.stages[i - 1].bbch);
    }
}

TEST_CASE("field looks: look ids are the sorted index plus one", "[fields][field_looks]") {
    const auto& l = *looks();
    CHECK(std::is_sorted(l.crops.begin(), l.crops.end(), [](const auto& a, const auto& b) { return a.name < b.name; }));
    CHECK(l.look_id("fallow") == 1);
    CHECK(l.look_id("winter_wheat") == 14);
    CHECK(l.look_id("nothing") == 0);
    CHECK(l.look(14)->name == "winter_wheat");
    CHECK(l.look(0) == nullptr);
    CHECK(l.look(15) == nullptr);
}

TEST_CASE("field looks: the loader rejects a malformed table", "[fields][field_looks]") {
    const auto dir = std::filesystem::temp_directory_path() / "rg_test_field_looks";
    std::filesystem::create_directories(dir);
    std::ifstream in(std::string(RG_SOURCE_DIR) + "/data/world/crop_looks.json");
    const std::string good((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto with = [&](const std::string& from, const std::string& to) {
        std::string s = good;
        const auto at = s.find(from);
        REQUIRE(at != std::string::npos);
        s.replace(at, from.size(), to);
        const auto p = dir / "looks.json";
        std::ofstream(p, std::ios::binary) << s;
        return p.string();
    };
    std::string err;
    CHECK_FALSE(rg::load_crop_looks(with("rg.crop_looks/1", "rg.crop_looks/2"), &err));
    CHECK_FALSE(rg::load_crop_looks(with("\"tilled_dark\"", "\"tilled_darkness\""), &err));
    CHECK(err.find("tilled_dark") != std::string::npos);
    CHECK_FALSE(rg::load_crop_looks(with("\"tuft_set\": \"wheat\"", "\"tuft_set\": \"no_such_set\""), &err));
    CHECK_FALSE(rg::load_crop_looks((dir / "missing.json").string(), &err));
}

TEST_CASE("field looks: golden rows", "[fields][field_looks]") {
    const auto& l = *looks();
    // Winter wheat at heading (BBCH 51, a stage key), rows running 30 degrees: the colour is soil_dry mixed with the
    // key's colour at the standing cover 0.95 in linear light (the numbers by hand below).
    rg::FieldAppearance a;
    a.look_id = l.look_id("winter_wheat");
    a.bbch = 51;
    a.cover = 0.95f;
    a.height_m = 0.8f;
    a.row_heading_deg = 30;
    a.row_pitch_m = 0.125f;
    a.pattern = rg::PatternKind::DrilledRows;
    a.unsimulated = true;
    // R sqrt(0.5^2 + (0.33^2 - 0.5^2) 0.95) = 0.34052 -> 87; G 0.48590 -> 124; B 0.18783 -> 48.
    // Heading: the normal of 30 deg is 120 deg, 120 / 180 * 256 = 170.7 -> 171. Pitch 125 mm / 5 = 25, height 0.8 /
    // 0.016 = 50, look 14, BBCH 51 x 2.5 = 127, cover (950 x 255 + 500) / 1000 = 242.
    const rg::FieldRow wheat{87, 124, 48, 0, 171, 0x14, 25, 50, 14, 127, 242, 0, 0, 0, 0, 0};
    CHECK(rg::pack_field_row(a, l) == wheat);

    // Stubble: no crop, straw 0.8 -> mix(soil_dry, straw, 0.8 x 0.85): R 0.67258 -> 172, G 146, B 91; stubble rows
    // at 180 mm, straw (800 x 255 + 500) / 1000 = 204.
    rg::FieldAppearance s;
    s.straw = 0.8f;
    s.pattern = rg::PatternKind::StubbleRows;
    s.row_pitch_m = 0.18f;
    s.row_heading_deg = 0;
    const rg::FieldRow stubble{172, 146, 91, 0, 128, 0x06, 36, 0, 0, 0, 0, 0, 0, 0, 0, 204};
    CHECK(rg::pack_field_row(s, l) == stubble);

    // Wet, worked soil: soil = mix(dry, wet, 0.5) x (1 - 0.18 x 0.4), then straw at 0.25 x 0.85.
    rg::FieldAppearance w;
    w.wetness = 0.5f;
    w.rough = 0.4f;
    w.straw = 0.25f;
    w.pattern = rg::PatternKind::TineLine;
    w.row_pitch_m = 0.25f;
    w.row_heading_deg = 179.99f;
    const rg::FieldRow worked{123, 102, 69, 128, 128, 0x03, 50, 0, 0, 0, 0, 0, 0, 0, 102, 64};
    CHECK(rg::pack_field_row(w, l) == worked);

    CHECK(rg::row_normal_heading_byte(0) == 128);
    CHECK(rg::row_normal_heading_byte(9000) == 0);
    CHECK(rg::row_normal_heading_byte(4500) == 192);
    CHECK(rg::row_normal_heading_byte(13500) == 64);
    CHECK(rg::row_normal_heading_byte(17999) == 128);
}

TEST_CASE("field looks: the default source is a pure function of field and date", "[fields][field_looks]") {
    const auto src = default_source();
    const auto& l = *looks();
    std::map<std::string, int> looks_seen;
    for (std::int64_t osm = 1; osm <= 300; ++osm) {
        const rg::FieldInfo info = rg::field_info(field(osm, 0));
        CHECK(info.land_use == "farmland");
        rg::FieldAppearance a, b;
        REQUIRE(src->appearance(info, {2027, 6, 10}, a));
        REQUIRE(src->appearance(info, {2027, 6, 10}, b));
        CHECK(rg::pack_field_row(a, l) == rg::pack_field_row(b, l));
        CHECK(a.unsimulated);
        CHECK_FALSE(a.has_detail);
        if (a.look_id != 0) {
            ++looks_seen[l.look(a.look_id)->name];
            CHECK(a.pattern == rg::PatternKind::DrilledRows);
            CHECK(a.row_pitch_m == static_cast<float>(l.look(a.look_id)->row_pitch_mm) / 1000.0f);
            CHECK(a.cover > 0);
        }
    }
    CHECK(looks_seen.size() >= 4); // a June farmland mix of several crops
    // A farmyard has no calendar: the default source does not hold it.
    rg::FieldAppearance a;
    CHECK_FALSE(src->appearance(rg::field_info(field(1, 0, "farmyard")), {2027, 6, 10}, a));
    // A meadow in June is grass.
    REQUIRE(src->appearance(rg::field_info(field(7, 0, "meadow")), {2027, 6, 10}, a));
    CHECK(a.look_id == l.look_id("meadow"));
}

TEST_CASE("field looks: the first source that holds a field answers", "[fields][field_looks]") {
    const auto farm = std::make_shared<StubSource>(looks()->look_id("potatoes"));
    const auto rec = field(42, 0), other = field(43, 1);
    farm->hold(rec.id, 40);
    rg::FieldLookChain chain;
    chain.push_back(default_source());
    chain.push_front(farm); // the farm adds itself in front
    rg::FieldAppearance a;
    int at = -2;
    REQUIRE(chain.appearance(rg::field_info(rec), {2027, 6, 10}, a, &at));
    CHECK(at == 0);
    CHECK(a.look_id == looks()->look_id("potatoes"));
    CHECK(a.has_detail);
    // A field the farm does not hold falls through to the default.
    REQUIRE(chain.appearance(rg::field_info(other), {2027, 6, 10}, a, &at));
    CHECK(at == 1);
    CHECK(a.unsimulated);
    // A farmyard nobody holds.
    CHECK_FALSE(chain.appearance(rg::field_info(field(44, 2, "farmyard")), {2027, 6, 10}, a, &at));
    CHECK(at == -1);
}

TEST_CASE("field looks: the feed slots, overflow and re-asks", "[fields][field_looks]") {
    rg::FieldTableConfig cfg;
    cfg.layers = 2;
    cfg.width = 8; // 2 fields a texel row
    cfg.height = 2; // 4 fields a layer, 8 in all
    auto chain = std::make_shared<rg::FieldLookChain>();
    chain->push_back(default_source());
    rg::FieldTableFeed feed(cfg, chain, looks());

    std::vector<g2m::FieldRecord> recs;
    for (int i = 0; i < 10; ++i) recs.push_back(field(100 + i, i));
    rg::FieldIndex idx;
    idx.put_tile(tile(recs));
    REQUIRE(idx.field_count() == 10);
    CHECK(feed.update(idx, {2027, 6, 10}) == 8);
    auto st = feed.stats();
    CHECK(st.resident == 8);
    CHECK(st.overflow == 2);
    CHECK(st.unheld == 0);
    // Ascending ids take ascending slots.
    for (int i = 0; i < 8; ++i) CHECK(feed.slot_of(recs[static_cast<std::size_t>(i)].id) == i);
    CHECK(feed.slot_of(recs[8].id) == -1);
    // The same day again: nothing is asked, nothing changes.
    const auto asks = feed.stats().asks;
    CHECK(feed.update(idx, {2027, 6, 10}) == 0);
    CHECK(feed.stats().asks == asks);
    // A new day re-asks every resident field.
    feed.update(idx, {2027, 6, 11});
    CHECK(feed.stats().asks == asks + 8);
    // copy_layer: slot 5 is layer 1's second row.
    std::vector<std::uint8_t> layer;
    feed.copy_layer(1, layer);
    REQUIRE(layer.size() == 4 * 16);
    const rg::FieldRow r5 = feed.row(5);
    CHECK(std::equal(r5.begin(), r5.end(), layer.begin() + 16));
}

TEST_CASE("field looks: leavers free their slot and clear their row", "[fields][field_looks]") {
    rg::FieldTableConfig cfg;
    cfg.layers = 1;
    cfg.width = 16;
    cfg.height = 1; // 4 fields
    auto chain = std::make_shared<rg::FieldLookChain>();
    chain->push_back(default_source());
    rg::FieldTableFeed feed(cfg, chain, looks());
    std::vector<g2m::FieldRecord> recs;
    for (int i = 0; i < 5; ++i) recs.push_back(field(200 + i, i));

    rg::FieldIndex idx;
    idx.put_tile(tile({recs[0], recs[1], recs[2], recs[3], recs[4]}));
    feed.update(idx, {2027, 6, 10});
    REQUIRE(feed.stats().overflow == 1);
    const std::int32_t slot1 = feed.slot_of(recs[1].id);
    REQUIRE(slot1 == 1);
    CHECK(feed.row(slot1) != rg::FieldRow{});
    // Field 1 leaves: its slot is freed and cleared, and the waiting field 4 takes it.
    idx.put_tile(tile({recs[0], recs[2], recs[3], recs[4]}));
    feed.update(idx, {2027, 6, 10});
    CHECK(feed.slot_of(recs[1].id) == -1);
    CHECK(feed.slot_of(recs[4].id) == 1);
    CHECK(feed.stats().overflow == 0);
    CHECK(feed.row(1) == row_of(feed, recs[4].id));
    // All leave: every row is zero.
    idx.clear();
    feed.update(idx, {2027, 6, 10});
    CHECK(feed.stats().resident == 0);
    for (int s = 0; s < 4; ++s) CHECK(feed.row(s) == rg::FieldRow{});
}

TEST_CASE("field looks: a layer version moves only when its bytes do", "[fields][field_looks]") {
    rg::FieldTableConfig cfg;
    cfg.layers = 2;
    cfg.width = 8;
    cfg.height = 1; // 2 fields a layer
    auto chain = std::make_shared<rg::FieldLookChain>();
    const auto farm = std::make_shared<StubSource>(looks()->look_id("potatoes"));
    chain->push_back(farm);
    chain->push_back(default_source());
    rg::FieldTableFeed feed(cfg, chain, looks());
    std::vector<g2m::FieldRecord> recs;
    for (int i = 0; i < 4; ++i) recs.push_back(field(300 + i, i));
    rg::FieldIndex idx;
    idx.put_tile(tile(recs));
    feed.update(idx, {2027, 6, 10});
    const auto v0 = feed.layer_version(0), v1 = feed.layer_version(1);
    CHECK(v0 != 0);
    CHECK(v1 != 0);
    // The same answers on a new day (June 10 -> 11 moves BBCH only inside a stage's ramp, so use a held field).
    farm->hold(recs[3].id, 30); // slot 3, layer 1
    const auto asks_before = farm->asks;
    CHECK(feed.update(idx, {2027, 6, 10}) == 1);
    CHECK(farm->asks == asks_before + 1); // only the changed key is re-asked
    CHECK(feed.layer_version(0) == v0);
    CHECK(feed.layer_version(1) != v1);
    CHECK(feed.row(3)[8] == looks()->look_id("potatoes"));
    // Re-holding with the same look asks again but writes the same bytes: no version move.
    const auto v1b = feed.layer_version(1);
    farm->hold(recs[3].id, 30);
    CHECK(feed.update(idx, {2027, 6, 10}) == 0);
    CHECK(feed.layer_version(1) == v1b);
}

TEST_CASE("field looks: the feed changes nothing it reads", "[fields][field_looks]") {
    auto chain = std::make_shared<rg::FieldLookChain>();
    const auto farm = std::make_shared<StubSource>(looks()->look_id("potatoes"));
    std::vector<g2m::FieldRecord> recs;
    for (int i = 0; i < 6; ++i) recs.push_back(field(400 + i, i));
    farm->hold(recs[2].id, 20);
    chain->push_back(farm);
    chain->push_back(default_source());
    rg::FieldIndex idx;
    idx.put_tile(tile(recs));
    const auto rev = idx.revision();
    const auto src_rev = farm->revision();
    const rg::CropConfig crops_before = *crops();
    std::vector<g2m::FieldRecord> before;
    idx.for_each([&](const g2m::FieldRecord& r) { before.push_back(r); });

    rg::FieldTableFeed feed({}, chain, looks());
    for (int d = 1; d <= 20; ++d) feed.update(idx, {2027, 5, d});

    CHECK(idx.revision() == rev);
    CHECK(farm->revision() == src_rev);
    std::vector<g2m::FieldRecord> after;
    idx.for_each([&](const g2m::FieldRecord& r) { after.push_back(r); });
    CHECK(before == after);
    CHECK(crops()->world_seed == crops_before.world_seed);
    CHECK(crops()->crops.size() == crops_before.crops.size());
    // Two feeds over the same inputs hold the same table.
    rg::FieldTableFeed again({}, chain, looks());
    again.update(idx, {2027, 5, 20});
    for (const auto& r : recs) CHECK(row_of(feed, r.id) == row_of(again, r.id));
}
