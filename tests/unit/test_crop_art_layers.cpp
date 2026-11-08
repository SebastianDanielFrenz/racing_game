// tests/unit/test_crop_art_layers.cpp - fields plan F5d, rg/crop_art_layers.h: which picture sits in which layer of the ribbon, canopy and
// impostor arrays, and the impostor frame table the billboard shader reads. The shipped data is the reference: every file named exists
// in data/textures/crop_art, the ribbon layer a look's table row points at is the tuft set and stage's own picture, the canopy
// layers are the canopy tiles the look rows name, and each impostor's frame texel carries its own layer and size.
//
// Recorded sabotages (2026-11-04, relwithdebinfo; each made by hand in the named source, the named cases failed, then reverted):
//   S1  crop_art_layers.cpp crop_ribbon_files: the stage loop outside the set loop (stage-major order)
//         -> "crop art layers: the ribbon layer of a look's tuft stage is its own picture"
//   S2  crop_art_layers.cpp encode_impostor_frames: the h_ref texel at row look_id instead of 16 + look_id
//         -> "crop art layers: the impostor frame table"
//   S3  crop_art_layers.cpp crop_canopy_files: the tile list reversed
//         -> "crop art layers: the canopy layers are the tiles the look rows name"

#include "rg/crop_art_layers.h"
#include "rg/crop_looks.h"
#include "rg/field_crops.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::string root() { return std::string(RG_SOURCE_DIR); }
std::string art_dir() { return root() + "/data/textures/crop_art"; }

const rg::CropLooks& looks() {
    static const rg::CropLooks l = [] {
        std::string err;
        auto v = rg::load_crop_looks(root() + "/data/world/crop_looks.json", &err);
        INFO(err);
        REQUIRE(v);
        return *v;
    }();
    return l;
}

std::vector<rg::CropImpostor> impostors() {
    std::string err;
    auto v = rg::load_crop_impostors(art_dir() + "/impostors.json", &err);
    INFO(err);
    REQUIRE(v);
    return *v;
}

bool has(const std::vector<std::string>& v, const std::string& s) { return std::find(v.begin(), v.end(), s) != v.end(); }

} // namespace

TEST_CASE("crop art layers: every named file exists", "[fields][crop_art_layers]") {
    for (const std::string& f : rg::crop_ribbon_files(looks().art)) CHECK(fs::exists(art_dir() + "/" + f));
    for (const std::string& f : rg::crop_canopy_files(looks().art)) CHECK(fs::exists(art_dir() + "/" + f));
    const auto imp = impostors();
    CHECK(imp.size() == 64);
    for (const rg::CropImpostor& c : imp) CHECK(fs::exists(art_dir() + "/" + c.file));
}

TEST_CASE("crop art layers: the ribbon layer of a look's tuft stage is its own picture", "[fields][crop_art_layers]") {
    const rg::CropArt& art = looks().art;
    const std::vector<std::string> files = rg::crop_ribbon_files(art);
    REQUIRE(files.size() == art.tuft_sets.size() * static_cast<std::size_t>(art.tuft_stages) + art.extra_layers.size());
    std::vector<std::uint8_t> table;
    rg::encode_look_table(looks(), table);
    for (std::size_t i = 0; i < looks().crops.size(); ++i) {
        const rg::CropLook& l = looks().crops[i];
        for (int x = 0; x < rg::kLookTableWidth; x += 7) {
            const int layer = table[(static_cast<std::size_t>(i + 1) * rg::kLookTableWidth + x) * 4 + 3];
            REQUIRE(layer < static_cast<int>(files.size()));
            const rg::LookStage st = rg::CropLooks::stage_at(l, x / 2.5);
            CHECK(files[static_cast<std::size_t>(layer)] == "ribbon_" + art.tuft_sets[static_cast<std::size_t>(l.tuft_set)] + "_" + std::to_string(st.tuft) + ".png");
        }
        // The extra layers the look row names (weed, stubble, straw).
        const std::uint8_t* d = &table[(static_cast<std::size_t>(16 + i + 1) * rg::kLookTableWidth + 3) * 4];
        CHECK(files[d[0]] == "ribbon_weed.png");
        CHECK(files[d[1]] == "ribbon_stubble.png");
        CHECK(files[d[2]] == "ribbon_straw.png");
    }
}

TEST_CASE("crop art layers: the canopy layers are the tiles the look rows name", "[fields][crop_art_layers]") {
    const rg::CropArt& art = looks().art;
    const std::vector<std::string> files = rg::crop_canopy_files(art);
    REQUIRE(files.size() == art.canopy_tiles.size());
    std::vector<std::uint8_t> table;
    rg::encode_look_table(looks(), table);
    for (std::size_t i = 0; i < looks().crops.size(); ++i) {
        const rg::CropLook& l = looks().crops[i];
        const std::uint8_t* c = &table[(static_cast<std::size_t>(16 + i + 1) * rg::kLookTableWidth + 2) * 4];
        CHECK(files[c[1]] == "canopy_" + art.canopy_tiles[static_cast<std::size_t>(l.canopy_tile)] + ".png");
        CHECK(files[c[2]] == "canopy_" + art.canopy_tiles[static_cast<std::size_t>(l.canopy_tile_late)] + ".png");
    }
    // The weed tile of table row 17, texel 5.
    const std::uint8_t* w = &table[(static_cast<std::size_t>(17) * rg::kLookTableWidth + 5) * 4];
    CHECK(files[w[0]] == "canopy_weed_patch.png");
    CHECK(has(files, "canopy_wheat_ears.png"));
}

TEST_CASE("crop art layers: the impostor frame table", "[fields][crop_art_layers]") {
    const auto imp = impostors();
    std::vector<float> frames;
    rg::encode_impostor_frames(imp, frames);
    REQUIRE(frames.size() == static_cast<std::size_t>(rg::kImpostorStages) * rg::kImpostorFrameRows * 4);
    const auto texel = [&frames](int x, int y) { return &frames[(static_cast<std::size_t>(y) * rg::kImpostorStages + x) * 4]; };
    int listed = 0;
    for (std::size_t i = 0; i < imp.size(); ++i) {
        const rg::CropImpostor& c = imp[i];
        const float* a = texel(c.stage, c.look_id);
        CHECK(a[0] == static_cast<float>(i));
        CHECK(a[1] == static_cast<float>(c.width_m));
        CHECK(a[2] == static_cast<float>(c.height_m));
        CHECK(a[3] == static_cast<float>(c.foot_offset_m));
        CHECK(texel(c.stage, 16 + c.look_id)[0] == static_cast<float>(c.h_ref_m));
        ++listed;
    }
    // Every other texel of the look rows has no impostor.
    int without = 0;
    for (int look = 1; look < 16; ++look)
        for (int stage = 0; stage < rg::kImpostorStages; ++stage)
            if (texel(stage, look)[0] < 0.0f) ++without;
    CHECK(listed + without == 15 * rg::kImpostorStages);
    CHECK(texel(0, 0)[0] == -1.0f);
}

TEST_CASE("crop art layers: the impostor loader rejects a malformed sidecar", "[fields][crop_art_layers]") {
    const fs::path dir = fs::temp_directory_path() / "rg_crop_art_layers_test";
    fs::create_directories(dir);
    const auto write = [&dir](const std::string& name, const std::string& text) {
        const fs::path p = dir / name;
        std::ofstream(p) << text;
        return p.string();
    };
    const std::string good = R"({"format":"rg.crop_impostors/1","impostors":[{"look":"a","look_id":1,"stage":0,"file":"x.png","h_ref_m":0.5,"width_m":2.0,"height_m":1.0,"foot_offset_m":0.5}]})";
    std::string err;
    CHECK(rg::load_crop_impostors(write("good.json", good), &err));
    auto bad = [&](const std::string& text) {
        err.clear();
        return !rg::load_crop_impostors(write("bad.json", text), &err) && !err.empty();
    };
    CHECK(bad(R"({"format":"rg.crop_impostors/2","impostors":[]})"));
    CHECK(bad(R"({"format":"rg.crop_impostors/1","impostors":[{"look":"a","look_id":16,"stage":0,"file":"x.png","h_ref_m":0.5,"width_m":2.0,"height_m":1.0,"foot_offset_m":0.5}]})"));
    CHECK(bad(R"({"format":"rg.crop_impostors/1","impostors":[{"look":"a","look_id":1,"stage":5,"file":"x.png","h_ref_m":0.5,"width_m":2.0,"height_m":1.0,"foot_offset_m":0.5}]})"));
    CHECK(bad(R"({"format":"rg.crop_impostors/1","impostors":[{"look":"a","look_id":1,"stage":0,"file":"x.png","h_ref_m":0.0,"width_m":2.0,"height_m":1.0,"foot_offset_m":0.5}]})"));
    CHECK(bad(R"({"format":"rg.crop_impostors/1","impostors":[{"look":"a","look_id":1,"stage":0,"file":"x.png","h_ref_m":0.5,"width_m":2.0,"height_m":1.0}]})"));
    const std::string one = R"({"look":"a","look_id":1,"stage":0,"file":"x.png","h_ref_m":0.5,"width_m":2.0,"height_m":1.0,"foot_offset_m":0.5})";
    CHECK(bad(R"({"format":"rg.crop_impostors/1","impostors":[)" + one + "," + one + "]}"));
    fs::remove_all(dir);
}
