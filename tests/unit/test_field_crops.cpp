// tests/unit/test_field_crops.cpp - fields plan F5, what the medium and high tiers stand on a field (rg/field_crops.h): the band
// rule by which a crop cell hands over from its tufts to its billboard clump, the hash the shaders mirror, the patches a camera
// picks, the tuft and clump layouts, the patch plane, the look texture and the "crops" block of field_render.json. The farm's
// tests/farm/test_crop_page.cpp is the model of the look table, tuft patch, tuft layout and plane cases.
//
// Recorded sabotages (2026-11-04, relwithdebinfo build; each was made by hand in the named source, the named cases failed, then
// it was reverted):
//   S1  field_crops.cpp pick_billboard_patches: the small-cell test `near_mm < mid_hi` written `near_mm < mid_lo`
//         -> "field crops: every cell shows exactly one of tufts, small clump and big clump"
//   S2  field_crops.cpp pick_billboard_patches: the from-test against the nearest point instead of the farthest
//         -> "field crops: every cell shows exactly one of tufts, small clump and big clump", "field crops: billboard patches"
//   S3  field_crops.cpp crop_cell_hash: the second multiplier 0x846ca68b written 0x846ca68d
//         -> "field crops: the cell hash is pinned for the shader mirror"
//   S4  field_crops.cpp crop_cell_unit: the hash's top 24 bits taken as h >> 7
//         -> "field crops: the cell unit is uniform and exact in float", the pin case, the exactly-one case
//   S5  field_crops.cpp crop_band: the band ends at tuft_reach_m - band_m instead of starting there
//         -> "field crops: the band of each tier", the exactly-one case (a cell's tuft swap leaves the band)
//   S6  field_raster_config.cpp: the check that the band starts at or past tuft_full_m disabled
//         -> "field crops: the loader rejects a malformed crops block"
//   S7  field_crops.cpp encode_look_table: rows start at 0 instead of the look id
//         -> "field crops: the look table"
//   S8  field_crops.cpp billboard_layout: the clump at the cell corner (i * cell_m) instead of its centre
//         -> "field crops: billboard clumps stand at the cell centres"

#include "rg/field_crops.h"
#include "rg/field_raster_config.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::string config_path() { return std::string(RG_SOURCE_DIR) + "/data/world/field_render.json"; }

const rg::FieldRasterConfig& cfg() {
    static const rg::FieldRasterConfig c = [] {
        std::string err;
        auto v = rg::load_field_raster_config(config_path(), &err);
        INFO(err);
        REQUIRE(v);
        return *v;
    }();
    return c;
}

const rg::CropLooks& looks() {
    static const rg::CropLooks l = [] {
        std::string err;
        auto v = rg::load_crop_looks(std::string(RG_SOURCE_DIR) + "/data/world/crop_looks.json", &err);
        INFO(err);
        REQUIRE(v);
        return *v;
    }();
    return l;
}

std::string read_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

std::int32_t floor_key(double m, double cell_m) { return static_cast<std::int32_t>(std::floor(m / cell_m)); }

// What a camera shows on one crop cell of the small size: the reference of the shaders' band rule over the patches the view picks.
// Tufts of a small cell stand while its centre is nearer than the cell's tuft swap; its small clump stands from there while the
// big cell holding it is nearer than the big cell's mid swap; the big clump stands from the mid swap to the billboard reach.
struct CellView {
    int tufts = 0, small_clump = 0, big_clump = 0;
};

struct Picks {
    std::map<std::pair<std::int32_t, std::int32_t>, int> tuft;       // patch -> picked
    std::map<std::pair<std::int32_t, std::int32_t>, int> clump[2];   // per density
};

Picks pick_all(const rg::FieldCropConfig& c, const rg::FieldCropTier& t, double ce, double cn, double h) {
    Picks p;
    std::vector<rg::CropPatch> out;
    const auto e_mm = static_cast<std::int64_t>(std::llround(ce * 1000.0)), n_mm = static_cast<std::int64_t>(std::llround(cn * 1000.0));
    if (t.tuft_reach_m > 0.0) {
        rg::pick_tuft_patches(e_mm, n_mm, h, t.tuft_full_m, t.tuft_reach_m, c.patch_mm, out);
        for (const rg::CropPatch& q : out) p.tuft[{q.px, q.py}] = 1;
    }
    if (t.billboards) {
        double start = 0, end = 0;
        rg::crop_band(t, start, end);
        rg::pick_billboard_patches(e_mm, n_mm, h, start, c.mid_m, c.mid_band_m, c.reach_m, c.patch_mm, out);
        for (const rg::CropPatch& q : out) p.clump[q.density][{q.px, q.py}] = 1;
    }
    return p;
}

CellView view_of(const rg::FieldCropConfig& c, const rg::FieldCropTier& t, const Picks& p, double ce, double cn, double h, std::int32_t sx,
                 std::int32_t sy) {
    const double s = c.cell_m[0], b = c.cell_m[1], patch_m = c.patch_mm / 1000.0;
    const std::int32_t ratio = static_cast<std::int32_t>(std::lround(b / s));
    const auto fdiv = [](std::int32_t a, std::int32_t d) { return static_cast<std::int32_t>(std::floor(static_cast<double>(a) / d)); };
    const std::int32_t bx = fdiv(sx, ratio), by = fdiv(sy, ratio);
    const double se = (sx + 0.5) * s, sn = (sy + 0.5) * s, be = (bx + 0.5) * b, bn = (by + 0.5) * b;
    const double ds = std::sqrt((se - ce) * (se - ce) + (sn - cn) * (sn - cn) + h * h);
    const double db = std::sqrt((be - ce) * (be - ce) + (bn - cn) * (bn - cn) + h * h);
    const std::pair<std::int32_t, std::int32_t> patch{floor_key(se, patch_m), floor_key(sn, patch_m)};
    double start = 0, end = 0;
    rg::crop_band(t, start, end);
    const double tuft_swap = rg::crop_band_swap_m(sx, sy, start, end - start);
    const double mid_swap = rg::crop_band_swap_m(bx, by, c.mid_m, c.mid_band_m);
    CellView v;
    v.tufts = (t.tuft_reach_m > 0.0 && p.tuft.count(patch) && ds < tuft_swap) ? 1 : 0;
    v.small_clump = (t.billboards && p.clump[0].count(patch) && ds >= tuft_swap && db < mid_swap) ? 1 : 0;
    v.big_clump = (t.billboards && p.clump[1].count(patch) && db >= mid_swap && db < c.reach_m) ? 1 : 0;
    return v;
}

} // namespace

TEST_CASE("field crops: the crops block of field_render.json loads with the farm's tufts and the F5 billboards", "[fields][field_crops]") {
    const rg::FieldCropConfig& c = cfg().crops;
    CHECK(c.patch_mm == 16000);
    CHECK(c.tufts_full == 4096);
    CHECK(c.tufts_quarter == 1024);
    CHECK(c.lid_range_m == 300.0);
    CHECK(c.cell_m[0] == 2.0);
    CHECK(c.cell_m[1] == 4.0);
    CHECK(c.reach_m == 250.0);
    REQUIRE(c.tiers.size() == 3);
    CHECK(c.tiers[0].id == "billboard");
    CHECK(c.tiers[1].id == "medium");
    CHECK(c.tiers[2].id == "high");
    REQUIRE(c.tier("medium"));
    CHECK(c.tier("medium")->tuft_full_m == 8.0);
    CHECK(c.tier("medium")->tuft_reach_m == 30.0);
    CHECK(c.tier("billboard")->tuft_full_m == 3.0); // medium's thin tufts, a third of its reach, no lid
    CHECK(c.tier("billboard")->tuft_reach_m == 10.0);
    CHECK_FALSE(c.tier("billboard")->lid);
    CHECK(c.tier("high")->tuft_full_m == 16.0);
    CHECK(c.tier("high")->tuft_reach_m == 40.0);
    CHECK(c.tier("low") == nullptr);
    // Every look key, with its size, in the file's order.
    REQUIRE(static_cast<int>(c.look.size()) == rg::kFieldCropLookKeyCount);
    for (int i = 0; i < rg::kFieldCropLookKeyCount; ++i) {
        CHECK(c.look[static_cast<std::size_t>(i)].first == rg::kFieldCropLookKeys[i].name);
        CHECK(static_cast<int>(c.look[static_cast<std::size_t>(i)].second.size()) == rg::kFieldCropLookKeys[i].size);
    }
}

TEST_CASE("field crops: the band of each tier", "[fields][field_crops]") {
    const rg::FieldCropConfig& c = cfg().crops;
    double start = 0, end = 0;
    rg::crop_band(*c.tier("medium"), start, end);
    CHECK(end == 30.0);
    CHECK(start == 30.0 - c.tier("medium")->band_m);
    CHECK(start >= c.tier("medium")->tuft_full_m); // the band never cuts into the full density
    rg::crop_band(*c.tier("high"), start, end);
    CHECK(end == 40.0);
    CHECK(start == 40.0 - c.tier("high")->band_m);
    CHECK(start >= c.tier("high")->tuft_full_m);
    rg::crop_band(*c.tier("billboard"), start, end);
    CHECK(end == 10.0);
    CHECK(start == 10.0 - c.tier("billboard")->band_m);
    CHECK(start >= c.tier("billboard")->tuft_full_m);
    // A tier without tufts (the original billboard tier): billboards from billboard_from_m, no band.
    rg::FieldCropTier bare;
    bare.billboards = true;
    bare.billboard_from_m = 10.0;
    rg::crop_band(bare, start, end);
    CHECK(start == 10.0);
    CHECK(end == 10.0);
    // Tufts without billboards hand over to nothing: no band.
    rg::FieldCropTier t;
    t.tuft_full_m = 8.0;
    t.tuft_reach_m = 30.0;
    t.band_m = 20.0;
    rg::crop_band(t, start, end);
    CHECK(start == 30.0);
    CHECK(end == 30.0);
}

TEST_CASE("field crops: the cell hash is pinned for the shader mirror", "[fields][field_crops]") {
    // The GLSL copy (game/shaders/field/field_crop.gdshaderinc, field_crop_cell_hash) must give these; the Godot band check reads
    // them back from a shader. Values from this implementation, 2026-11-04.
    CHECK(rg::crop_cell_hash(0, 0) == 0u);
    CHECK(rg::crop_cell_hash(1, 0) == 0xb0eedb37u);
    CHECK(rg::crop_cell_hash(0, 1) == 0x7acfe78eu);
    CHECK(rg::crop_cell_hash(-1, -1) == 0x2a7ab2adu);
    CHECK(rg::crop_cell_hash(231424, 2779136) == 0x902d9fc2u);
    CHECK(rg::crop_cell_unit(1, 0) == static_cast<double>(0xb0eedb37u >> 8) / 16777216.0);
}

TEST_CASE("field crops: the cell unit is uniform and exact in float", "[fields][field_crops]") {
    // 100 x 1000 cells of a real field's neighbourhood: ten bins each within 3 % of a tenth, the mean within 0.005 of a half, and
    // neighbours uncorrelated (a striped band would show as a correlation along a row).
    int bins[10] = {};
    double sum = 0, sum_xy = 0;
    int n = 0;
    for (std::int32_t y = 2779136; y < 2779136 + 100; ++y) {
        double prev = rg::crop_cell_unit(231424 - 1, y);
        for (std::int32_t x = 231424; x < 231424 + 1000; ++x) {
            const double u = rg::crop_cell_unit(x, y);
            REQUIRE(u >= 0.0);
            REQUIRE(u < 1.0);
            // A float holds it exactly: the shader's float(h >> 8) / 16777216.0 is the same number.
            CHECK(static_cast<double>(static_cast<float>(u)) == u);
            ++bins[static_cast<int>(u * 10.0)];
            sum += u;
            sum_xy += (u - 0.5) * (prev - 0.5);
            prev = u;
            ++n;
        }
    }
    for (int b : bins) {
        CHECK(b > static_cast<int>(n * 0.097));
        CHECK(b < static_cast<int>(n * 0.103));
    }
    CHECK(std::fabs(sum / n - 0.5) < 0.005);
    CHECK(std::fabs(sum_xy / n / (1.0 / 12.0)) < 0.02);
}

TEST_CASE("field crops: every cell shows exactly one of tufts, small clump and big clump", "[fields][field_crops]") {
    // The planner's rule (2026-11-04): tufts and clump of one place never both show and never both drop out. Walked over every
    // small cell within the billboard reach for cameras at several heights and off-lattice positions, against the patches the
    // view really picks.
    const rg::FieldCropConfig& c = cfg().crops;
    struct Cam {
        double e, n, h;
    };
    const Cam cams[] = {{462848.0 + 7.3, 5558272.0 + 3.1, 1.2}, {462848.0 - 5.0, 5558272.0 + 11.9, 2.0}, {100.7, -33.3, 6.0}, {-8.0, -8.0, 30.0}};
    rg::FieldCropTier bare = *c.tier("billboard"); // the tier without tufts keeps its path covered
    bare.tuft_full_m = 0.0;
    bare.tuft_reach_m = 0.0;
    bare.band_m = 0.0;
    bare.billboard_from_m = 10.0;
    const std::pair<const char*, const rg::FieldCropTier*> tiers[] = {{"medium", c.tier("medium")}, {"high", c.tier("high")},
                                                                      {"billboard", c.tier("billboard")}, {"bare", &bare}};
    for (const auto& [id, tier] : tiers) {
        const rg::FieldCropTier& t = *tier;
        double start = 0, end = 0;
        rg::crop_band(t, start, end);
        for (const Cam& cam : cams) {
            INFO("tier " << id << " camera " << cam.e << ", " << cam.n << " height " << cam.h);
            const Picks p = pick_all(c, t, cam.e, cam.n, cam.h);
            const double r = c.reach_m + 8.0;
            const std::int32_t x0 = floor_key(cam.e - r, c.cell_m[0]), x1 = floor_key(cam.e + r, c.cell_m[0]);
            const std::int32_t y0 = floor_key(cam.n - r, c.cell_m[0]), y1 = floor_key(cam.n + r, c.cell_m[0]);
            int bad = 0, tufts = 0, small = 0, big = 0;
            for (std::int32_t sy = y0; sy <= y1; ++sy)
                for (std::int32_t sx = x0; sx <= x1; ++sx) {
                    const CellView v = view_of(c, t, p, cam.e, cam.n, cam.h, sx, sy);
                    tufts += v.tufts;
                    small += v.small_clump;
                    big += v.big_clump;
                    const int shown = v.tufts + v.small_clump + v.big_clump;
                    // Where a cell must show: its big cell before the billboard reach, and (a tier without tufts) its own centre
                    // past the start. Elsewhere nothing.
                    const std::int32_t ratio = static_cast<std::int32_t>(std::lround(c.cell_m[1] / c.cell_m[0]));
                    const std::int32_t bx = static_cast<std::int32_t>(std::floor(static_cast<double>(sx) / ratio));
                    const std::int32_t by = static_cast<std::int32_t>(std::floor(static_cast<double>(sy) / ratio));
                    const double be = (bx + 0.5) * c.cell_m[1] - cam.e, bn = (by + 0.5) * c.cell_m[1] - cam.n;
                    const double se = (sx + 0.5) * c.cell_m[0] - cam.e, sn = (sy + 0.5) * c.cell_m[0] - cam.n;
                    const double db = std::sqrt(be * be + bn * bn + cam.h * cam.h), ds = std::sqrt(se * se + sn * sn + cam.h * cam.h);
                    const bool want = db < c.reach_m && (t.tuft_reach_m > 0.0 || ds >= start);
                    if (shown != (want ? 1 : 0)) ++bad;
                }
            CHECK(bad == 0);
            // Each kind actually occurs, so the check is not vacuous.
            if (t.tuft_reach_m > 0.0 && cam.h < t.tuft_reach_m) CHECK(tufts > 0);
            CHECK(small > 0);
            CHECK(big > 0);
        }
    }
}

TEST_CASE("field crops: tuft patches", "[fields][field_crops]") {
    // The farm's case: a plain reference over a generous square by each patch's nearest point.
    std::vector<rg::CropPatch> out;
    const double r_full = 16.0, r_quarter = 40.0;
    rg::pick_tuft_patches(8000, 8000, 2.0, r_full, r_quarter, 16000, out);
    REQUIRE_FALSE(out.empty());
    CHECK(out[0] == rg::CropPatch{0, 0, 0});
    const double gf = std::sqrt(r_full * r_full - 4.0), gq = std::sqrt(r_quarter * r_quarter - 4.0);
    std::size_t expected = 0;
    for (int py = -8; py <= 8; ++py)
        for (int px = -8; px <= 8; ++px) {
            const double x0 = px * 16.0, y0 = py * 16.0;
            const double dx = std::max({x0 - 8.0, 0.0, 8.0 - (x0 + 16.0)}), dy = std::max({y0 - 8.0, 0.0, 8.0 - (y0 + 16.0)});
            const double d = std::hypot(dx, dy);
            if (d >= gq) continue;
            ++expected;
            const auto it = std::find_if(out.begin(), out.end(), [&](const rg::CropPatch& p) { return p.px == px && p.py == py; });
            REQUIRE(it != out.end());
            CHECK(it->density == (d < gf ? 0 : 1));
        }
    CHECK(out.size() == expected);
    std::vector<rg::CropPatch> high;
    rg::pick_tuft_patches(8000, 8000, 30.0, r_full, r_quarter, 16000, high);
    CHECK(high.size() < out.size());
    for (const rg::CropPatch& p : high) CHECK(p.density == 1);
    rg::pick_tuft_patches(8000, 8000, 45.0, r_full, r_quarter, 16000, high);
    CHECK(high.empty());
}

TEST_CASE("field crops: billboard patches", "[fields][field_crops]") {
    const rg::FieldCropConfig& c = cfg().crops;
    std::vector<rg::CropPatch> out;
    rg::pick_billboard_patches(8000, 8000, 2.0, 10.0, c.mid_m, c.mid_band_m, c.reach_m, c.patch_mm, out);
    REQUIRE_FALSE(out.empty());
    // Nearest first; a patch in the mid band comes twice, small cells before big.
    for (std::size_t i = 1; i < out.size(); ++i) CHECK_FALSE(out[i] == out[i - 1]);
    int both = 0;
    for (std::size_t i = 1; i < out.size(); ++i)
        if (out[i].px == out[i - 1].px && out[i].py == out[i - 1].py) {
            CHECK(out[i - 1].density == 0);
            CHECK(out[i].density == 1);
            ++both;
        }
    CHECK(both > 0);
    // The patch under the camera has no point past 10 m but its corners (11.3 m): it is picked for small clumps.
    CHECK(out[0] == rg::CropPatch{0, 0, 0});
    // A camera over the reach picks nothing; one high in the ring picks fewer.
    std::vector<rg::CropPatch> high;
    rg::pick_billboard_patches(8000, 8000, 200.0, 10.0, c.mid_m, c.mid_band_m, c.reach_m, c.patch_mm, high);
    CHECK(high.size() < out.size());
    rg::pick_billboard_patches(8000, 8000, 260.0, 10.0, c.mid_m, c.mid_band_m, c.reach_m, c.patch_mm, high);
    CHECK(high.empty());
}

TEST_CASE("field crops: the quarter set of tufts is a subset of the full set", "[fields][field_crops]") {
    std::vector<rg::TuftPlace> full, quarter;
    rg::tuft_layout(4096, 4096, 16.0, full);
    rg::tuft_layout(4096, 1024, 16.0, quarter);
    REQUIRE(full.size() == 4096);
    REQUIRE(quarter.size() == 1024);
    std::size_t q = 0;
    for (std::size_t j = 0; j < 64; j += 2)
        for (std::size_t i = 0; i < 64; i += 2, ++q) {
            CHECK(full[j * 64 + i].x == quarter[q].x);
            CHECK(full[j * 64 + i].z == quarter[q].z);
            CHECK(full[j * 64 + i].yaw == quarter[q].yaw);
        }
    for (std::size_t n = 0; n < full.size(); ++n) {
        const double i = static_cast<double>(n % 64), j = static_cast<double>(n / 64);
        CHECK(full[n].x > i * 0.25);
        CHECK(full[n].x < (i + 1.0) * 0.25);
        CHECK(full[n].z > j * 0.25);
        CHECK(full[n].z < (j + 1.0) * 0.25);
    }
}

TEST_CASE("field crops: billboard clumps stand at the cell centres", "[fields][field_crops]") {
    std::vector<rg::TuftPlace> out;
    rg::billboard_layout(16.0, 2.0, out);
    REQUIRE(out.size() == 64);
    CHECK(out[0].x == 1.0f);
    CHECK(out[0].z == 1.0f);
    CHECK(out[9].x == 3.0f); // second row, second column
    CHECK(out[9].z == 3.0f);
    CHECK(out[63].x == 15.0f);
    CHECK(out[63].z == 15.0f);
    rg::billboard_layout(16.0, 4.0, out);
    REQUIRE(out.size() == 16);
    CHECK(out[5].x == 6.0f);
    CHECK(out[5].z == 6.0f);
}

TEST_CASE("field crops: the plane of a patch", "[fields][field_crops]") {
    const auto h = [](double x, double z) { return 2.0 + 0.1 * x + 0.3 * z; };
    const rg::PatchPlane p = rg::fit_patch_plane(h(0.0, 0.0), h(16.0, 0.0), h(0.0, 16.0), h(16.0, 16.0), 16.0);
    CHECK(std::fabs(p.a - 0.1) < 1e-12);
    CHECK(std::fabs(p.b - 0.3) < 1e-12);
    CHECK(std::fabs(p.c - 2.0) < 1e-12);
    CHECK(p.misfit_m < 1e-12);
    const rg::PatchPlane t = rg::fit_patch_plane(0.0, 0.0, 0.0, 1.0, 16.0);
    CHECK(std::fabs(t.misfit_m - 0.25) < 1e-12);
    CHECK(std::fabs(t.c + 0.25) < 1e-12);
    CHECK(std::fabs((t.c + 16.0 * t.a + 16.0 * t.b) - 0.75) < 1e-12);
}

// fit_patch_ground (F5): the plane through a grid of the terrain under a patch, its misfit measured where the plants stand. Sabotages
// seen to fail (2026-11-04): the mark ignored in the fit -> the masked bump tilts the plane; the misfit taken over every point -> the
// masked case reads 1.6 m.
TEST_CASE("field crops: the ground under a patch", "[fields][field_crops]") {
    constexpr int n = 5;
    const double step = 16.0 / (n - 1);
    double h[n * n];
    const auto fill = [&](auto f) {
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) h[i * n + j] = f(i * step, j * step);
    };
    fill([](double x, double z) { return 2.0 + 0.1 * x - 0.3 * z; });
    const rg::PatchPlane p = rg::fit_patch_ground(h, n, 16.0, nullptr);
    CHECK(std::fabs(p.a - 0.1) < 1e-12);
    CHECK(std::fabs(p.b + 0.3) < 1e-12);
    CHECK(std::fabs(p.c - 2.0) < 1e-12);
    CHECK(p.misfit_m < 1e-12);
    // A 2 m bump in the middle: the corners do not see it, the grid does.
    h[2 * n + 2] += 2.0;
    const rg::PatchPlane corners = rg::fit_patch_plane(h[0], h[(n - 1) * n], h[n - 1], h[n * n - 1], 16.0);
    CHECK(corners.misfit_m < 1e-12);
    const rg::PatchPlane bumped = rg::fit_patch_ground(h, n, 16.0, nullptr);
    CHECK(bumped.misfit_m > 1.5);
    // The bump outside the field (unmarked): the plane through the rest is exact and nothing misfits.
    std::uint8_t mark[n * n];
    for (int k = 0; k < n * n; ++k) mark[k] = 1;
    mark[2 * n + 2] = 0;
    const rg::PatchPlane masked = rg::fit_patch_ground(h, n, 16.0, mark);
    CHECK(std::fabs(masked.a - 0.1) < 1e-12);
    CHECK(std::fabs(masked.b + 0.3) < 1e-12);
    CHECK(masked.misfit_m < 1e-9);
    // Fewer than three marked points: the plane comes from every point, the misfit only from the marked ones.
    for (int k = 0; k < n * n; ++k) mark[k] = 0;
    mark[0] = 1;
    const rg::PatchPlane one = rg::fit_patch_ground(h, n, 16.0, mark);
    CHECK(std::fabs(one.a - bumped.a) < 1e-12);
    CHECK(std::fabs(one.misfit_m - std::fabs(h[0] - one.c)) < 1e-12);
    // None marked: no misfit.
    mark[0] = 0;
    CHECK(rg::fit_patch_ground(h, n, 16.0, mark).misfit_m == 0.0);
}

TEST_CASE("field crops: the look table", "[fields][field_crops]") {
    std::vector<std::uint8_t> t;
    rg::encode_look_table(looks(), t);
    REQUIRE(t.size() == static_cast<std::size_t>(rg::kLookTableWidth) * rg::kLookTableHeight * 4);
    const auto texel = [&t](int x, int y) { return &t[(static_cast<std::size_t>(y) * rg::kLookTableWidth + x) * 4]; };
    CHECK(texel(0, 0)[0] == 0);
    const int wheat_id = looks().look_id("winter_wheat"), beet_id = looks().look_id("sugar_beet"), maize_id = looks().look_id("grain_maize");
    REQUIRE(wheat_id > 0);
    REQUIRE(beet_id > 0);
    REQUIRE(maize_id > 0);
    const rg::CropLook& w = *looks().look(static_cast<std::uint16_t>(wheat_id));
    const rg::LookStage st = rg::CropLooks::stage_at(w, 30.0);
    CHECK(texel(75, wheat_id)[0] == rg::colour_byte(st.rgb.r));
    CHECK(texel(75, wheat_id)[1] == rg::colour_byte(st.rgb.g));
    CHECK(texel(75, wheat_id)[2] == rg::colour_byte(st.rgb.b));
    CHECK(texel(75, wheat_id)[3] == w.tuft_set * looks().art.tuft_stages + st.tuft);
    CHECK(texel(222, wheat_id)[3] == w.tuft_set * looks().art.tuft_stages + rg::CropLooks::stage_at(w, 222.0 / 2.5).tuft);
    const rg::CropLook& beet = *looks().look(static_cast<std::uint16_t>(beet_id));
    CHECK(texel(0, beet_id)[3] == beet.tuft_set * looks().art.tuft_stages + rg::CropLooks::stage_at(beet, 0.0).tuft);
    CHECK(texel(0, 16 + wheat_id)[0] == rg::colour_byte(w.stress_rgb.r));
    CHECK(texel(0, 16 + wheat_id)[3] == w.row_pitch_mm / rg::kLookPitchStepMm);
    CHECK(texel(1, 16 + wheat_id)[3] == static_cast<int>(w.tuft_width * 64.0 + 0.5));
    CHECK(texel(2, 16 + wheat_id)[0] == 0);
    CHECK(texel(2, 16 + maize_id)[0] == 255);
    CHECK(texel(3, 16 + wheat_id)[0] == looks().art.extra_layer("weed"));
    CHECK(texel(3, 16 + wheat_id)[1] == looks().art.extra_layer("stubble"));
    CHECK(texel(3, 16 + wheat_id)[2] == looks().art.extra_layer("straw"));
}

TEST_CASE("field crops: the loader rejects a malformed crops block", "[fields][field_crops]") {
    const std::string text = read_file(config_path());
    REQUIRE_FALSE(text.empty());
    const fs::path dir = fs::temp_directory_path() / "rg_field_crops_config";
    fs::create_directories(dir);
    int n = 0;
    const auto reject = [&](const std::string& from, const std::string& to, const std::string& expect) {
        INFO("replacing " << from);
        REQUIRE(text.find(from) != std::string::npos);
        REQUIRE(text.find(from, text.find(from) + 1) == std::string::npos);
        std::string t = text;
        t.replace(t.find(from), from.size(), to);
        const fs::path file = dir / ("case" + std::to_string(n++) + ".json");
        {
            std::ofstream out(file, std::ios::binary);
            out << t;
        }
        std::string err;
        const auto v = rg::load_field_raster_config(file.string(), &err);
        CHECK_FALSE(v.has_value());
        INFO("error: " << err);
        CHECK(err.find(expect) != std::string::npos);
    };
    reject("\"cell_m\": [2.0, 4.0]", "\"cell_m\": [3.0, 4.0]", "cell");          // 3 m does not divide a 16 m patch
    reject("\"cell_m\": [2.0, 4.0]", "\"cell_m\": [4.0, 2.0]", "cell");          // the big cell is not a multiple of the small
    reject("\"reach_m\": 250.0", "\"reach_m\": 350.0", "reach_m");               // past the lid
    reject("\"mid_band_m\": 20.0", "\"mid_band_m\": 100.0", "mid");              // the mid band runs into the fade
    reject("\"band_m\": 20.0", "\"band_m\": 25.0", "band");                      // medium: the band starts at 5 m, before full density ends at 8 m
    reject("\"tuft_full_m\": 3.0, \"tuft_reach_m\": 10.0", "\"tuft_full_m\": 0.0, \"tuft_reach_m\": 0.0", "billboard_from_m"); // no tufts and no start
    reject("\"band_m\": 7.0", "\"band_m\": 9.0", "band");                    // billboard: the band starts at 1 m, before full density ends at 3 m
    reject("{\"id\": \"high\"", "{\"id\": \"medium\"", "twice");
    reject("\"canopy_tile_m\": 8.0", "\"canopy_tile_m\": [8.0, 1.0]", "canopy_tile_m");
    reject("\"lid_rise\": [0.25, 1.0],", "", "lid_rise");
    reject("\"tufts_quarter\": 1024,", "\"tufts_quarter\": 1024, \"tufts_half\": 2048,", "unknown key \"tufts_half\"");
    reject("\"crops\": \"D: the farm", "\"crop\": \"D: the farm", "no source for \"crops\"");
}
