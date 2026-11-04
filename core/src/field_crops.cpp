// rg/field_crops.cpp - see rg/field_crops.h. encode_look_table, pick_tuft_patches, tuft_layout and fit_patch_plane are the farm's
// (farm/visual/crop_page.cpp) unchanged but for names.
#include "rg/field_crops.h"

#include <algorithm>
#include <cmath>

namespace rg {

namespace {

std::int64_t floor_div(std::int64_t a, std::int64_t b) {
    const std::int64_t q = a / b;
    return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q;
}

std::uint32_t tuft_hash(std::uint32_t i, std::uint32_t salt) noexcept {
    std::uint32_t x = i * 2654435761u + salt * 40503u;
    x = (x ^ (x >> 15)) * 2246822519u;
    x = (x ^ (x >> 13)) * 3266489917u;
    return x ^ (x >> 16);
}

} // namespace

const FieldCropLookKey kFieldCropLookKeys[] = {
    {"tuft_look", 4}, {"tuft_wind", 3}, {"tuft_young", 4}, {"lid", 4}, {"lid_rise", 2}, {"lid_depth", 4},
    {"lid_macro", 2}, {"canopy_tile_m", 1}, {"view_cover", 3}, {"weed_tile", 4}, {"billboard_look", 4},
};
const int kFieldCropLookKeyCount = static_cast<int>(sizeof(kFieldCropLookKeys) / sizeof(kFieldCropLookKeys[0]));

const FieldCropTier* FieldCropConfig::tier(const std::string& id) const {
    for (const FieldCropTier& t : tiers)
        if (t.id == id) return &t;
    return nullptr;
}

void encode_look_table(const CropLooks& looks, std::vector<std::uint8_t>& out) {
    out.assign(static_cast<std::size_t>(kLookTableWidth) * kLookTableHeight * 4, 0);
    const auto texel = [&out](int x, int y) { return &out[(static_cast<std::size_t>(y) * kLookTableWidth + x) * 4]; };
    const auto rgb = [](std::uint8_t* t, const LookRgb& c) {
        t[0] = colour_byte(c.r);
        t[1] = colour_byte(c.g);
        t[2] = colour_byte(c.b);
    };
    const int weed = looks.art.extra_layer("weed"), stubble = looks.art.extra_layer("stubble"), straw = looks.art.extra_layer("straw");
    for (std::size_t i = 0; i < looks.crops.size() && static_cast<int>(i) < CropLooks::kMaxLooks; ++i) {
        const CropLook& l = looks.crops[i];
        const int id = static_cast<int>(i) + 1;
        for (int x = 0; x < kLookTableWidth; ++x) {
            const LookStage st = CropLooks::stage_at(l, static_cast<double>(x) / 2.5);
            std::uint8_t* t = texel(x, id);
            rgb(t, st.rgb);
            t[3] = static_cast<std::uint8_t>(l.tuft_set * looks.art.tuft_stages + st.tuft);
        }
        std::uint8_t* a = texel(0, 16 + id);
        rgb(a, l.stress_rgb);
        a[3] = static_cast<std::uint8_t>(std::clamp(l.row_pitch_mm / kLookPitchStepMm, 1, 255));
        std::uint8_t* b = texel(1, 16 + id);
        rgb(b, l.lodged_rgb);
        b[3] = static_cast<std::uint8_t>(std::clamp<std::int32_t>(static_cast<std::int32_t>(l.tuft_width * 64.0 + 0.5), 1, 255));
        std::uint8_t* c = texel(2, 16 + id);
        c[0] = l.row_snap ? 255 : 0;
        c[1] = static_cast<std::uint8_t>(l.canopy_tile);
        c[2] = static_cast<std::uint8_t>(l.canopy_tile_late);
        std::uint8_t* d = texel(3, 16 + id);
        d[0] = static_cast<std::uint8_t>(std::max(weed, 0));
        d[1] = static_cast<std::uint8_t>(std::max(stubble, 0));
        d[2] = static_cast<std::uint8_t>(std::max(straw, 0));
        std::uint8_t* e = texel(4, 16 + id);
        rgb(e, looks.weed);
        e[3] = static_cast<std::uint8_t>(std::lround(looks.weed_mix * 255.0));
        std::uint8_t* f = texel(5, 16 + id);
        const auto tile = std::find(looks.art.canopy_tiles.begin(), looks.art.canopy_tiles.end(), std::string("weed_patch"));
        f[0] = static_cast<std::uint8_t>(tile == looks.art.canopy_tiles.end() ? 0 : tile - looks.art.canopy_tiles.begin());
        f[1] = static_cast<std::uint8_t>(std::lround(looks.stress_gain * 255.0));
    }
}

std::uint32_t crop_cell_hash(std::int32_t cx, std::int32_t cy) noexcept {
    // lowbias32 over the two keys (the shader: field_crop_cell_hash, uint arithmetic wraps the same way).
    std::uint32_t h = static_cast<std::uint32_t>(cx) * 0x8da6b343u ^ static_cast<std::uint32_t>(cy) * 0xd8163841u;
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    h ^= h >> 16;
    return h;
}

double crop_cell_unit(std::int32_t cx, std::int32_t cy) noexcept {
    return static_cast<double>(crop_cell_hash(cx, cy) >> 8) / 16777216.0;
}

double crop_band_swap_m(std::int32_t cx, std::int32_t cy, double band_start_m, double band_m) noexcept {
    return band_start_m + crop_cell_unit(cx, cy) * band_m;
}

void crop_band(const FieldCropTier& t, double& start_m, double& end_m) noexcept {
    if (t.tuft_reach_m > 0.0) {
        end_m = t.tuft_reach_m;
        start_m = t.billboards ? t.tuft_reach_m - t.band_m : t.tuft_reach_m;
    } else {
        start_m = end_m = t.billboard_from_m;
    }
}

namespace {

// Nearest and farthest distance (mm) from a camera to a patch square, in the ground plane.
void patch_range_mm(std::int64_t cx, std::int64_t cy, std::int64_t x0, std::int64_t y0, std::int64_t size, double& near_mm, double& far_mm) {
    const std::int64_t dx = cx < x0 ? x0 - cx : (cx > x0 + size ? cx - (x0 + size) : 0);
    const std::int64_t dy = cy < y0 ? y0 - cy : (cy > y0 + size ? cy - (y0 + size) : 0);
    const std::int64_t fx = std::max(std::llabs(cx - x0), std::llabs(cx - (x0 + size)));
    const std::int64_t fy = std::max(std::llabs(cy - y0), std::llabs(cy - (y0 + size)));
    near_mm = std::sqrt(static_cast<double>(dx) * static_cast<double>(dx) + static_cast<double>(dy) * static_cast<double>(dy));
    far_mm = std::sqrt(static_cast<double>(fx) * static_cast<double>(fx) + static_cast<double>(fy) * static_cast<double>(fy));
}

// What is left of a 3D radius on the ground at this camera height (0 when the camera is above it).
double ground_radius(double r, double height_m) { return r > 0.0 && height_m < r ? std::sqrt(r * r - height_m * height_m) : 0.0; }

struct Hit {
    std::int64_t d2;
    CropPatch p;
};

void sort_hits(std::vector<Hit>& hits, std::vector<CropPatch>& out) {
    std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) {
        if (a.d2 != b.d2) return a.d2 < b.d2;
        if (a.p.py != b.p.py) return a.p.py < b.p.py;
        if (a.p.px != b.p.px) return a.p.px < b.p.px;
        return a.p.density < b.p.density;
    });
    out.reserve(hits.size());
    for (const Hit& h : hits) out.push_back(h.p);
}

} // namespace

void pick_tuft_patches(std::int64_t camera_east_mm, std::int64_t camera_north_mm, double height_m, double r_full_m, double r_quarter_m, std::int32_t patch_mm,
                       std::vector<CropPatch>& out) {
    out.clear();
    const double reach = std::max(r_full_m, r_quarter_m);
    if (!(reach > 0.0) || patch_mm <= 0 || !(height_m < reach)) return;
    const double r_full = ground_radius(r_full_m, height_m) * 1000.0, r_quarter = ground_radius(r_quarter_m, height_m) * 1000.0;
    const std::int64_t r = static_cast<std::int64_t>(std::max(r_full, r_quarter)) + 1;
    const std::int64_t px0 = floor_div(camera_east_mm - r, patch_mm), px1 = floor_div(camera_east_mm + r, patch_mm);
    const std::int64_t py0 = floor_div(camera_north_mm - r, patch_mm), py1 = floor_div(camera_north_mm + r, patch_mm);
    std::vector<Hit> hits;
    for (std::int64_t py = py0; py <= py1; ++py)
        for (std::int64_t px = px0; px <= px1; ++px) {
            double near_mm = 0, far_mm = 0;
            patch_range_mm(camera_east_mm, camera_north_mm, px * patch_mm, py * patch_mm, patch_mm, near_mm, far_mm);
            CropPatch p{static_cast<std::int32_t>(px), static_cast<std::int32_t>(py), 0};
            if (near_mm < r_full) p.density = 0;
            else if (near_mm < r_quarter) p.density = 1;
            else continue;
            const std::int64_t d = static_cast<std::int64_t>(near_mm);
            hits.push_back({d * d, p});
        }
    sort_hits(hits, out);
}

void pick_billboard_patches(std::int64_t camera_east_mm, std::int64_t camera_north_mm, double height_m, double from_m, double mid_m, double mid_band_m,
                            double reach_m, std::int32_t patch_mm, std::vector<CropPatch>& out) {
    out.clear();
    if (!(reach_m > 0.0) || patch_mm <= 0 || !(height_m < reach_m)) return;
    const double from = ground_radius(from_m, height_m) * 1000.0, reach = ground_radius(reach_m, height_m) * 1000.0;
    // The mid band [mid_m, mid_m + mid_band_m] in 3D: the small cells may show to its end, the big ones from its start.
    const double mid_lo = ground_radius(mid_m, height_m) * 1000.0, mid_hi = ground_radius(mid_m + mid_band_m, height_m) * 1000.0;
    const std::int64_t r = static_cast<std::int64_t>(reach) + 1;
    const std::int64_t px0 = floor_div(camera_east_mm - r, patch_mm), px1 = floor_div(camera_east_mm + r, patch_mm);
    const std::int64_t py0 = floor_div(camera_north_mm - r, patch_mm), py1 = floor_div(camera_north_mm + r, patch_mm);
    std::vector<Hit> hits;
    for (std::int64_t py = py0; py <= py1; ++py)
        for (std::int64_t px = px0; px <= px1; ++px) {
            double near_mm = 0, far_mm = 0;
            patch_range_mm(camera_east_mm, camera_north_mm, px * patch_mm, py * patch_mm, patch_mm, near_mm, far_mm);
            if (far_mm < from || near_mm >= reach) continue;
            const std::int64_t d = static_cast<std::int64_t>(near_mm);
            if (near_mm < mid_hi) hits.push_back({d * d, {static_cast<std::int32_t>(px), static_cast<std::int32_t>(py), 0}});
            if (far_mm >= mid_lo) hits.push_back({d * d, {static_cast<std::int32_t>(px), static_cast<std::int32_t>(py), 1}});
        }
    sort_hits(hits, out);
}

void tuft_layout(std::int32_t tufts_full, std::int32_t tufts, double patch_m, std::vector<TuftPlace>& out) {
    out.clear();
    std::int32_t side = 1;
    while (side * side < tufts_full) ++side;
    std::int32_t stride = 1;
    while ((side / stride) * (side / stride) > tufts) ++stride;
    const double cell = patch_m / static_cast<double>(side);
    out.reserve(static_cast<std::size_t>(tufts));
    for (std::int32_t j = 0; j < side; j += stride)
        for (std::int32_t i = 0; i < side; i += stride) {
            const std::uint32_t id = static_cast<std::uint32_t>(j) * static_cast<std::uint32_t>(side) + static_cast<std::uint32_t>(i);
            const double jx = static_cast<double>(tuft_hash(id, 1) & 0xFFFFu) / 65536.0;
            const double jz = static_cast<double>(tuft_hash(id, 2) & 0xFFFFu) / 65536.0;
            const double ry = static_cast<double>(tuft_hash(id, 3) & 0xFFFFu) / 65536.0;
            // Jitter inside the cell, 0.1 .. 0.9 of it: no tuft leaves its own cell, so two patches never put a tuft on the same spot.
            out.push_back({static_cast<float>((static_cast<double>(i) + 0.1 + 0.8 * jx) * cell), static_cast<float>((static_cast<double>(j) + 0.1 + 0.8 * jz) * cell),
                           static_cast<float>(ry * 6.283185307179586)});
        }
}

void billboard_layout(double patch_m, double cell_m, std::vector<TuftPlace>& out) {
    out.clear();
    const auto n = static_cast<std::int32_t>(std::lround(patch_m / cell_m));
    out.reserve(static_cast<std::size_t>(n) * static_cast<std::size_t>(n));
    for (std::int32_t j = 0; j < n; ++j)
        for (std::int32_t i = 0; i < n; ++i)
            out.push_back({static_cast<float>((i + 0.5) * cell_m), static_cast<float>((j + 0.5) * cell_m), 0.0f});
}

PatchPlane fit_patch_plane(double h_ne, double h_se, double h_nw, double h_sw, double patch_m) noexcept {
    PatchPlane p;
    p.a = ((h_se + h_sw) - (h_ne + h_nw)) / (2.0 * patch_m);
    p.b = ((h_nw + h_sw) - (h_ne + h_se)) / (2.0 * patch_m);
    p.c = 0.25 * (h_ne + h_se + h_nw + h_sw) - 0.5 * patch_m * (p.a + p.b);
    p.misfit_m = 0.25 * std::fabs(h_ne + h_sw - h_se - h_nw);
    return p;
}

PatchPlane fit_patch_ground(const double* heights, int n, double patch_m, const std::uint8_t* mark) noexcept {
    PatchPlane p;
    if (n < 2) return p;
    const double step = patch_m / static_cast<double>(n - 1);
    // Normal equations of h = c + a x + b z over the chosen points; a mark that leaves them singular (too few, or on one line) falls
    // back to every point.
    for (int pass = 0; pass < 2; ++pass) {
        const bool all = pass == 1 || mark == nullptr;
        double s1 = 0, sx = 0, sz = 0, sxx = 0, sxz = 0, szz = 0, sh = 0, sxh = 0, szh = 0;
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                if (!all && mark[i * n + j] == 0) continue;
                const double x = i * step, z = j * step, h = heights[i * n + j];
                s1 += 1;
                sx += x;
                sz += z;
                sxx += x * x;
                sxz += x * z;
                szz += z * z;
                sh += h;
                sxh += x * h;
                szh += z * h;
            }
        }
        // | s1 sx sz  | |c|   |sh |
        // | sx sxx sxz| |a| = |sxh|
        // | sz sxz szz| |b|   |szh|
        const double det = s1 * (sxx * szz - sxz * sxz) - sx * (sx * szz - sxz * sz) + sz * (sx * sxz - sxx * sz);
        if (s1 < 3 || std::fabs(det) < 1e-9 * std::max(1.0, s1 * sxx * szz)) {
            if (all) return p;
            continue;
        }
        p.c = (sh * (sxx * szz - sxz * sxz) - sx * (sxh * szz - sxz * szh) + sz * (sxh * sxz - sxx * szh)) / det;
        p.a = (s1 * (sxh * szz - sxz * szh) - sh * (sx * szz - sxz * sz) + sz * (sx * szh - sxh * sz)) / det;
        p.b = (s1 * (sxx * szh - sxh * sxz) - sx * (sx * szh - sxh * sz) + sh * (sx * sxz - sxx * sz)) / det;
        break;
    }
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j)
            if (mark == nullptr || mark[i * n + j] != 0)
                p.misfit_m = std::max(p.misfit_m, std::fabs(heights[i * n + j] - (p.c + p.a * i * step + p.b * j * step)));
    return p;
}

} // namespace rg
