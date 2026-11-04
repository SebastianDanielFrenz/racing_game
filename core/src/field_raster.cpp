// rg/field_raster.cpp - see rg/field_raster.h. A port of the farm's farm/visual/region_fields.cpp over rg::FieldGeometry;
// the arithmetic of exact_distance, ownership_bias_mm, rasterise, the lookup reference and the angle byte is the
// farm's, line for line.
#include "rg/field_raster.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rg {

namespace {

constexpr double kTwoPi = 6.283185307179586;

std::int64_t floor_div(std::int64_t a, std::int64_t b) noexcept {
    std::int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

std::int32_t floor_mod(std::int32_t a, std::int32_t b) noexcept {
    const std::int32_t m = a % b;
    return m < 0 ? m + b : m;
}

// ---- the farm's heading_step (farming_sim_hud core/src/farm/visual/work_grid.cpp), copied so the angle byte is the
// same integer CORDIC and the raster's bytes match the farm's. A heading of 256 steps over a half turn.
// atan(2^-i) in units of (pi / 2^32), i = 0..15
constexpr std::int64_t kAtanTable[16] = {1073741824, 633866811, 334917815, 170009512, 85334662, 42708931, 21359677, 10680490,
                                         5340327,    2670173,   1335088,   667544,    333772,   166886,   83443,    41722};

std::uint8_t heading_step(std::int16_t nx, std::int16_t ny) noexcept {
    std::int64_t x = nx, y = ny, z = 0;
    if (y < 0 || (y == 0 && x < 0)) { x = -x; y = -y; } // fold into [0, 180 degrees)
    if (x < 0) { // rotate by -90 degrees to bring the vector into CORDIC's range
        const std::int64_t t = x;
        x = y;
        y = -t;
        z = std::int64_t{1} << 31;
    }
    for (int i = 0; i < 16; ++i) {
        const std::int64_t xs = x >> i, ys = y >> i;
        if (y > 0) {
            x += ys;
            y -= xs;
            z += kAtanTable[i];
        } else {
            x -= ys;
            y += xs;
            z -= kAtanTable[i];
        }
    }
    if (z < 0) z = 0;
    const std::int64_t step = (z + (std::int64_t{1} << 23)) >> 24;
    return static_cast<std::uint8_t>(step & 255);
}

constexpr std::uint64_t kFnvBasis = 14695981039346656037ull;
constexpr std::uint64_t kFnvPrime = 1099511628211ull;

std::uint64_t fnv_u64(std::uint64_t h, std::uint64_t v) noexcept {
    for (int i = 0; i < 8; ++i) {
        h ^= (v >> (8 * i)) & 0xFFu;
        h *= kFnvPrime;
    }
    return h;
}

} // namespace

std::uint8_t field_angle_step(double nx, double ny) noexcept {
    const auto sx = static_cast<std::int16_t>(std::lround(nx * 32767.0));
    const auto sy = static_cast<std::int16_t>(std::lround(ny * 32767.0));
    const bool lower = sy < 0 || (sy == 0 && sx < 0);
    const int h = heading_step(sx, sy); // 0..255 over the half turn the vector folds into
    return static_cast<std::uint8_t>((lower ? 128 : 0) + h / 2);
}

std::int32_t id_layer_of(const FieldRasterConfig& cfg, const FieldPageKey& key) noexcept {
    const std::int32_t t = cfg.levels[static_cast<std::size_t>(key.level)].toroid;
    return cfg.level_first_layer(key.level) + floor_mod(key.py, t) * t + floor_mod(key.px, t);
}

std::array<std::uint8_t, 4> id_slot_texel(const FieldPageKey& key) noexcept {
    const auto px = static_cast<std::uint32_t>(key.px), py = static_cast<std::uint32_t>(key.py);
    return {static_cast<std::uint8_t>(px & 255u), static_cast<std::uint8_t>((px >> 8) & 255u), static_cast<std::uint8_t>(py & 255u),
            static_cast<std::uint8_t>((py >> 8) & 255u)};
}

FieldPageKey page_key_at(const FieldRasterConfig& cfg, int level, std::int64_t east_mm, std::int64_t north_mm) noexcept {
    const std::int64_t page = cfg.page_mm(level);
    return {level, static_cast<std::int32_t>(floor_div(east_mm, page)), static_cast<std::int32_t>(floor_div(north_mm, page))};
}

IdTexel decode_id_texel(const FieldRasterConfig& cfg, int level, const std::uint8_t* p) noexcept {
    IdTexel t;
    t.slot_plus1 = static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8);
    const double range_m = static_cast<double>(cfg.sd_range_texels) * static_cast<double>(cfg.levels[static_cast<std::size_t>(level)].texel_mm) / 1000.0;
    t.sd_m = (static_cast<double>(p[2]) - 128.0) * range_m / 127.0;
    const double a = static_cast<double>(p[3]) * (kTwoPi / 256.0);
    t.nx = std::cos(a); // reference path only: the raster stores the byte, the shader decodes it on the GPU
    t.ny = std::sin(a);
    return t;
}

IdSample field_lookup_reference(const FieldRasterConfig& cfg, int level, const IdTexelFetch& fetch, double east_mm, double north_mm) {
    const double ts = static_cast<double>(cfg.levels[static_cast<std::size_t>(level)].texel_mm);
    const auto texel_at = [&](double e, double n, IdTexel& out, double& cx, double& cy) {
        const auto tx = static_cast<std::int64_t>(std::floor(e / ts)), ty = static_cast<std::int64_t>(std::floor(n / ts));
        const std::array<std::uint8_t, 4> b = fetch(tx, ty);
        out = decode_id_texel(cfg, level, b.data());
        cx = (static_cast<double>(tx) + 0.5) * ts;
        cy = (static_cast<double>(ty) + 0.5) * ts;
    };
    IdSample best;
    IdTexel a;
    double cx = 0.0, cy = 0.0;
    texel_at(east_mm, north_mm, a, cx, cy);
    if (a.slot_plus1 == 0) return best; // nothing within two texels of the centre, and the pixel is within one
    const double sd_a = a.sd_m + (a.nx * (east_mm - cx) + a.ny * (north_mm - cy)) / 1000.0;
    best = {a.slot_plus1, sd_a};
    if (sd_a < 0.0) {
        // Outside a's field: the texel one texel further out may hold a neighbour field that contains the pixel. Its
        // centre is up to 1.7 texels away, too far to extrapolate across a thin strip's midline, so the hop is held to
        // what disjoint fields allow: another field (never a's own), no deeper than the pixel is outside a's field
        // (sd_b <= -sd_a: a field disjoint from a's cannot reach further into the pixel's surroundings; equality on a
        // shared edge). Within a texel inside a field an overlapping neighbour no longer wins - an overlap is a data
        // fault, the deeper field keeps every texel beyond. (The farm's lookup hops below one texel without these limits;
        // on the Hessen OSM outlines that put pixels up to 11 m inside fields they lie 4 m outside of - field census F4.)
        IdTexel b;
        double bx = 0.0, by = 0.0;
        texel_at(east_mm - a.nx * ts, north_mm - a.ny * ts, b, bx, by);
        if (b.slot_plus1 != 0 && b.slot_plus1 != a.slot_plus1) {
            const double sd_b = std::min(b.sd_m + (b.nx * (east_mm - bx) + b.ny * (north_mm - by)) / 1000.0, -sd_a);
            if (sd_b > best.sd_m) best = {b.slot_plus1, sd_b};
        }
    }
    return best;
}

FieldRaster::FieldRaster(std::shared_ptr<const FieldGeometry> geometry) : geometry_(std::move(geometry)) {
    if (!geometry_) throw std::invalid_argument("FieldRaster: geometry is required");
}

FieldRaster::Distance FieldRaster::exact_distance(std::size_t row, double east_mm, double north_mm) const noexcept {
    const GeomField& f = geometry_->field(row);
    double best2 = 1.0e300, qx = 0.0, qy = 0.0, bex = 0.0, bey = 0.0;
    bool inside = false;
    const g2m::geom::PointMm* base = geometry_->points().data() + f.first_point;
    const std::uint32_t* sizes = geometry_->ring_sizes().data() + f.first_ring;
    {
        std::uint32_t off = 0;
        for (std::uint32_t r = 0; r < f.ring_count; ++r) {
            const g2m::geom::PointMm* pts = base + off;
            const std::uint32_t n = sizes[r];
            off += n;
            for (std::uint32_t i = 0; i < n; ++i) {
                const g2m::geom::PointMm& a = pts[i];
                const g2m::geom::PointMm& b = pts[i + 1 == n ? 0 : i + 1];
                const double ax = static_cast<double>(a.x) - east_mm, ay = static_cast<double>(a.y) - north_mm;
                const double bx = static_cast<double>(b.x) - east_mm, by = static_cast<double>(b.y) - north_mm;
                const double ex = bx - ax, ey = by - ay;
                const double len2 = ex * ex + ey * ey;
                double t = len2 > 0.0 ? -(ax * ex + ay * ey) / len2 : 0.0;
                t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
                const double cx = ax + ex * t, cy = ay + ey * t; // nearest point on the edge, relative to the point
                const double d2 = cx * cx + cy * cy;
                if (d2 < best2) {
                    best2 = d2;
                    qx = cx;
                    qy = cy;
                    bex = ex;
                    bey = ey;
                }
                // crossing number of a ray to +east from the point, over every ring: the even-odd rule
                if ((ay > 0.0) != (by > 0.0)) {
                    const double xi = ax + (0.0 - ay) * ex / ey;
                    if (xi > 0.0) inside = !inside;
                }
            }
        }
    }
    Distance d;
    const double dist = std::sqrt(best2);
    d.sd_mm = inside ? dist : -dist;
    if (dist > 1.0e-6) {
        // q is the nearest edge point relative to the point: the way to the outline. The sd grows away from it inside and towards it outside.
        const double ux = qx / dist, uy = qy / dist;
        d.nx = inside ? -ux : ux;
        d.ny = inside ? -uy : uy;
    } else {
        // On the outline: the normal of the edge, towards the side that is inside (tested a millimetre off it).
        const double el = std::sqrt(bex * bex + bey * bey);
        const double ux = el > 0.0 ? -bey / el : 1.0, uy = el > 0.0 ? bex / el : 0.0;
        const auto contains = [&](double x, double y) {
            bool in = false;
            std::uint32_t off = 0;
            for (std::uint32_t r = 0; r < f.ring_count; ++r) {
                const g2m::geom::PointMm* pts = base + off;
                const std::uint32_t n = sizes[r];
                off += n;
                for (std::uint32_t i = 0; i < n; ++i) {
                    const g2m::geom::PointMm& a = pts[i];
                    const g2m::geom::PointMm& b = pts[i + 1 == n ? 0 : i + 1];
                    const double ax = static_cast<double>(a.x) - x, ay = static_cast<double>(a.y) - y;
                    const double bx = static_cast<double>(b.x) - x, by = static_cast<double>(b.y) - y;
                    if ((ay > 0.0) != (by > 0.0) && ax + (0.0 - ay) * (bx - ax) / (by - ay) > 0.0) in = !in;
                }
            }
            return in;
        };
        const bool plus_inside = contains(east_mm + ux, north_mm + uy);
        d.nx = plus_inside ? ux : -ux;
        d.ny = plus_inside ? uy : -uy;
    }
    return d;
}

double FieldRaster::ownership_bias_mm(std::size_t row, std::int64_t texel_mm, std::int32_t permille) const noexcept {
    const std::int64_t w = geometry_->field(row).width_mm;
    if (permille <= 0 || w >= texel_mm) return 0.0;
    return static_cast<double>(texel_mm - w) * static_cast<double>(permille) / 1000.0;
}

std::uint64_t FieldRaster::page_signature(const FieldRasterConfig& cfg, const FieldPageKey& key, std::vector<std::uint32_t>& cand) const {
    const std::int64_t ts = cfg.levels[static_cast<std::size_t>(key.level)].texel_mm;
    const std::int64_t page = ts * cfg.id_texels;
    const std::int64_t e0 = static_cast<std::int64_t>(key.px) * page, n0 = static_cast<std::int64_t>(key.py) * page;
    const std::int64_t range = static_cast<std::int64_t>(cfg.sd_range_texels) * ts;
    geometry_->candidates({e0, n0, e0 + page, n0 + page}, range, cand);
    struct Entry {
        std::uint64_t id;
        std::int32_t slot;
        std::uint64_t outline;
    };
    std::vector<Entry> list;
    list.reserve(cand.size());
    for (std::uint32_t row : cand) {
        const GeomField& f = geometry_->field(row);
        list.push_back({f.id, f.slot, f.outline_hash});
    }
    std::sort(list.begin(), list.end(), [](const Entry& a, const Entry& b) { return a.id < b.id; });
    std::uint64_t h = fnv_u64(kFnvBasis, list.size());
    for (const Entry& e : list) h = fnv_u64(fnv_u64(fnv_u64(h, e.id), static_cast<std::uint64_t>(e.slot)), e.outline);
    return h;
}

void FieldRaster::rasterise(const FieldRasterConfig& cfg, const FieldPageKey& key, std::vector<std::uint8_t>& rgba, Scratch& s) const {
    const std::int32_t n = cfg.id_texels;
    const std::int64_t ts = cfg.levels[static_cast<std::size_t>(key.level)].texel_mm;
    const std::int64_t page = ts * n;
    const std::int64_t e0 = static_cast<std::int64_t>(key.px) * page, n0 = static_cast<std::int64_t>(key.py) * page;
    const std::int64_t range = static_cast<std::int64_t>(cfg.sd_range_texels) * ts;
    const std::size_t count = static_cast<std::size_t>(n) * static_cast<std::size_t>(n);
    s.best_sd.assign(count, -1.0e30f);
    s.best_key.assign(count, -1.0e30f);
    s.best_slot_plus1.assign(count, 0u);
    s.best_nx.assign(count, 0.0f);
    s.best_ny.assign(count, 0.0f);
    candidates({e0, n0, e0 + page, n0 + page}, range, s.cand);
    for (std::uint32_t row : s.cand) { // ascending row = ascending slot, so a tie goes to the lower slot
        const GeomField& f = geometry_->field(row);
        const double bias = ownership_bias_mm(row, ts, cfg.thin_bias_permille);
        const std::int64_t i0 = std::max<std::int64_t>(0, floor_div(f.bbox[0] - range - e0, ts)), i1 = std::min<std::int64_t>(n - 1, floor_div(f.bbox[2] + range - e0, ts));
        const std::int64_t j0 = std::max<std::int64_t>(0, floor_div(f.bbox[1] - range - n0, ts)), j1 = std::min<std::int64_t>(n - 1, floor_div(f.bbox[3] + range - n0, ts));
        for (std::int64_t j = j0; j <= j1; ++j) {
            for (std::int64_t i = i0; i <= i1; ++i) {
                const double cx = static_cast<double>(e0) + (static_cast<double>(i) + 0.5) * static_cast<double>(ts);
                const double cy = static_cast<double>(n0) + (static_cast<double>(j) + 0.5) * static_cast<double>(ts);
                const Distance d = exact_distance(row, cx, cy);
                if (d.sd_mm < -static_cast<double>(range)) continue;
                const float sd = static_cast<float>(std::min(d.sd_mm, static_cast<double>(range)));
                const float key_value = static_cast<float>(static_cast<double>(sd) + bias);
                const std::size_t idx = static_cast<std::size_t>(j) * static_cast<std::size_t>(n) + static_cast<std::size_t>(i);
                if (key_value > s.best_key[idx]) {
                    s.best_key[idx] = key_value;
                    s.best_sd[idx] = sd;
                    s.best_slot_plus1[idx] = static_cast<std::uint32_t>(f.slot) + 1u;
                    s.best_nx[idx] = static_cast<float>(d.nx);
                    s.best_ny[idx] = static_cast<float>(d.ny);
                }
            }
        }
    }
    rgba.assign(count * 4, 0);
    const double step = static_cast<double>(range) / 127.0;
    for (std::size_t k = 0; k < count; ++k) {
        if (s.best_slot_plus1[k] == 0) continue;
        std::uint8_t* p = &rgba[k * 4];
        p[0] = static_cast<std::uint8_t>(s.best_slot_plus1[k] & 255u);
        p[1] = static_cast<std::uint8_t>((s.best_slot_plus1[k] >> 8) & 255u);
        p[2] = static_cast<std::uint8_t>(std::clamp<long>(std::lround(128.0 + static_cast<double>(s.best_sd[k]) / step), 0, 255));
        p[3] = field_angle_step(static_cast<double>(s.best_nx[k]), static_cast<double>(s.best_ny[k]));
    }
}

} // namespace rg
