// rg/field_raster_census.cpp - see rg/field_raster_census.h.
#include "rg/field_raster_census.h"

#include "rg/field_raster.h"
#include "rg/field_raster_streamer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <vector>

namespace rg {

namespace {

std::int64_t floor_div(std::int64_t a, std::int64_t b) noexcept {
    std::int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

struct Lcg {
    std::uint64_t s;
    explicit Lcg(std::uint64_t seed) : s(0x2545F4914F6CDD1Dull ^ (seed * 0x9E3779B97F4A7C15ull)) {}
    double next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<double>((s >> 11) & ((1ull << 53) - 1)) / static_cast<double>(1ull << 53);
    }
};

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double rank = std::ceil(p * static_cast<double>(v.size()));
    const std::size_t i = rank < 1.0 ? 0 : std::min(v.size() - 1, static_cast<std::size_t>(rank) - 1);
    return v[i];
}

// The pages of both levels, made on demand, and the shader's lookup over them.
class Pages {
public:
    Pages(const FieldRasterConfig& cfg, const std::shared_ptr<const FieldGeometry>& g) : cfg_(cfg), raster_(g) {}

    IdTexelFetch fetch(int level) {
        return [this, level](std::int64_t tx, std::int64_t ty) -> std::array<std::uint8_t, 4> {
            const std::int64_t n = cfg_.id_texels;
            const FieldPageKey key{level, static_cast<std::int32_t>(floor_div(tx, n)), static_cast<std::int32_t>(floor_div(ty, n))};
            const std::vector<std::uint8_t>& page = page_of(key);
            const std::int64_t i = tx - static_cast<std::int64_t>(key.px) * n, j = ty - static_cast<std::int64_t>(key.py) * n;
            const std::size_t k = (static_cast<std::size_t>(j) * static_cast<std::size_t>(n) + static_cast<std::size_t>(i)) * 4;
            return {page[k], page[k + 1], page[k + 2], page[k + 3]};
        };
    }
    IdSample look(int level, double east_mm, double north_mm) {
        return field_lookup_reference(cfg_, level, fetch(level), east_mm, north_mm);
    }
    const FieldRaster& raster() const { return raster_; }
    std::int32_t rasterised() const { return static_cast<std::int32_t>(pages_.size()); }
    double ms_sum = 0.0, ms_max = 0.0;

private:
    const std::vector<std::uint8_t>& page_of(const FieldPageKey& key) {
        auto it = pages_.find(key);
        if (it != pages_.end()) return it->second;
        std::vector<std::uint8_t> bytes;
        const auto t0 = std::chrono::steady_clock::now();
        raster_.rasterise(cfg_, key, bytes, scratch_);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        ms_sum += ms;
        ms_max = std::max(ms_max, ms);
        return pages_.emplace(key, std::move(bytes)).first->second;
    }

    const FieldRasterConfig& cfg_;
    FieldRaster raster_;
    FieldRaster::Scratch scratch_;
    std::map<FieldPageKey, std::vector<std::uint8_t>> pages_;
};

struct Truth {
    std::uint32_t owner_slot_plus1 = 0; // the raster's rule
    double min_abs_mm = 1.0e18;         // distance to the nearest outline of any field around
};

// The exact answer at a point: the owner by the raster's rule (deepest, depth capped at `range_mm`, lower slot on a tie)
// and the distance to the nearest outline. `rows` is scratch.
Truth exact_truth(const FieldRaster& raster, double e_mm, double n_mm, std::int64_t margin_mm, std::int64_t range_mm, std::vector<std::uint32_t>& rows) {
    Truth t;
    const auto ie = static_cast<std::int64_t>(std::floor(e_mm)), in = static_cast<std::int64_t>(std::floor(n_mm));
    raster.candidates({ie, in, ie, in}, margin_mm, rows);
    double best_depth = 0.0;
    for (std::uint32_t row : rows) {
        const FieldRaster::Distance d = raster.exact_distance(row, e_mm, n_mm);
        t.min_abs_mm = std::min(t.min_abs_mm, std::abs(d.sd_mm));
        const double depth = std::min(d.sd_mm, static_cast<double>(range_mm));
        if (d.sd_mm > 0.0 && depth > best_depth) {
            best_depth = depth;
            t.owner_slot_plus1 = static_cast<std::uint32_t>(raster.geometry().field(row).slot) + 1u;
        }
    }
    return t;
}

struct Edge {
    std::uint32_t row;
    double ax, ay, bx, by, len; // metres
};

} // namespace

FieldCensus field_raster_census(const FieldRasterConfig& cfg, const std::shared_ptr<const FieldGeometry>& geometry, double east_m, double north_m,
                                std::int32_t samples, std::uint64_t seed, double corner_texels) {
    if (!geometry) throw std::invalid_argument("field_raster_census: geometry is required");
    FieldCensus out;
    Pages pages(cfg, geometry);
    const FieldGeometry& g = *geometry;
    const double near_reach = cfg.levels[0].reach_m > 0 ? static_cast<double>(cfg.levels[0].reach_m) : 1.0;
    const double far_end = cfg.fade_m[0];

    // Every outline edge of the fields around the camera, with its length: sampled by length.
    std::vector<Edge> near_edges, far_edges;
    std::vector<double> near_cum, far_cum;
    double near_total = 0.0, far_total = 0.0;
    for (std::size_t row = 0; row < g.size(); ++row) {
        const GeomField& f = g.field(row);
        const double cx = (static_cast<double>(f.bbox[0]) + static_cast<double>(f.bbox[2])) * 0.0005 - east_m;
        const double cy = (static_cast<double>(f.bbox[1]) + static_cast<double>(f.bbox[3])) * 0.0005 - north_m;
        const double half = std::hypot(static_cast<double>(f.bbox[2] - f.bbox[0]), static_cast<double>(f.bbox[3] - f.bbox[1])) * 0.0005;
        if (std::hypot(cx, cy) - half > far_end + 100.0) continue;
        ++out.fields_in_range;
        const g2m::geom::PointMm* base = g.points().data() + f.first_point;
        const std::uint32_t* sizes = g.ring_sizes().data() + f.first_ring;
        std::uint32_t off = 0;
        for (std::uint32_t r = 0; r < f.ring_count; ++r) {
            const std::uint32_t n = sizes[r];
            for (std::uint32_t i = 0; i < n; ++i) {
                const g2m::geom::PointMm& a = base[off + i];
                const g2m::geom::PointMm& b = base[off + (i + 1 == n ? 0 : i + 1)];
                Edge e{static_cast<std::uint32_t>(row), static_cast<double>(a.x) / 1000.0, static_cast<double>(a.y) / 1000.0,
                       static_cast<double>(b.x) / 1000.0, static_cast<double>(b.y) / 1000.0, 0.0};
                e.len = std::hypot(e.bx - e.ax, e.by - e.ay);
                if (e.len <= 0.0) continue;
                const double d = std::hypot((e.ax + e.bx) * 0.5 - east_m, (e.ay + e.by) * 0.5 - north_m);
                if (d < near_reach) {
                    near_total += e.len;
                    near_edges.push_back(e);
                    near_cum.push_back(near_total);
                } else if (d < far_end) {
                    far_total += e.len;
                    far_edges.push_back(e);
                    far_cum.push_back(far_total);
                }
            }
            off += n;
        }
    }

    std::vector<std::uint32_t> rows;
    const auto level_census = [&](int level, const std::vector<Edge>& edges, const std::vector<double>& cum, double total, double r_lo, double r_hi,
                                  std::uint64_t salt, FieldCensusLevel& res) {
        if (edges.empty() || total <= 0.0) return;
        const double texel_m = static_cast<double>(cfg.levels[static_cast<std::size_t>(level)].texel_mm) / 1000.0;
        const std::int64_t range_mm = static_cast<std::int64_t>(cfg.sd_range_texels) * cfg.levels[static_cast<std::size_t>(level)].texel_mm;
        Lcg rng(seed * 8 + salt);
        std::vector<double> errors, errors_long;
        for (std::int32_t i = 0; i < samples; ++i) {
            const double pick = rng.next() * total;
            const std::size_t k = std::min(edges.size() - 1, static_cast<std::size_t>(std::lower_bound(cum.begin(), cum.end(), pick) - cum.begin()));
            const Edge& e = edges[k];
            const double t = rng.next();
            const double d = (rng.next() * 2.0 - 1.0) * 2.0 * texel_m;
            const double px = e.ax + (e.bx - e.ax) * t + (-(e.by - e.ay) / e.len) * d;
            const double py = e.ay + (e.by - e.ay) * t + ((e.bx - e.ax) / e.len) * d;
            const double dist = std::hypot(px - east_m, py - north_m);
            if (dist < r_lo || dist >= r_hi) continue;
            // a corner of its own field: the first-order extrapolation is not meant to be exact there
            const GeomField& f = g.field(e.row);
            bool corner = false;
            for (std::uint32_t v = 0; v < f.point_count && !corner; ++v) {
                const g2m::geom::PointMm& p = g.points()[f.first_point + v];
                corner = std::hypot(static_cast<double>(p.x) / 1000.0 - px, static_cast<double>(p.y) / 1000.0 - py) < corner_texels * texel_m;
            }
            if (corner) continue;
            const Truth truth = exact_truth(pages.raster(), px * 1000.0, py * 1000.0, range_mm, range_mm, rows);
            if (truth.min_abs_mm < 25.0 * texel_m) continue; // on an edge itself the side is a coin toss of the byte step
            const IdSample got = pages.look(level, px * 1000.0, py * 1000.0);
            const std::uint32_t drawn = got.slot_plus1 != 0 && got.sd_m > 0.0 ? got.slot_plus1 : 0u;
            ++res.checked;
            if (drawn != truth.owner_slot_plus1) ++res.wrong;
            if (got.slot_plus1 != 0) {
                for (std::uint32_t row : rows) {
                    if (static_cast<std::uint32_t>(g.field(row).slot) + 1u != got.slot_plus1) continue;
                    const double sd = pages.raster().exact_distance(row, px * 1000.0, py * 1000.0).sd_mm / 1000.0;
                    if (std::abs(sd) < texel_m) {
                        errors.push_back(std::abs(got.sd_m - sd));
                        if (e.len >= 8.0 * texel_m) errors_long.push_back(std::abs(got.sd_m - sd));
                        ++res.measured;
                    }
                    break;
                }
            }
        }
        res.p50 = percentile(errors, 0.50);
        res.p99 = percentile(errors, 0.99);
        res.max = errors.empty() ? 0.0 : *std::max_element(errors.begin(), errors.end());
        res.measured_long = static_cast<std::int32_t>(errors_long.size());
        res.p99_long = percentile(errors_long, 0.99);
    };
    level_census(0, near_edges, near_cum, near_total, 0.0, near_reach, 1, out.near_level);
    level_census(1, far_edges, far_cum, far_total, near_reach, far_end, 2, out.far_level);

    // Near and far agree in the open: uniform points of the near disc more than 1.5 far texels from every outline.
    {
        const double far_texel_m = static_cast<double>(cfg.levels[1].texel_mm) / 1000.0;
        const std::int64_t far_range = static_cast<std::int64_t>(cfg.sd_range_texels) * cfg.levels[1].texel_mm;
        Lcg rng(seed * 8 + 3);
        for (std::int32_t i = 0; i < samples; ++i) {
            const double rr = near_reach * std::sqrt(rng.next()), th = rng.next() * 6.283185307179586;
            const double px = east_m + rr * std::cos(th), py = north_m + rr * std::sin(th);
            const Truth truth = exact_truth(pages.raster(), px * 1000.0, py * 1000.0, far_range, far_range, rows);
            if (truth.min_abs_mm < 1.5 * far_texel_m * 1000.0) continue;
            const auto winner = [&](int level) {
                const IdSample s = pages.look(level, px * 1000.0, py * 1000.0);
                return s.slot_plus1 != 0 && s.sd_m > 0.0 ? s.slot_plus1 : 0u;
            };
            const std::uint32_t a = winner(0), b = winner(1);
            ++out.agree_checked;
            if (a == b) ++out.agree_same;
            if (a != truth.owner_slot_plus1) ++out.agree_near_wrong;
            if (b != truth.owner_slot_plus1) ++out.agree_far_wrong;
        }
    }
    out.pages_rasterised = pages.rasterised();
    out.raster_ms_mean = pages.rasterised() > 0 ? pages.ms_sum / pages.rasterised() : 0.0;
    out.raster_ms_max = pages.ms_max;
    return out;
}

FieldDriveResult field_drive_late_pages(const FieldRasterConfig& cfg, const FieldDriveSpec& spec) {
    FieldDriveResult out;
    FieldRasterStreamer streamer(cfg);
    streamer.set_geometry(FieldGeometry::build_from({})); // no fields: a page is built in microseconds, the virtual clock charges its cost
    const double reach[2] = {spec.near_reach_m > 0.0 ? spec.near_reach_m : static_cast<double>(cfg.levels[0].reach_m),
                             spec.far_reach_m > 0.0 ? spec.far_reach_m : cfg.fade_m[1]};
    const double rad = spec.heading_deg * 3.14159265358979323846 / 180.0;
    const double dir_e = std::cos(rad), dir_n = std::sin(rad);
    const auto camera_at = [&](double t) { return std::make_pair(spec.start_east_m + dir_e * spec.speed_mps * t, spec.start_north_m + dir_n * spec.speed_mps * t); };

    // The renderer's view: which key each layer holds.
    std::vector<FieldPageKey> held(static_cast<std::size_t>(cfg.id_layers_total()));
    std::vector<char> held_valid(held.size(), 0);
    std::vector<FieldRasterPage> taken;
    const auto install = [&](std::size_t max) {
        taken.clear();
        streamer.take_pages(max, taken);
        for (const FieldRasterPage& p : taken) {
            held[static_cast<std::size_t>(p.layer)] = p.key;
            held_valid[static_cast<std::size_t>(p.layer)] = 1;
        }
    };

    // Warm: the window around the start is built and installed.
    {
        const auto c = camera_at(0.0);
        streamer.set_camera(c.first, c.second);
        for (int guard = 0; guard < 10000; ++guard) {
            const bool built = streamer.step();
            install(1u << 20);
            if (!built && !streamer.pending()) break;
        }
    }

    std::set<FieldPageKey> late[2];
    const double dt = 1.0 / spec.frame_hz;
    const double cost_s = spec.raster_ms / 1000.0;
    const std::size_t per_frame = static_cast<std::size_t>(std::max(1, cfg.id_layers_per_frame));
    bool inflight = false;
    double busy_until = 0.0;
    const auto frames = static_cast<std::int32_t>(std::floor(spec.seconds * spec.frame_hz));
    for (std::int32_t f = 1; f <= frames; ++f) {
        const double t = static_cast<double>(f) * dt;
        const auto c = camera_at(t);
        streamer.set_camera(c.first, c.second);
        if (inflight && t >= busy_until) inflight = false; // the page is finished: the renderer can take it
        if (!inflight) install(per_frame);
        if (!inflight && streamer.step()) {
            inflight = true;
            busy_until = t + cost_s;
            ++out.pages_built;
        }
        // The pages the shader reads this frame: those touching the reach disc of each level.
        std::int32_t missing_near = 0;
        for (int level = 0; level < 2; ++level) {
            const std::int64_t page = cfg.page_mm(level);
            const double pm = static_cast<double>(page) / 1000.0;
            const auto px0 = static_cast<std::int64_t>(std::floor((c.first - reach[level]) / pm)), px1 = static_cast<std::int64_t>(std::floor((c.first + reach[level]) / pm));
            const auto py0 = static_cast<std::int64_t>(std::floor((c.second - reach[level]) / pm)), py1 = static_cast<std::int64_t>(std::floor((c.second + reach[level]) / pm));
            for (std::int64_t py = py0; py <= py1; ++py)
                for (std::int64_t px = px0; px <= px1; ++px) {
                    const double dx = std::max({static_cast<double>(px) * pm - c.first, 0.0, c.first - static_cast<double>(px + 1) * pm});
                    const double dy = std::max({static_cast<double>(py) * pm - c.second, 0.0, c.second - static_cast<double>(py + 1) * pm});
                    if (dx * dx + dy * dy >= reach[level] * reach[level]) continue;
                    const FieldPageKey key{level, static_cast<std::int32_t>(px), static_cast<std::int32_t>(py)};
                    const auto layer = static_cast<std::size_t>(id_layer_of(cfg, key));
                    if (held_valid[layer] && held[layer] == key) continue;
                    late[level].insert(key);
                    if (level == 0) ++missing_near;
                }
        }
        if (missing_near > 0) ++out.late_near_frames;
        out.max_missing_near = std::max(out.max_missing_near, missing_near);
    }
    out.frames = frames;
    out.late_near_pages = static_cast<std::int32_t>(late[0].size());
    out.late_far_pages = static_cast<std::int32_t>(late[1].size());
    return out;
}


std::vector<FieldEdgeView> field_long_edges(const FieldGeometry& g, double east_m, double north_m, double min_m, double max_m, double min_length_m,
                                            std::size_t max_count) {
    std::vector<FieldEdgeView> out;
    for (std::size_t row = 0; row < g.size(); ++row) {
        const GeomField& f = g.field(row);
        const g2m::geom::PointMm* base = g.points().data() + f.first_point;
        const std::uint32_t n = g.ring_sizes()[f.first_ring]; // the outer ring
        if (n < 3) continue;
        double area2 = 0.0; // twice the signed area, metres squared: positive = counter-clockwise, the inside on the left
        for (std::uint32_t i = 0; i < n; ++i) {
            const g2m::geom::PointMm& a = base[i];
            const g2m::geom::PointMm& b = base[i + 1 == n ? 0 : i + 1];
            area2 += (static_cast<double>(a.x) * static_cast<double>(b.y) - static_cast<double>(b.x) * static_cast<double>(a.y)) * 1.0e-6;
        }
        const double side = area2 >= 0.0 ? 1.0 : -1.0;
        for (std::uint32_t i = 0; i < n; ++i) {
            const g2m::geom::PointMm& a = base[i];
            const g2m::geom::PointMm& b = base[i + 1 == n ? 0 : i + 1];
            const double dx = static_cast<double>(b.x - a.x) / 1000.0, dy = static_cast<double>(b.y - a.y) / 1000.0;
            const double len = std::hypot(dx, dy);
            if (len < min_length_m) continue;
            FieldEdgeView v;
            v.id = f.id;
            v.mid_east_m = (static_cast<double>(a.x) + static_cast<double>(b.x)) * 0.0005;
            v.mid_north_m = (static_cast<double>(a.y) + static_cast<double>(b.y)) * 0.0005;
            const double d = std::hypot(v.mid_east_m - east_m, v.mid_north_m - north_m);
            if (d < min_m || d > max_m) continue;
            v.in_x = -dy / len * side;
            v.in_y = dx / len * side;
            v.length_m = len;
            out.push_back(v);
        }
    }
    std::stable_sort(out.begin(), out.end(), [](const FieldEdgeView& a, const FieldEdgeView& b) {
        return a.length_m != b.length_m ? a.length_m > b.length_m : a.id < b.id;
    });
    if (out.size() > max_count) out.resize(max_count);
    return out;
}
} // namespace rg
