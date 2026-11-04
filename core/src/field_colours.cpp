// rg/field_colours.cpp - see rg/field_colours.h.
#include "rg/field_colours.h"

#include "g2m/core/geom/exact.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace rg {

std::optional<std::uint32_t> FieldColourSnapshot::colour_of(std::uint64_t field_id) const {
    const auto it = rgb.find(field_id);
    if (it == rgb.end()) return std::nullopt;
    return it->second;
}

std::shared_ptr<const FieldColourSnapshot> FieldColourBoard::current() const {
    std::lock_guard<std::mutex> lock(mu_);
    return current_;
}

std::uint64_t FieldColourBoard::publish(FieldColourSnapshot snapshot) {
    std::lock_guard<std::mutex> lock(mu_);
    const std::uint64_t v = version_.load(std::memory_order_relaxed) + 1;
    snapshot.version = v;
    current_ = std::make_shared<const FieldColourSnapshot>(std::move(snapshot));
    version_.store(v, std::memory_order_release);
    return v;
}

std::uint64_t FieldColourBoard::clear() { return publish(FieldColourSnapshot{}); }

namespace {

std::int64_t floor_mm(double m) { return static_cast<std::int64_t>(std::floor(m * 1000.0)); }

bool box_contains(const g2m::geom::BoxMm& b, const g2m::geom::PointMm& p) {
    return p.x >= b.w && p.x <= b.e && p.y >= b.s && p.y <= b.n;
}

// The chunk's footprint in grid millimetres (the same flooring as the per-vertex points of apply_field_colours).
g2m::geom::BoxMm chunk_box_mm(const RenderChunk& chunk) {
    const auto& mesh = chunk.mesh;
    const std::size_t n = mesh.positions.size() / 3;
    double min_x = std::numeric_limits<double>::infinity(), min_y = min_x;
    double max_x = -min_x, max_y = -min_x;
    for (std::size_t i = 0; i < n; ++i) {
        min_x = std::min(min_x, static_cast<double>(mesh.positions[3 * i]));
        max_x = std::max(max_x, static_cast<double>(mesh.positions[3 * i]));
        min_y = std::min(min_y, static_cast<double>(mesh.positions[3 * i + 1]));
        max_y = std::max(max_y, static_cast<double>(mesh.positions[3 * i + 1]));
    }
    return g2m::geom::BoxMm{floor_mm(mesh.origin[0] + min_x), floor_mm(mesh.origin[1] + min_y),
                            floor_mm(mesh.origin[0] + max_x), floor_mm(mesh.origin[1] + max_y)};
}

// g2m::field_polygon_contains for many points of a few polygons: each field's edges (every ring) are bucketed into
// horizontal bands of its box, and a point runs the same per-edge rule over its own band only. An edge whose y range
// misses the point can neither hold the point nor flip the parity, so skipping it changes nothing: the answer is the
// reference's, bit for bit (test "field colours: the cell grid paints as field_at", sabotage P7). Real OSM fields carry
// tens to hundreds of edges, and the full test per vertex cost 60-77 ms on a far chunk in game.
class BandedPolygons {
public:
    explicit BandedPolygons(const std::vector<const g2m::FieldRecord*>& fields) : fields_(fields), entries_(fields.size()) {}

    // Field k of the list contains p, with p inside the field's box. A field's bands are built on its first test.
    bool contains(std::size_t k, g2m::geom::PointMm p) {
        Entry& e = entries_[k];
        if (e.bands == 0) build(*fields_[k], e);
        const std::uint32_t band = band_of(e, p.y);
        bool inside = false;
        for (std::uint32_t j = band_start_[e.first + band]; j < band_start_[e.first + band + 1]; ++j) {
            const auto& [a, b] = edges_[band_edges_[j]];
            if (p.y < std::min(a.y, b.y) || p.y > std::max(a.y, b.y)) continue;
            const int o = g2m::geom::orient(a, b, p);
            if (o == 0 && p.x >= std::min(a.x, b.x) && p.x <= std::max(a.x, b.x)) return true;
            if (a.y <= p.y && p.y < b.y) { if (o > 0) inside = !inside; }
            else if (b.y <= p.y && p.y < a.y) { if (o < 0) inside = !inside; }
        }
        return inside;
    }

private:
    struct Entry {
        std::int64_t y0 = 0;
        double per_mm = 0.0;     // bands per millimetre of the box's height
        std::uint32_t bands = 0; // 0: not built yet
        std::uint32_t first = 0; // index of the field's first band in band_start_
    };
    // Monotone in y, so an edge's band range always covers the band of every y it spans (the exactness argument
    // needs nothing more than that).
    static std::uint32_t band_of(const Entry& e, std::int64_t y) {
        const double k = std::floor(static_cast<double>(y - e.y0) * e.per_mm);
        return static_cast<std::uint32_t>(std::clamp(k, 0.0, static_cast<double>(e.bands - 1)));
    }
    template <class Fn> static void each_edge(const g2m::FieldRecord& f, Fn&& fn) {
        const auto ring = [&](const g2m::geom::Ring& r) {
            for (std::size_t i = 0, n = r.size(); i < n; ++i) fn(r[i], r[i + 1 == n ? 0 : i + 1]);
        };
        ring(f.polygon.outer);
        for (const auto& h : f.polygon.holes) ring(h);
    }
    void build(const g2m::FieldRecord& f, Entry& e) {
        std::size_t edges = f.polygon.outer.size();
        for (const auto& h : f.polygon.holes) edges += h.size();
        e.bands = static_cast<std::uint32_t>(std::clamp<std::size_t>(edges / 4, 1, 256));
        e.y0 = f.bbox.s;
        e.per_mm = static_cast<double>(e.bands) / (static_cast<double>(f.bbox.n - f.bbox.s) + 1.0);
        e.first = static_cast<std::uint32_t>(band_start_.size());
        const std::size_t base = band_start_.size();
        band_start_.resize(base + e.bands + 1, 0);
        each_edge(f, [&](g2m::geom::PointMm a, g2m::geom::PointMm b) {
            const std::uint32_t hi = band_of(e, std::max(a.y, b.y));
            for (std::uint32_t k = band_of(e, std::min(a.y, b.y)); k <= hi; ++k) ++band_start_[base + k + 1];
        });
        for (std::size_t k = base + 1; k < band_start_.size(); ++k) band_start_[k] += band_start_[k - 1];
        const std::uint32_t offset = static_cast<std::uint32_t>(band_edges_.size());
        band_edges_.resize(offset + band_start_.back());
        fill_.assign(band_start_.begin() + static_cast<std::ptrdiff_t>(base), band_start_.end() - 1);
        each_edge(f, [&](g2m::geom::PointMm a, g2m::geom::PointMm b) {
            const auto id = static_cast<std::uint32_t>(edges_.size());
            edges_.emplace_back(a, b);
            const std::uint32_t hi = band_of(e, std::max(a.y, b.y));
            for (std::uint32_t k = band_of(e, std::min(a.y, b.y)); k <= hi; ++k) band_edges_[offset + fill_[k]++] = id;
        });
        for (std::size_t k = base; k < band_start_.size(); ++k) band_start_[k] += offset;
    }

    const std::vector<const g2m::FieldRecord*>& fields_;
    std::vector<Entry> entries_;
    std::vector<std::uint32_t> band_start_; // per built field: bands + 1 absolute offsets into band_edges_
    std::vector<std::uint32_t> band_edges_; // edge ids, band by band
    std::vector<std::pair<g2m::geom::PointMm, g2m::geom::PointMm>> edges_; // each edge once
    std::vector<std::uint32_t> fill_;
};

} // namespace

FieldColourCount apply_field_colours(RenderChunk& chunk, const FieldColourSnapshot& snapshot) {
    FieldColourCount count;
    if (snapshot.index == nullptr || snapshot.rgb.empty()) return count;
    const auto& mesh = chunk.mesh;
    const std::size_t n = mesh.positions.size() / 3;
    if (n == 0 || chunk.rgba.size() != n) return count;

    std::vector<const g2m::FieldRecord*> candidates;
    snapshot.index->fields_in(chunk_box_mm(chunk), candidates); // ascending id: the first hit is field_at's answer
    count.candidates = candidates.size();
    if (candidates.empty()) return count;

    // A far chunk spans kilometres and a thousand or more fields, so each vertex looks only at the candidates whose
    // box overlaps its cell of a coarse grid over the chunk (about two candidates a cell, at most 64 x 64 cells). A
    // cell's list keeps the ascending id order, so the first hit is still field_at's answer. The plain loop over every
    // candidate is the reference (test "field colours: the cell grid paints as field_at").
    const g2m::geom::BoxMm box = chunk_box_mm(chunk);
    const int cells =
        std::clamp(static_cast<int>(std::ceil(std::sqrt(static_cast<double>(candidates.size()) / 2.0))), 1, 64);
    const double span_x = static_cast<double>(box.e - box.w) + 1.0;
    const double span_y = static_cast<double>(box.n - box.s) + 1.0;
    const auto cell_of = [&](std::int64_t v, std::int64_t lo, double span) {
        return std::clamp(static_cast<int>(std::floor(static_cast<double>(v - lo) / span * cells)), 0, cells - 1);
    };
    std::vector<std::uint32_t> start(static_cast<std::size_t>(cells) * cells + 1, 0);
    for (const g2m::FieldRecord* f : candidates)
        for (int cy = cell_of(f->bbox.s, box.s, span_y); cy <= cell_of(f->bbox.n, box.s, span_y); ++cy)
            for (int cx = cell_of(f->bbox.w, box.w, span_x); cx <= cell_of(f->bbox.e, box.w, span_x); ++cx)
                ++start[static_cast<std::size_t>(cy) * cells + cx + 1];
    for (std::size_t c = 1; c < start.size(); ++c) start[c] += start[c - 1];
    std::vector<std::uint32_t> list(start.back());
    std::vector<std::uint32_t> fill(start.begin(), start.end() - 1);
    for (std::uint32_t k = 0; k < candidates.size(); ++k) {
        const auto& b = candidates[k]->bbox;
        for (int cy = cell_of(b.s, box.s, span_y); cy <= cell_of(b.n, box.s, span_y); ++cy)
            for (int cx = cell_of(b.w, box.w, span_x); cx <= cell_of(b.e, box.w, span_x); ++cx)
                list[fill[static_cast<std::size_t>(cy) * cells + cx]++] = k;
    }

    BandedPolygons polygons(candidates);

    for (std::size_t i = 0; i < n; ++i) {
        std::uint32_t& px = chunk.rgba[i];
        if ((px & 0xFFu) != kNaturalKindAlpha) continue;
        const g2m::geom::PointMm p{floor_mm(mesh.origin[0] + static_cast<double>(mesh.positions[3 * i])),
                                   floor_mm(mesh.origin[1] + static_cast<double>(mesh.positions[3 * i + 1]))};
        const std::size_t c = static_cast<std::size_t>(cell_of(p.y, box.s, span_y)) * cells + cell_of(p.x, box.w, span_x);
        for (std::uint32_t e = start[c]; e < start[c + 1]; ++e) {
            const g2m::FieldRecord* f = candidates[list[e]];
            if (!box_contains(f->bbox, p) || !polygons.contains(list[e], p)) continue;
            if (const auto c = snapshot.colour_of(f->id)) {
                px = (*c << 8) | kFieldKindAlpha;
                ++count.coloured;
            }
            break;
        }
    }
    return count;
}

bool field_colours_may_change(const RenderChunk& chunk, const FieldColourSnapshot& snapshot) {
    for (const std::uint32_t px : chunk.rgba)
        if ((px & 0xFFu) == kFieldKindAlpha) return true;
    const std::size_t n = chunk.mesh.positions.size() / 3;
    if (snapshot.index == nullptr || snapshot.rgb.empty() || n == 0 || chunk.rgba.size() != n) return false;
    std::vector<const g2m::FieldRecord*> candidates;
    snapshot.index->fields_in(chunk_box_mm(chunk), candidates);
    return !candidates.empty();
}

} // namespace rg
