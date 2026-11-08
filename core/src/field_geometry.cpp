// rg/field_geometry.cpp - see rg/field_geometry.h.
#include "rg/field_geometry.h"

#include "g2m/core/geom/exact.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rg {

namespace {

constexpr std::uint64_t kFnvBasis = 14695981039346656037ull;
constexpr std::uint64_t kFnvPrime = 1099511628211ull;

std::uint64_t fnv_u64(std::uint64_t h, std::uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        h ^= (v >> (8 * i)) & 0xFFu;
        h *= kFnvPrime;
    }
    return h;
}

std::int64_t floor_div(std::int64_t a, std::int64_t b) noexcept {
    std::int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

// The raster stores slot + 1 in 16 bits.
constexpr std::int32_t kMaxRasterSlot = 65534;

double ring_length_mm(const g2m::geom::Ring& ring) {
    double len = 0.0;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const g2m::geom::PointMm& a = ring[i];
        const g2m::geom::PointMm& b = ring[(i + 1) % ring.size()];
        len += std::hypot(static_cast<double>(b.x - a.x), static_cast<double>(b.y - a.y));
    }
    return len;
}

} // namespace

std::shared_ptr<const FieldGeometry> FieldGeometry::build(const FieldIndex& index, const FieldTableFeed& feed) {
    std::vector<Ref> refs;
    index.for_each([&](const g2m::FieldRecord& r) { refs.push_back({r.id, feed.slot_of(r.id), &r.polygon}); });
    return assemble(std::move(refs));
}

std::shared_ptr<const FieldGeometry> FieldGeometry::build_from(std::vector<Source> sources) {
    std::vector<Ref> refs;
    refs.reserve(sources.size());
    for (const Source& s : sources) refs.push_back({s.id, s.slot, &s.polygon});
    return assemble(std::move(refs));
}

std::shared_ptr<const FieldGeometry> FieldGeometry::assemble(std::vector<Ref> refs) {
    auto out = std::make_shared<FieldGeometry>();
    FieldGeometry& g = *out;
    std::vector<Ref> kept;
    kept.reserve(refs.size());
    for (const Ref& r : refs) {
        if (r.polygon->outer.size() < 3) {
            ++g.skipped_degenerate_;
            continue;
        }
        if (r.slot < 0 || r.slot > kMaxRasterSlot) {
            ++g.skipped_no_slot_;
            continue;
        }
        kept.push_back(r);
    }
    std::sort(kept.begin(), kept.end(), [](const Ref& a, const Ref& b) { return a.slot < b.slot; });
    for (std::size_t i = 1; i < kept.size(); ++i)
        if (kept[i].slot == kept[i - 1].slot) throw std::invalid_argument("FieldGeometry: two fields with one slot");

    g.fields_.reserve(kept.size());
    std::uint64_t content = kFnvBasis;
    for (const Ref& r : kept) {
        const g2m::FieldPolygon& poly = *r.polygon;
        GeomField f;
        f.id = r.id;
        f.slot = r.slot;
        f.first_point = static_cast<std::uint32_t>(g.points_.size());
        f.first_ring = static_cast<std::uint32_t>(g.ring_sizes_.size());
        f.ring_count = 1;
        f.point_count = static_cast<std::uint32_t>(poly.outer.size());
        g.ring_sizes_.push_back(f.point_count);
        f.bbox = {poly.outer[0].x, poly.outer[0].y, poly.outer[0].x, poly.outer[0].y};
        for (const g2m::geom::PointMm& p : poly.outer) {
            g.points_.push_back(p);
            f.bbox[0] = std::min(f.bbox[0], p.x);
            f.bbox[1] = std::min(f.bbox[1], p.y);
            f.bbox[2] = std::max(f.bbox[2], p.x);
            f.bbox[3] = std::max(f.bbox[3], p.y);
        }
        for (const g2m::geom::Ring& hole : poly.holes) { // the bbox is the outer ring's; a hole lies inside it
            if (hole.size() < 3) continue;
            g.ring_sizes_.push_back(static_cast<std::uint32_t>(hole.size()));
            g.points_.insert(g.points_.end(), hole.begin(), hole.end());
            f.point_count += static_cast<std::uint32_t>(hole.size());
            ++f.ring_count;
        }
        f.area_mm2 = static_cast<std::int64_t>(g2m::field_polygon_area_mm2(poly));
        {   // mean width 2A/P over all rings
            double perimeter = ring_length_mm(poly.outer);
            for (const g2m::geom::Ring& hole : poly.holes)
                if (hole.size() >= 3) perimeter += ring_length_mm(hole);
            f.width_mm = perimeter > 0.0 ? static_cast<std::int64_t>(2.0 * static_cast<double>(f.area_mm2) / perimeter) : 0;
        }
        {
            std::uint64_t h = fnv_u64(kFnvBasis, f.ring_count);
            for (std::uint32_t k = 0; k < f.ring_count; ++k) h = fnv_u64(h, g.ring_sizes_[f.first_ring + k]);
            for (std::uint32_t k = 0; k < f.point_count; ++k) {
                const g2m::geom::PointMm& p = g.points_[f.first_point + k];
                h = fnv_u64(fnv_u64(h, static_cast<std::uint64_t>(p.x)), static_cast<std::uint64_t>(p.y));
            }
            f.outline_hash = h;
        }
        content = fnv_u64(fnv_u64(fnv_u64(content, f.id), static_cast<std::uint64_t>(f.slot)), f.outline_hash);
        g.fields_.push_back(f);
    }
    g.content_hash_ = content;

    g.by_id_.reserve(g.fields_.size());
    for (std::size_t i = 0; i < g.fields_.size(); ++i) g.by_id_.push_back({g.fields_[i].id, static_cast<std::uint32_t>(i)});
    std::sort(g.by_id_.begin(), g.by_id_.end());
    for (std::size_t i = 0; i < g.fields_.size(); ++i) {
        const GeomField& f = g.fields_[i];
        const std::int64_t bx0 = floor_div(f.bbox[0], kBinMm), bx1 = floor_div(f.bbox[2], kBinMm);
        const std::int64_t by0 = floor_div(f.bbox[1], kBinMm), by1 = floor_div(f.bbox[3], kBinMm);
        for (std::int64_t by = by0; by <= by1; ++by)
            for (std::int64_t bx = bx0; bx <= bx1; ++bx) g.bins_[bin_key(bx, by)].push_back(static_cast<std::uint32_t>(i)); // rows ascend
    }
    return out;
}

std::int64_t FieldGeometry::row_of(std::uint64_t id) const noexcept {
    const auto it = std::lower_bound(by_id_.begin(), by_id_.end(), std::make_pair(id, std::uint32_t{0}));
    return it != by_id_.end() && it->first == id ? static_cast<std::int64_t>(it->second) : -1;
}

void FieldGeometry::candidates(const std::array<std::int64_t, 4>& box, std::int64_t margin_mm, std::vector<std::uint32_t>& out) const {
    out.clear();
    const std::int64_t x0 = box[0] - margin_mm, y0 = box[1] - margin_mm, x1 = box[2] + margin_mm, y1 = box[3] + margin_mm;
    const std::int64_t bx0 = floor_div(x0, kBinMm), bx1 = floor_div(x1, kBinMm), by0 = floor_div(y0, kBinMm), by1 = floor_div(y1, kBinMm);
    for (std::int64_t by = by0; by <= by1; ++by) {
        for (std::int64_t bx = bx0; bx <= bx1; ++bx) {
            const auto it = bins_.find(bin_key(bx, by));
            if (it == bins_.end()) continue;
            for (std::uint32_t row : it->second) {
                const GeomField& f = fields_[row];
                if (f.bbox[2] < x0 || f.bbox[0] > x1 || f.bbox[3] < y0 || f.bbox[1] > y1) continue;
                out.push_back(row);
            }
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
}

bool FieldGeometry::contains(std::int64_t east_mm, std::int64_t north_mm, std::vector<std::uint32_t>& scratch) const {
    candidates({east_mm, north_mm, east_mm, north_mm}, 0, scratch);
    const g2m::geom::PointMm p{east_mm, north_mm};
    for (std::uint32_t row : scratch) {
        const GeomField& f = fields_[row];
        int winding = 0;
        std::uint32_t first = f.first_point;
        for (std::uint32_t r = 0; r < f.ring_count; ++r) {
            const std::uint32_t n = ring_sizes_[f.first_ring + r];
            for (std::uint32_t i = 0; i < n; ++i) {
                const g2m::geom::PointMm a = points_[first + i], b = points_[first + (i + 1) % n];
                const int o = g2m::geom::orient(a, b, p);
                if (o == 0 && std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) && std::min(a.y, b.y) <= p.y && p.y <= std::max(a.y, b.y))
                    return true; // on the outline
                if (a.y <= p.y) {
                    if (b.y > p.y && o > 0) ++winding;
                } else if (b.y <= p.y && o < 0) {
                    --winding;
                }
            }
            first += n;
        }
        if (winding != 0) return true;
    }
    return false;
}

} // namespace rg
