// rg/field_map.cpp - see rg/field_map.h.
#include "rg/field_map.h"

#include "g2m/layer/field_tile.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <map>
#include <utility>

namespace rg {

namespace {

constexpr std::int64_t kTileMm = 1024 * 1000; // a level-2 tile

constexpr std::uint64_t kFnvBasis = 1469598103934665603ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

void fnv(std::uint64_t& h, std::uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        h ^= (v >> (8 * i)) & 0xFFu;
        h *= kFnvPrime;
    }
}

g2m::geom::BoxMm tile_box(const g2m::TileKey& key) {
    const std::int64_t w = static_cast<std::int64_t>(key.x) * kTileMm;
    const std::int64_t s = static_cast<std::int64_t>(key.y) * kTileMm;
    return g2m::geom::BoxMm{w, s, w + kTileMm - 1, s + kTileMm - 1};
}

std::array<std::uint8_t, 256> make_srgb_table() {
    std::array<std::uint8_t, 256> t{};
    for (int b = 0; b < 256; ++b) {
        const double v = static_cast<double>(b) / 255.0;
        const double lin = v * v;
        const double s = lin <= 0.0031308 ? 12.92 * lin : 1.055 * std::pow(lin, 1.0 / 2.4) - 0.055;
        t[static_cast<std::size_t>(b)] = static_cast<std::uint8_t>(std::clamp(std::lround(s * 255.0), 0L, 255L));
    }
    return t;
}

constexpr std::uint32_t kNoColour = 0xFFFFFFFFu; // in the content key: a field without a colour (rgb is 24 bit)

} // namespace

std::uint8_t field_map_srgb(std::uint8_t row_byte) {
    static const std::array<std::uint8_t, 256> table = make_srgb_table();
    return table[row_byte];
}

std::uint64_t field_map_content_key(const g2m::TileKey& key, const FieldColourSnapshot& snapshot, std::int32_t texels) {
    if (snapshot.index == nullptr) return 0;
    std::vector<const g2m::FieldRecord*> fields;
    snapshot.index->fields_in(tile_box(key), fields);
    std::uint64_t h = kFnvBasis;
    fnv(h, static_cast<std::uint64_t>(key.zone.zone) * 2 + (key.zone.hemisphere == g2m::geo::Hemisphere::North ? 0 : 1));
    fnv(h, static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.x)));
    fnv(h, static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.y)));
    fnv(h, static_cast<std::uint64_t>(texels));
    for (const g2m::FieldRecord* f : fields) {
        fnv(h, f->id);
        fnv(h, snapshot.colour_of(f->id).value_or(kNoColour));
    }
    return h == 0 ? 1 : h; // 0 means "no index"
}

FieldMapTile build_field_map_tile(const g2m::TileKey& key, const FieldColourSnapshot& snapshot, std::int32_t texels) {
    FieldMapTile tile;
    tile.key = key;
    tile.texels = texels;
    tile.content_key = field_map_content_key(key, snapshot, texels);
    const std::size_t n = static_cast<std::size_t>(texels);
    auto rgba = std::make_shared<std::vector<std::uint8_t>>(n * n * 4, std::uint8_t{0});
    if (snapshot.index != nullptr && texels > 0 && kTileMm % texels == 0) {
        const g2m::geom::BoxMm box = tile_box(key);
        std::vector<const g2m::FieldRecord*> fields;
        snapshot.index->fields_in(box, fields); // ascending id: the first field to claim a texel is field_at's answer
        tile.fields = fields.size();
        const std::int64_t t = kTileMm / texels;
        // Texel (col, row): centre (w + col t + t/2, s + (texels - 1 - row) t + t/2), row 0 the northern row.
        std::vector<std::uint8_t> claimed(n * n, 0);
        const auto col_range = [&](std::int64_t lo, std::int64_t hi) {
            // columns whose centre lies in [lo, hi]
            const std::int64_t c0 = std::max<std::int64_t>(0, (lo - box.w - t / 2 + t - 1) / t);
            const std::int64_t c1 = std::min<std::int64_t>(texels - 1, (hi - box.w - t / 2) >= 0 ? (hi - box.w - t / 2) / t : -1);
            return std::pair<std::int64_t, std::int64_t>{c0, c1};
        };
        const auto lift = [&](std::int64_t lo) { return lo < box.w ? box.w : lo; };
        for (const g2m::FieldRecord* f : fields) {
            const std::optional<std::uint32_t> colour = snapshot.colour_of(f->id);
            const auto [c0, c1] = col_range(lift(f->bbox.w), f->bbox.e);
            // rows by their centre's offset from the tile's south edge (k = texels - 1 - row)
            const std::int64_t s_lo = f->bbox.s < box.s ? box.s : f->bbox.s;
            const std::int64_t k0 = std::max<std::int64_t>(0, (s_lo - box.s - t / 2 + t - 1) / t);
            const std::int64_t k1 =
                std::min<std::int64_t>(texels - 1, (f->bbox.n - box.s - t / 2) >= 0 ? (f->bbox.n - box.s - t / 2) / t : -1);
            for (std::int64_t k = k0; k <= k1; ++k) {
                const std::size_t row = n - 1 - static_cast<std::size_t>(k);
                const std::int64_t y = box.s + k * t + t / 2;
                for (std::int64_t c = c0; c <= c1; ++c) {
                    const std::size_t i = row * n + static_cast<std::size_t>(c);
                    if (claimed[i] != 0) continue;
                    const g2m::geom::PointMm p{box.w + c * t + t / 2, y};
                    if (!g2m::field_polygon_contains(f->polygon, p)) continue;
                    claimed[i] = 1;
                    if (!colour) continue; // an uncoloured field keeps the texel transparent, as the colour tier keeps the terrain
                    std::uint8_t* px = rgba->data() + 4 * i;
                    px[0] = field_map_srgb(static_cast<std::uint8_t>((*colour >> 16) & 0xFFu));
                    px[1] = field_map_srgb(static_cast<std::uint8_t>((*colour >> 8) & 0xFFu));
                    px[2] = field_map_srgb(static_cast<std::uint8_t>(*colour & 0xFFu));
                    px[3] = 255;
                    ++tile.coloured_texels;
                }
            }
        }
    }
    tile.rgba = std::move(rgba);
    return tile;
}

std::vector<g2m::TileKey> field_map_tiles_for(g2m::geo::UtmZone zone, double e0, double n0, double cx, double cy, double radius_m) {
    std::vector<g2m::TileKey> out;
    if (!(radius_m >= 0.0) || !std::isfinite(cx) || !std::isfinite(cy)) return out;
    const double e = e0 + cx, n = n0 + cy, tm = static_cast<double>(kTileMm) / 1000.0;
    const auto x0 = static_cast<std::int32_t>(std::floor((e - radius_m) / tm));
    const auto x1 = static_cast<std::int32_t>(std::floor((e + radius_m) / tm));
    const auto y0 = static_cast<std::int32_t>(std::floor((n - radius_m) / tm));
    const auto y1 = static_cast<std::int32_t>(std::floor((n + radius_m) / tm));
    struct Item { double d2; std::int32_t x, y; };
    std::vector<Item> items;
    for (std::int32_t y = y0; y <= y1; ++y)
        for (std::int32_t x = x0; x <= x1; ++x) {
            const double dx = (static_cast<double>(x) + 0.5) * tm - e, dy = (static_cast<double>(y) + 0.5) * tm - n;
            items.push_back({dx * dx + dy * dy, x, y});
        }
    std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) {
        if (a.d2 != b.d2) return a.d2 < b.d2;
        return a.y != b.y ? a.y < b.y : a.x < b.x;
    });
    out.reserve(items.size());
    for (const Item& it : items) {
        g2m::TileKey k;
        k.zone = zone;
        k.level = 2;
        k.x = it.x;
        k.y = it.y;
        out.push_back(k);
    }
    return out;
}

// ---- FieldMapView

FieldMapView::FieldMapView(std::shared_ptr<const FieldColourBoard> board, g2m::geo::UtmZone zone, double e0, double n0,
                           FieldMapConfig config)
    : board_(std::move(board)), zone_(zone), e0_(e0), n0_(n0), config_(config) {
    worker_ = std::thread([this] { worker_main(); });
}

FieldMapView::~FieldMapView() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
}

void FieldMapView::request(double cx, double cy, double radius_m) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::array<double, 3> r{cx, cy, radius_m};
        if (has_request_ && r == request_) return;
        request_ = r;
        has_request_ = true;
        ++request_serial_;
    }
    cv_.notify_all();
}

bool FieldMapView::poll(FieldMapFrame& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_frame_) return false;
    out = std::move(frame_);
    has_frame_ = false;
    return true;
}

bool FieldMapView::wait(FieldMapFrame& out) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [&] {
        return stop_ || (has_frame_ && answered_serial_ == request_serial_ &&
                         answered_version_ == (board_ ? board_->version() : 0));
    });
    if (stop_ && !has_frame_) return false;
    out = std::move(frame_);
    has_frame_ = false;
    return true;
}

void FieldMapView::worker_main() {
    // Built tiles by key: (content key, tile). Kept across frames; trimmed to config_.cache_tiles, farthest first.
    std::map<g2m::TileKey, FieldMapTile> cache;
    std::uint64_t done_serial = 0, done_version = 0;
    std::uint64_t revision = 0;
    for (;;) {
        std::array<double, 3> req{};
        std::uint64_t serial = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            // The board has no signal of its own: look at its version a few times a second.
            cv_.wait_for(lock, std::chrono::milliseconds(250), [&] {
                return stop_ || (has_request_ && request_serial_ != done_serial);
            });
            if (stop_) return;
            if (!has_request_) continue;
            req = request_;
            serial = request_serial_;
        }
        const std::shared_ptr<const FieldColourSnapshot> snap =
            board_ ? board_->current() : std::make_shared<const FieldColourSnapshot>();
        if (serial == done_serial && snap->version == done_version) continue;

        FieldMapFrame frame;
        frame.board_version = snap->version;
        frame.center_x = req[0];
        frame.center_y = req[1];
        frame.radius_m = req[2];
        const std::vector<g2m::TileKey> keys = field_map_tiles_for(zone_, e0_, n0_, req[0], req[1], req[2]);
        for (const g2m::TileKey& key : keys) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (stop_) return;
            }
            if (snap->index == nullptr) break;
            const g2m::geom::BoxMm box = tile_box(key);
            if (!snap->index->complete_at(g2m::geom::PointMm{box.w + kTileMm / 2, box.s + kTileMm / 2})) {
                ++frame.incomplete_tiles;
                continue;
            }
            const std::uint64_t ck = field_map_content_key(key, *snap, config_.texels);
            auto it = cache.find(key);
            if (it == cache.end() || it->second.content_key != ck) {
                FieldMapTile built = build_field_map_tile(key, *snap, config_.texels);
                builds_.fetch_add(1, std::memory_order_relaxed);
                it = cache.insert_or_assign(key, std::move(built)).first;
            }
            frame.tiles.push_back(it->second);
        }
        // Trim: keep the view's tiles, then the nearest others.
        if (cache.size() > static_cast<std::size_t>(std::max(config_.cache_tiles, 1))) {
            const double e = e0_ + req[0], n = n0_ + req[1];
            std::vector<std::pair<double, g2m::TileKey>> order;
            for (const auto& [k, t] : cache) {
                const double dx = (static_cast<double>(k.x) + 0.5) * 1024.0 - e, dy = (static_cast<double>(k.y) + 0.5) * 1024.0 - n;
                order.emplace_back(dx * dx + dy * dy, k);
            }
            std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            const std::size_t keep = std::max(static_cast<std::size_t>(config_.cache_tiles), keys.size());
            for (std::size_t i = keep; i < order.size(); ++i) cache.erase(order[i].second);
        }
        done_serial = serial;
        done_version = snap->version;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            frame.revision = ++revision;
            frame_ = std::move(frame);
            has_frame_ = true;
            answered_serial_ = serial;
            answered_version_ = done_version;
        }
        cv_.notify_all();
    }
}

} // namespace rg
