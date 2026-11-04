// rg/field_streamer.cpp - see rg/field_streamer.h.
#include "rg/field_streamer.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

namespace rg {

namespace {

bool same_day(const CivilDate& a, const CivilDate& b) { return a.year == b.year && a.month == b.month && a.day == b.day; }

std::int64_t to_mm(double m) { return static_cast<std::int64_t>(std::floor(m * 1000.0)); }

g2m::geom::BoxMm focus_box(double e, double n, double reach_m) {
    return g2m::geom::BoxMm{to_mm(e - reach_m), to_mm(n - reach_m), to_mm(e + reach_m), to_mm(n + reach_m)};
}

} // namespace

FieldStreamer::FieldStreamer(FieldStreamerConfig config, g2m::geo::UtmZone zone, FieldTileFetch fetch,
                             std::shared_ptr<const FieldLookChain> chain, std::shared_ptr<const CropLooks> looks,
                             std::shared_ptr<FieldColourBoard> board)
    : config_(config), zone_(zone), fetch_(std::move(fetch)), chain_(std::move(chain)), looks_(std::move(looks)),
      board_(std::move(board)) {
    if (!fetch_ || !chain_ || !looks_ || !board_)
        throw std::invalid_argument("FieldStreamer: fetch, chain, looks and board are required");
    if (!(config_.reach_m > 0.0) || !(config_.reselect_m > 0.0) || config_.fetches_per_step < 1)
        throw std::invalid_argument("FieldStreamer: reach_m and reselect_m > 0, fetches_per_step >= 1");
}

FieldStreamer::~FieldStreamer() { stop(); }

void FieldStreamer::wake() { cv_.notify_one(); }

void FieldStreamer::set_focus(double easting_m, double northing_m) {
    if (!std::isfinite(easting_m) || !std::isfinite(northing_m)) return;
    {
        std::lock_guard<std::mutex> lock(mu_);
        // Moves below 1 m do not wake the worker (it reselects only after reselect_m anyway).
        if (focus_ && std::hypot(focus_->first - easting_m, focus_->second - northing_m) < 1.0) return;
        focus_ = std::make_pair(easting_m, northing_m);
        ++input_serial_;
    }
    wake();
}

void FieldStreamer::set_day(const CivilDate& day) {
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (day_ && same_day(*day_, day)) return;
        day_ = day;
        ++input_serial_;
    }
    wake();
}

void FieldStreamer::set_enabled(bool enabled) {
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (enabled_ == enabled) return;
        enabled_ = enabled;
        ++input_serial_;
    }
    wake();
}

bool FieldStreamer::pending() const {
    std::lock_guard<std::mutex> lock(mu_);
    return input_serial_ != seen_serial_ || dirty_;
}

void FieldStreamer::publish(const CivilDate& day) {
    FieldColourSnapshot snap;
    snap.day = day;
    snap.index = std::make_shared<const FieldIndex>(index_); // the tiles are shared, the records stay where they are
    {
        // The raster's input: the fields with a slot. A day change moves rows, not outlines or slots, so the previous
        // geometry is handed on when the new one hashes the same (the raster worker then has nothing to look at).
        auto geometry = FieldGeometry::build(index_, *feed_);
        if (geometry_ && geometry_->content_hash() == geometry->content_hash()) geometry = geometry_;
        geometry_ = geometry;
        snap.geometry = std::move(geometry);
    }
    index_.for_each([&](const g2m::FieldRecord& r) {
        if (!feed_->held(r.id)) return;
        const FieldRow row = feed_->row(feed_->slot_of(r.id));
        snap.rgb.emplace(r.id, (static_cast<std::uint32_t>(row[0]) << 16) | (static_cast<std::uint32_t>(row[1]) << 8) | row[2]);
    });
    if (config_.trend) {
        const WeatherTrendDay t = config_.trend->day(day);
        snap.grass_dryness = std::clamp(t.dryness * config_.trend->desc().grass_dryness, 0.0, 1.0);
        snap.trend_shift_days = t.shift_days;
        snap.trend_water30_index = t.water30_index;
        snap.trend_water90_index = t.water90_index;
    }
    const std::size_t coloured = snap.rgb.size();
    const std::uint64_t v = board_->publish(std::move(snap));
    published_index_revision_ = index_.revision();
    std::lock_guard<std::mutex> lock(mu_);
    stats_.coloured = coloured;
    stats_.board_version = v;
    ++stats_.publishes;
}

bool FieldStreamer::step() {
    const auto t0 = std::chrono::steady_clock::now();
    std::optional<std::pair<double, double>> focus;
    std::optional<CivilDate> day;
    bool enabled = true;
    {
        std::lock_guard<std::mutex> lock(mu_);
        focus = focus_;
        day = day_;
        enabled = enabled_;
        seen_serial_ = input_serial_;
        ++stats_.steps;
    }
    const auto finish = [&](bool published, std::size_t failed) {
        std::lock_guard<std::mutex> lock(mu_);
        stats_.tiles_wanted = wanted_.size();
        stats_.tiles_resident = index_.tile_count();
        stats_.tiles_failed = failed;
        stats_.fields = index_.field_count();
        stats_.overflow = feed_ ? feed_->stats().overflow : 0;
        stats_.last_step_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return published;
    };

    if (!enabled) {
        if (!was_enabled_) return finish(false, 0);
        was_enabled_ = false;
        index_.clear();
        resident_keys_.clear();
        {
            std::lock_guard<std::mutex> lock(mu_);
            feed_.reset();
        }
        geometry_.reset();
        wanted_.clear();
        failed_.clear();
        selected_at_.reset();
        published_index_revision_ = ~0ull;
        {
            std::lock_guard<std::mutex> lock(mu_);
            dirty_ = false;
        }
        const std::uint64_t v = board_->clear();
        {
            std::lock_guard<std::mutex> lock(mu_);
            stats_.coloured = 0;
            stats_.board_version = v;
            ++stats_.publishes;
        }
        return finish(true, 0);
    }
    was_enabled_ = true;
    if (!focus || !day) return finish(false, 0);
    if (!feed_) {
        auto fresh = std::make_shared<FieldTableFeed>(config_.table, chain_, looks_);
        std::lock_guard<std::mutex> lock(mu_);
        feed_ = std::move(fresh);
    }

    // 1. The wanted tiles, nearest first; tiles more than one tile outside them leave.
    if (!selected_at_ ||
        std::hypot(selected_at_->first - focus->first, selected_at_->second - focus->second) >= config_.reselect_m) {
        selected_at_ = focus;
        const auto box = focus_box(focus->first, focus->second, config_.reach_m);
        const int radius = FieldIndex::neighbour_radius();
        wanted_ = FieldIndex::keys_for(zone_, box, radius);
        const double tile_m = FieldIndex::kTileM;
        const auto dist2 = [&](const g2m::TileKey& k) {
            const double dx = (static_cast<double>(k.x) + 0.5) * tile_m - focus->first;
            const double dy = (static_cast<double>(k.y) + 0.5) * tile_m - focus->second;
            return dx * dx + dy * dy;
        };
        std::stable_sort(wanted_.begin(), wanted_.end(),
                         [&](const g2m::TileKey& a, const g2m::TileKey& b) { return dist2(a) < dist2(b); });
        const auto keep_list = FieldIndex::keys_for(zone_, box, radius + 1);
        const std::set<g2m::TileKey> keep(keep_list.begin(), keep_list.end());
        std::vector<g2m::TileKey> leave;
        for (const auto& k : resident_keys_)
            if (!keep.contains(k)) leave.push_back(k);
        for (const auto& k : leave) {
            index_.drop_tile(k);
            resident_keys_.erase(k);
        }
        for (auto it = failed_.begin(); it != failed_.end();)
            it = keep.contains(it->first) ? std::next(it) : failed_.erase(it);
    }

    // 2. Up to fetches_per_step missing tiles.
    const auto now = std::chrono::steady_clock::now();
    int fetched = 0;
    bool missing = false;
    for (const auto& key : wanted_) {
        if (resident_keys_.contains(key)) continue;
        const auto f = failed_.find(key);
        if (f != failed_.end() && now < f->second) continue;
        if (fetched >= config_.fetches_per_step) {
            missing = true;
            break;
        }
        ++fetched;
        auto tile = fetch_(key);
        {
            std::lock_guard<std::mutex> lock(mu_);
            ++stats_.fetches;
        }
        if (!tile) {
            failed_[key] = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                     std::chrono::duration<double>(config_.retry_s));
            continue;
        }
        failed_.erase(key);
        if (tile->key == key) index_.put_tile(std::move(tile));
        else index_.put_empty(key);
        resident_keys_.insert(key);
    }

    // 3. The rows for the day; publish when the tile set or a row changed.
    const std::size_t rows_changed = feed_->update(index_, *day);
    bool published = false;
    if (rows_changed > 0 || index_.revision() != published_index_revision_) {
        publish(*day);
        published = true;
    }
    {
        std::lock_guard<std::mutex> lock(mu_);
        dirty_ = missing;
    }
    return finish(published, failed_.size());
}

void FieldStreamer::start() {
    if (thread_.joinable()) return;
    {
        std::lock_guard<std::mutex> lock(mu_);
        stop_ = false;
    }
    thread_ = std::thread([this]() {
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mu_);
                // A failed tile is retried on the timeout; new inputs and missing tiles go at once.
                cv_.wait_for(lock, std::chrono::milliseconds(250),
                             [&]() { return stop_ || input_serial_ != seen_serial_ || dirty_; });
                if (stop_) return;
            }
            step();
        }
    });
}

void FieldStreamer::stop() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        stop_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

FieldStreamerStats FieldStreamer::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

std::shared_ptr<const FieldTableFeed> FieldStreamer::table_feed() const {
    std::lock_guard<std::mutex> lock(mu_);
    return feed_;
}

} // namespace rg
