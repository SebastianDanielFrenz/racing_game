// rg/field_raster_streamer.cpp - see rg/field_raster_streamer.h.
#include "rg/field_raster_streamer.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rg {

namespace {

std::int64_t to_mm(double m) { return static_cast<std::int64_t>(std::floor(m * 1000.0)); }

std::int64_t floor_div(std::int64_t a, std::int64_t b) noexcept {
    std::int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

} // namespace

FieldRasterStreamer::FieldRasterStreamer(FieldRasterConfig config) : config_(std::move(config)) {
    if (config_.id_texels < 16 || config_.sd_range_texels < 1 || config_.plan_hz < 1 || config_.levels[0].toroid < 2 || config_.levels[1].toroid < 2)
        throw std::invalid_argument("FieldRasterStreamer: id_texels >= 16, sd_range_texels >= 1, plan_hz >= 1, toroid >= 2");
    const std::size_t layers = static_cast<std::size_t>(config_.id_layers_total());
    held_.assign(layers, Held{});
    wanted_keys_.assign(layers, FieldPageKey{});
    wanted_valid_.assign(layers, 0);
}

FieldRasterStreamer::~FieldRasterStreamer() { stop(); }

void FieldRasterStreamer::set_camera(double easting_m, double northing_m) {
    if (!std::isfinite(easting_m) || !std::isfinite(northing_m)) return;
    bool wake = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        camera_ = std::make_pair(easting_m, northing_m);
        // Only a move into another page of either level is worth waking the worker for; it polls the camera at
        // plan_hz anyway.
        const FieldPageKey p0 = page_key_at(config_, 0, to_mm(easting_m), to_mm(northing_m));
        const FieldPageKey p1 = page_key_at(config_, 1, to_mm(easting_m), to_mm(northing_m));
        if (!notified_pages_ || !(notified_pages_->first == p0) || !(notified_pages_->second == p1)) {
            notified_pages_ = std::make_pair(p0, p1);
            ++input_serial_;
            wake = true;
        }
    }
    if (wake) cv_.notify_one();
}

void FieldRasterStreamer::set_geometry(std::shared_ptr<const FieldGeometry> geometry) {
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (have_geometry_ && geometry_in_ == geometry) return;
        geometry_in_ = std::move(geometry);
        have_geometry_ = true;
        ++input_serial_;
        ++geometry_serial_;
    }
    cv_.notify_one();
}

bool FieldRasterStreamer::pending() const {
    std::lock_guard<std::mutex> lock(mu_);
    return input_serial_ != seen_serial_ || stats_.pending > 0;
}

void FieldRasterStreamer::replan(double east_m, double north_m, bool geometry_changed) {
    const std::int64_t cam_e = to_mm(east_m), cam_n = to_mm(north_m);
    std::vector<Want> wants;
    wants.reserve(static_cast<std::size_t>(config_.id_layers_total()));
    for (int level = 0; level < 2; ++level) {
        const FieldIdLevel& lv = config_.levels[static_cast<std::size_t>(level)];
        const std::int64_t pmm = config_.page_mm(level);
        const std::int64_t cx = floor_div(cam_e, pmm), cy = floor_div(cam_n, pmm);
        const std::int64_t x0 = cx - lv.toroid / 2 + 1, y0 = cy - lv.toroid / 2 + 1;
        for (std::int64_t py = y0; py < y0 + lv.toroid; ++py)
            for (std::int64_t px = x0; px < x0 + lv.toroid; ++px) {
                const FieldPageKey key{level, static_cast<std::int32_t>(px), static_cast<std::int32_t>(py)};
                const double ex = (static_cast<double>(px) + 0.5) * static_cast<double>(pmm) - static_cast<double>(cam_e);
                const double ey = (static_cast<double>(py) + 0.5) * static_cast<double>(pmm) - static_cast<double>(cam_n);
                wants.push_back({id_layer_of(config_, key), key, ex * ex + ey * ey});
            }
    }
    // The near level before the far one, each nearest first.
    std::stable_sort(wants.begin(), wants.end(), [](const Want& a, const Want& b) {
        return a.key.level != b.key.level ? a.key.level < b.key.level : a.dist2 < b.dist2;
    });
    {
        std::lock_guard<std::mutex> lock(mu_);
        std::fill(wanted_valid_.begin(), wanted_valid_.end(), 0);
        for (const Want& w : wants) {
            wanted_keys_[static_cast<std::size_t>(w.layer)] = w.key;
            wanted_valid_[static_cast<std::size_t>(w.layer)] = 1;
        }
        stats_.wanted = wants.size();
    }
    todo_.clear();
    std::uint64_t skipped = 0;
    for (const Want& w : wants) {
        const Held& h = held_[static_cast<std::size_t>(w.layer)];
        if (!h.valid || !(h.key == w.key)) {
            todo_.push_back(w);
            continue;
        }
        if (!geometry_changed) continue;
        // The page is held for this key: it is still right when the fields it was made from are the same.
        if (raster_->page_signature(config_, w.key, cand_) != h.signature) todo_.push_back(w);
        else ++skipped;
    }
    std::lock_guard<std::mutex> lock(mu_);
    stats_.skipped_same_signature += skipped;
}

bool FieldRasterStreamer::step() {
    std::optional<std::pair<double, double>> camera;
    std::shared_ptr<const FieldGeometry> geometry;
    bool have_geometry = false;
    std::uint64_t geometry_serial = 0, serial = 0;
    {
        std::lock_guard<std::mutex> lock(mu_);
        camera = camera_;
        geometry = geometry_in_;
        have_geometry = have_geometry_;
        geometry_serial = geometry_serial_;
        serial = input_serial_;
        ++stats_.steps;
    }
    // The inputs count as seen, and the pending count as updated, in one step at the end: pending() never reads false
    // while a round is half done.
    const auto finish = [&](bool built) {
        std::lock_guard<std::mutex> lock(mu_);
        seen_serial_ = serial;
        std::size_t resident = 0;
        for (std::size_t l = 0; l < held_.size(); ++l)
            if (held_[l].valid && wanted_valid_[l] && held_[l].key == wanted_keys_[l]) ++resident;
        stats_.resident = resident;
        stats_.pending = todo_.size();
        stats_.mailbox = mailbox_.size();
        return built;
    };
    if (!camera || !have_geometry) return finish(false);

    const bool geometry_changed = !raster_ || geometry_serial != seen_geometry_serial_;
    if (geometry_changed) {
        seen_geometry_serial_ = geometry_serial;
        raster_ = std::make_unique<FieldRaster>(geometry ? std::move(geometry) : std::make_shared<const FieldGeometry>());
        std::lock_guard<std::mutex> lock(mu_);
        ++stats_.geometries;
    }
    const FieldPageKey p0 = page_key_at(config_, 0, to_mm(camera->first), to_mm(camera->second));
    const FieldPageKey p1 = page_key_at(config_, 1, to_mm(camera->first), to_mm(camera->second));
    if (geometry_changed || !planned_pages_ || !(planned_pages_->first == p0) || !(planned_pages_->second == p1)) {
        planned_pages_ = std::make_pair(p0, p1);
        replan(camera->first, camera->second, geometry_changed);
    }

    bool built = false;
    if (!todo_.empty()) {
        const Want w = todo_.front();
        todo_.erase(todo_.begin());
        const auto t0 = std::chrono::steady_clock::now();
        raster_->rasterise(config_, w.key, bytes_, scratch_);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        Held& h = held_[static_cast<std::size_t>(w.layer)];
        h.valid = true;
        h.key = w.key;
        h.signature = raster_->page_signature(config_, w.key, cand_);
        FieldRasterPage page;
        page.key = w.key;
        page.layer = w.layer;
        page.bytes = bytes_;
        std::lock_guard<std::mutex> lock(mu_);
        mailbox_.erase(std::remove_if(mailbox_.begin(), mailbox_.end(), [&](const FieldRasterPage& p) { return p.layer == w.layer; }), mailbox_.end());
        mailbox_.push_back(std::move(page));
        FieldRasterStats::Level& lv = stats_.level[w.key.level];
        ++lv.rasters;
        ++stats_.rasters;
        ms_sum_[w.key.level] += ms;
        lv.raster_ms_mean = ms_sum_[w.key.level] / static_cast<double>(lv.rasters);
        lv.raster_ms_max = std::max(lv.raster_ms_max, ms);
        built = true;
    }
    return finish(built);
}

std::size_t FieldRasterStreamer::take_pages(std::size_t max, std::vector<FieldRasterPage>& out) {
    std::lock_guard<std::mutex> lock(mu_);
    std::size_t taken = 0;
    std::vector<FieldRasterPage> keep;
    for (FieldRasterPage& p : mailbox_) {
        const auto l = static_cast<std::size_t>(p.layer);
        if (!wanted_valid_[l] || !(wanted_keys_[l] == p.key)) continue; // the camera moved on: nobody wants this page now
        if (taken < max) {
            out.push_back(std::move(p));
            ++taken;
        } else {
            keep.push_back(std::move(p));
        }
    }
    mailbox_ = std::move(keep);
    stats_.mailbox = mailbox_.size();
    return taken;
}

void FieldRasterStreamer::start() {
    if (thread_.joinable()) return;
    {
        std::lock_guard<std::mutex> lock(mu_);
        stop_ = false;
    }
    thread_ = std::thread([this]() {
        const auto poll = std::chrono::milliseconds(1000 / std::max(1, config_.plan_hz));
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mu_);
                // Pages to build and new inputs go at once; otherwise the camera is looked at plan_hz times a second.
                cv_.wait_for(lock, poll, [&]() { return stop_ || input_serial_ != seen_serial_ || stats_.pending > 0; });
                if (stop_) return;
            }
            step();
        }
    });
}

void FieldRasterStreamer::stop() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        stop_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

FieldRasterStats FieldRasterStreamer::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

} // namespace rg
