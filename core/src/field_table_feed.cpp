#include "rg/field_table_feed.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace rg {

FieldTableFeed::FieldTableFeed(FieldTableConfig config, std::shared_ptr<const FieldLookChain> chain, std::shared_ptr<const CropLooks> looks)
    : config_(config), chain_(std::move(chain)), looks_(std::move(looks)) {
    if (!chain_ || !looks_) throw std::invalid_argument("FieldTableFeed: chain and looks are required");
    if (config_.layers < 1 || config_.width < 4 || config_.width % 4 != 0 || config_.height < 1)
        throw std::invalid_argument("FieldTableFeed: layers >= 1, width a multiple of 4, height >= 1");
    table_.assign(static_cast<std::size_t>(config_.max_fields()) * kFieldRowBytes, 0);
    versions_.assign(static_cast<std::size_t>(config_.layers), 0);
    for (std::int32_t s = 0; s < config_.max_fields(); ++s) free_.insert(free_.end(), s);
    marks_.resize(chain_->size());
    for (std::size_t i = 0; i < chain_->size(); ++i) marks_[i].revision = chain_->source(i).revision();
}

void FieldTableFeed::write_row(std::int32_t slot, const FieldRow& bytes) {
    std::uint8_t* dst = &table_[static_cast<std::size_t>(slot) * kFieldRowBytes];
    if (std::memcmp(dst, bytes.data(), kFieldRowBytes) == 0) return;
    std::memcpy(dst, bytes.data(), kFieldRowBytes);
    versions_[static_cast<std::size_t>(slot / config_.fields_per_layer())] = ++counter_;
    ++stats_.rows_changed;
}

std::size_t FieldTableFeed::update(const FieldIndex& index, const CivilDate& day) {
    const std::uint64_t changed_before = stats_.rows_changed;
    const bool new_day = !has_day_ || day.year != day_.year || day.month != day_.month || day.day != day_.day;
    std::vector<std::uint64_t> ask; // field ids to (re)ask, ascending and unique at the end

    if (index.revision() != index_revision_) {
        index_revision_ = index.revision();
        std::lock_guard<std::mutex> lock(mu_);
        // Leavers free their slot and clear the row.
        for (auto it = slots_.begin(); it != slots_.end();) {
            if (index.find(it->first) == nullptr) {
                write_row(it->second, FieldRow{});
                free_.insert(it->second);
                unheld_.erase(it->first);
                it = slots_.erase(it);
            } else {
                ++it;
            }
        }
        // Arrivals in ascending id take the lowest free slot.
        std::size_t overflow = 0;
        index.for_each([&](const g2m::FieldRecord& r) {
            if (slots_.contains(r.id)) return;
            if (free_.empty()) {
                ++overflow;
                return;
            }
            const std::int32_t slot = *free_.begin();
            free_.erase(free_.begin());
            slots_.emplace(r.id, slot);
            ask.push_back(r.id);
        });
        stats_.overflow = overflow;
        stats_.resident = slots_.size();
    }
    if (new_day) {
        has_day_ = true;
        day_ = day;
        ask.clear();
        std::lock_guard<std::mutex> lock(mu_);
        for (const auto& [id, slot] : slots_) ask.push_back(id);
    }
    for (std::size_t i = 0; i < chain_->size(); ++i) {
        const std::uint64_t rev = chain_->source(i).revision();
        if (rev == marks_[i].revision) continue;
        scratch_keys_.clear();
        chain_->source(i).changed_since(marks_[i].revision, scratch_keys_);
        marks_[i].revision = rev;
        for (const FieldKey& k : scratch_keys_) ask.push_back(k.g2m_id);
    }
    std::sort(ask.begin(), ask.end());
    ask.erase(std::unique(ask.begin(), ask.end()), ask.end());

    for (const std::uint64_t id : ask) {
        std::int32_t slot = -1;
        {
            std::lock_guard<std::mutex> lock(mu_);
            const auto it = slots_.find(id);
            if (it != slots_.end()) slot = it->second;
        }
        const g2m::FieldRecord* rec = index.find(id);
        if (slot < 0 || !rec) continue; // a source reported a field that is not resident
        FieldAppearance a;
        const bool held = chain_->appearance(field_info(*rec), day_, a);
        const FieldRow bytes = held ? pack_field_row(a, *looks_) : FieldRow{};
        std::lock_guard<std::mutex> lock(mu_);
        ++stats_.asks;
        write_row(slot, bytes);
        if (held) unheld_.erase(id);
        else unheld_.insert(id);
    }
    std::lock_guard<std::mutex> lock(mu_);
    stats_.unheld = unheld_.size();
    ++stats_.updates;
    return static_cast<std::size_t>(stats_.rows_changed - changed_before);
}

std::int32_t FieldTableFeed::slot_of(std::uint64_t id) const {
    std::lock_guard<std::mutex> lock(mu_);
    const auto it = slots_.find(id);
    return it == slots_.end() ? -1 : it->second;
}

bool FieldTableFeed::held(std::uint64_t id) const { return slot_of(id) >= 0 && !unheld_.contains(id); }

FieldRow FieldTableFeed::row(std::int32_t slot) const {
    FieldRow b{};
    if (slot < 0 || slot >= config_.max_fields()) return b;
    std::lock_guard<std::mutex> lock(mu_);
    std::memcpy(b.data(), &table_[static_cast<std::size_t>(slot) * kFieldRowBytes], kFieldRowBytes);
    return b;
}

std::uint64_t FieldTableFeed::layer_version(std::int32_t layer) const {
    if (layer < 0 || layer >= config_.layers) return 0;
    std::lock_guard<std::mutex> lock(mu_);
    return versions_[static_cast<std::size_t>(layer)];
}

std::uint64_t FieldTableFeed::copy_layer(std::int32_t layer, std::vector<std::uint8_t>& out) const {
    out.clear();
    if (layer < 0 || layer >= config_.layers) return 0;
    const std::size_t bytes = static_cast<std::size_t>(config_.fields_per_layer()) * kFieldRowBytes;
    std::lock_guard<std::mutex> lock(mu_);
    const auto first = table_.begin() + static_cast<std::ptrdiff_t>(static_cast<std::size_t>(layer) * bytes);
    out.assign(first, first + static_cast<std::ptrdiff_t>(bytes));
    return versions_[static_cast<std::size_t>(layer)];
}

FieldTableStats FieldTableFeed::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

} // namespace rg
