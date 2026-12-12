#include "rg/radio.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <set>

namespace rg {

// ---------------------------------------------------------------------------------------------------------------------
// config (data/radio/stations.json, rg.radio_stations/1)
// ---------------------------------------------------------------------------------------------------------------------
std::optional<RadioConfig> parse_radio_config(const std::string& text, std::string* err) {
    auto fail = [&](const std::string& m) -> std::optional<RadioConfig> { if (err) *err = "radio config: " + m; return std::nullopt; };
    auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) return fail("not a JSON object");
    std::string fmt;
    if (!detail::get_string(*doc, "format", fmt) || fmt != "rg.radio_stations/1") return fail("format must be rg.radio_stations/1");
    RadioConfig c;
    struct F { const char* key; double* dst; double lo, hi; };
    const F fields[] = {{"crossfade_s", &c.crossfade_s, 0, 30}, {"hud_show_s", &c.hud_show_s, 0, 60}, {"urgent_switch_s", &c.urgent_switch_s, 0, 600},
                        {"duck_engine_db", &c.duck_engine_db, 0, 30}, {"duck_horn_db", &c.duck_horn_db, 0, 30}, {"duck_load_min", &c.duck_load_min, 0, 1},
                        {"duck_rpm_min", &c.duck_rpm_min, 0, 1}, {"duck_attack_s", &c.duck_attack_s, 0, 10}, {"duck_release_s", &c.duck_release_s, 0, 30},
                        {"pause_db", &c.pause_db, -60, 0}, {"outside_lowpass_hz", &c.outside_lowpass_hz, 100, 20000},
                        {"outside_loss_db", &c.outside_loss_db, 0, 60}, {"foot_ref_m", &c.foot_ref_m, 0.1, 100}, {"foot_db_per_doubling", &c.foot_db_per_doubling, 0, 24},
                        {"default_volume", &c.default_volume, 0, 1}};
    std::set<std::string> known = {"format", "recent_window", "history_max", "max_consecutive_failures", "backoff_s", "seed", "auto_name", "no_signal_text", "stations", "source", "logo", "mood_logos", "hints", "formats", "retry_gap_s"};
    for (const auto& f : fields) known.insert(f.key);
    for (auto it = doc->begin(); it != doc->end(); ++it)
        if (!known.count(it.key())) return fail("unknown key '" + it.key() + "'");
    for (const auto& f : fields) {
        double v;
        if (!detail::get_number(*doc, f.key, v) || !(v >= f.lo && v <= f.hi)) return fail(std::string("bad '") + f.key + "'");
        *f.dst = v;
    }
    double v;
    if (!detail::get_number(*doc, "recent_window", v) || v < 0 || v > 1000) return fail("bad recent_window");
    c.recent_window = static_cast<int>(v);
    if (doc->contains("history_max")) { if (!detail::get_number(*doc, "history_max", v) || v < 0 || v > 5000) return fail("bad history_max"); c.history_max = static_cast<int>(v); }
    if (!detail::get_number(*doc, "max_consecutive_failures", v) || v < 1 || v > 20) return fail("bad max_consecutive_failures");
    c.max_consecutive_failures = static_cast<int>(v);
    if (!detail::get_number(*doc, "seed", v) || v < 0) return fail("bad seed");
    c.seed = static_cast<std::uint64_t>(v);
    auto bo = doc->find("backoff_s");
    if (bo == doc->end() || !bo->is_array() || bo->size() != 3) return fail("backoff_s needs 3 numbers");
    for (size_t i = 0; i < 3; ++i) { if (!(*bo)[i].is_number() || (*bo)[i].get<double>() < 0) return fail("bad backoff_s"); c.backoff_s[i] = (*bo)[i].get<double>(); }
    if (!detail::get_string(*doc, "auto_name", c.auto_name) || c.auto_name.empty() || c.auto_name.size() > 24) return fail("bad auto_name");
    if (!detail::get_string(*doc, "no_signal_text", c.no_signal_text) || c.no_signal_text.empty() || c.no_signal_text.size() > 24) return fail("bad no_signal_text");
    if (auto h = doc->find("hints"); h != doc->end()) {
        if (!h->is_object()) return fail("bad hints");
        std::string* dst[] = {&c.hint_no_source, &c.hint_no_key, &c.hint_no_tracks, &c.hint_loading, &c.hint_fetch_failed, &c.hint_auth, &c.hint_format, &c.hint_no_audio, &c.hint_no_playable};
        const char* keys[] = {"no_source", "no_key", "no_tracks", "loading", "fetch_failed", "auth", "format", "no_audio", "no_playable"};
        for (auto it = h->begin(); it != h->end(); ++it) {
            bool ok = false;
            for (const char* k : keys) ok = ok || it.key() == k;
            if (!ok) return fail("unknown hint '" + it.key() + "'");
        }
        for (int i = 0; i < 9; ++i)
            if (h->contains(keys[i]) && (!detail::get_string(*h, keys[i], *dst[i]) || dst[i]->empty() || dst[i]->size() > 40)) return fail(std::string("bad hint ") + keys[i]);
    }
    if (!detail::get_number(*doc, "retry_gap_s", c.retry_gap_s) || c.retry_gap_s < 0 || c.retry_gap_s > 60) return fail("bad retry_gap_s");
    if (auto f = doc->find("formats"); f != doc->end()) {
        if (!f->is_array() || f->empty()) return fail("bad formats");
        c.formats.clear();
        for (const auto& e : *f) { if (!e.is_string() || e.get<std::string>().empty()) return fail("bad formats"); c.formats.push_back(e.get<std::string>()); }
    }
    auto lg = doc->find("logo");
    if (lg == doc->end() || !lg->is_object()) return fail("missing 'logo' block");
    struct L { const char* key; double* dst; double lo, hi; };
    const L lfields[] = {{"hold_s", &c.logo_hold_s, 0, 60}, {"fade_s", &c.logo_fade_s, 0, 10}, {"left_px", &c.logo_left_px, 0, 400},
                         {"size_px", &c.logo_size_px, 16, 400}, {"center_y", &c.logo_center_y, 0, 1}};
    for (auto it = lg->begin(); it != lg->end(); ++it) {
        bool ok = false;
        for (const auto& f : lfields) ok = ok || it.key() == f.key;
        if (!ok) return fail("unknown logo key '" + it.key() + "'");
    }
    for (const auto& f : lfields) {
        double x;
        if (!detail::get_number(*lg, f.key, x) || !(x >= f.lo && x <= f.hi)) return fail(std::string("bad logo.") + f.key);
        *f.dst = x;
    }
    auto ml = doc->find("mood_logos");
    if (ml == doc->end() || !ml->is_object()) return fail("missing 'mood_logos'");
    for (int i = 0; i < kRadioMoodCount; ++i) {
        if (!detail::get_string(*ml, radio_mood_name(static_cast<RadioMood>(i)), c.mood_logos[i]) || c.mood_logos[i].empty())
            return fail(std::string("mood_logos needs a logo for ") + radio_mood_name(static_cast<RadioMood>(i)));
    }
    if (ml->size() != static_cast<size_t>(kRadioMoodCount)) return fail("mood_logos has an unknown mood");
    auto st = doc->find("stations");
    if (st == doc->end() || !st->is_array() || st->empty() || st->size() > 30) return fail("stations must list 1..30 entries");
    std::set<std::string> ids;
    for (const auto& e : *st) {
        if (!e.is_object()) return fail("station is not an object");
        for (auto k = e.begin(); k != e.end(); ++k)
            if (k.key() != "id" && k.key() != "name" && k.key() != "mood" && k.key() != "group" && k.key() != "intensity" && k.key() != "logo") return fail("unknown station key '" + k.key() + "'");
        RadioStationDef d;
        if (!detail::get_string(e, "id", d.id) || d.id.empty() || !ids.insert(d.id).second) return fail("bad or repeated station id");
        if (!detail::get_string(e, "name", d.name) || d.name.empty() || d.name.size() > 24) return fail("bad station name in " + d.id);
        std::string mood;
        const bool has_mood = detail::get_string(e, "mood", mood);
        const bool has_group = detail::get_string(e, "group", d.group);
        if (has_mood == has_group) return fail("station " + d.id + " needs exactly one of mood / group");
        if (has_mood) { d.mood = parse_radio_mood(mood); if (!d.mood) return fail("bad mood in " + d.id); }
        for (char& ch : d.group) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        if (e.contains("logo") && (!detail::get_string(e, "logo", d.logo) || d.logo.empty())) return fail("bad logo in " + d.id);
        if (d.logo.empty()) d.logo = d.id;
        if (e.contains("intensity") && (!detail::get_number(e, "intensity", d.intensity) || d.intensity < 0 || d.intensity > 1)) return fail("bad intensity in " + d.id);
        c.stations.push_back(std::move(d));
    }
    return c;
}
std::optional<RadioConfig> load_radio_config(const std::string& path, std::string* err) {
    auto text = detail::read_text_file(path);
    if (!text) { if (err) *err = "radio config: cannot read " + path; return std::nullopt; }
    return parse_radio_config(*text, err);
}

// ---------------------------------------------------------------------------------------------------------------------
Radio::Radio(RadioConfig cfg, RadioMoodClassifier classifier, RadioQueryTable queries)
    : cfg_(std::move(cfg)), classifier_(std::move(classifier)), queries_(std::move(queries)), rng_(cfg_.seed != 0 ? cfg_.seed : (static_cast<std::uint64_t>(std::random_device{}()) << 32) ^ std::random_device{}()), volume_(cfg_.default_volume) {}

void Radio::set_source(const IRadioSource* source) { source_ = source; }
void Radio::source_replaced() {
    playing_ = false; track_id_.clear(); no_signal_ = false;
    failures_ = 0; backoff_step_ = 0; retry_at_ = 0;
    recent_.clear();
    if (power_) { want_start_ = true; want_why_ = Why::StationChange; }
}

std::string Radio::station_name(int index) const {
    if (index <= 0) return cfg_.auto_name;
    if (index - 1 < static_cast<int>(cfg_.stations.size())) return cfg_.stations[static_cast<size_t>(index - 1)].name;
    return {};
}

void Radio::set_power(bool on) {
    if (on == power_) return;
    power_ = on;
    if (on) { want_start_ = true; want_why_ = Why::StationChange; failures_ = 0; backoff_step_ = 0; retry_at_ = 0; show(station_name(station_)); show_logo(); }
    else { want_start_ = false; hud_text_.clear(); }
}
void Radio::select_station(int index) {
    index = std::clamp(index, 0, station_count() - 1);
    if (index == station_ && power_) return;
    station_ = index;
    if (index > 0) last_manual_ = index;
    failures_ = 0; backoff_step_ = 0; retry_at_ = 0;
    if (power_) { want_start_ = true; want_why_ = Why::StationChange; show(index == 0 ? "AUTO · " + std::string(radio_mood_label(classifier_.mood())) : station_name(index)); show_logo(); }
}
void Radio::step_station(int dir) {
    if (!power_) return;
    const int n = station_count();
    select_station(((station_ + dir) % n + n) % n);
}
void Radio::next_or_power_on() { if (!power_) set_power(true); else step_station(1); }
std::string Radio::availability_hint(const std::string& source_setting, bool has_key) const {
    if (source_setting != "folder" && source_setting != "service") return cfg_.hint_no_source;
    if (source_setting == "service" && !has_key) return cfg_.hint_no_key;
    if (!source_) return cfg_.hint_no_source;
    switch (source_->status()) {
    case RadioSourceStatus::Pending: return cfg_.hint_loading;
    case RadioSourceStatus::Unavailable: return cfg_.hint_no_tracks;
    case RadioSourceStatus::Ready: break;
    }
    const RadioLibrary* lib = source_->library();
    return lib && !lib->empty() ? std::string() : cfg_.hint_no_tracks;
}
void Radio::toggle_auto() { select_station(station_ == 0 ? std::clamp(last_manual_, 1, station_count() - 1) : 0); }
void Radio::skip() { if (power_) { want_start_ = true; want_why_ = Why::Boundary; } }
void Radio::set_volume(double v) { volume_ = std::clamp(v, 0.0, 1.0); }
void Radio::on_track_ended() { if (power_ && playing_) { failures_ = 0; backoff_step_ = 0; playing_ = false; want_start_ = true; want_why_ = Why::Boundary; } }
std::string Radio::on_track_failed(RadioFail reason) {
    if (!power_) return {};
    playing_ = false;
    ++failures_;
    // a gap between attempts: a broken track must never cause an instant skip storm
    if (failures_ < cfg_.max_consecutive_failures) { want_start_ = false; retry_at_ = now_ + cfg_.retry_gap_s; return {}; }
    std::string hint;
    switch (reason) {
    case RadioFail::Fetch: hint = cfg_.hint_fetch_failed; break;
    case RadioFail::Auth: hint = cfg_.hint_auth; break;
    case RadioFail::Format: hint = cfg_.hint_format; break;
    case RadioFail::NoAudio: hint = cfg_.hint_no_audio; break;
    }
    show(hint);
    no_signal_ = true;
    const int step = std::min(backoff_step_, 2);
    retry_at_ = now_ + cfg_.backoff_s[step];
    ++backoff_step_;
    failures_ = 0;
    want_start_ = false;
    return hint;
}

void Radio::show(const std::string& text) { hud_text_ = text; hud_until_ = now_ + cfg_.hud_show_s; }

// A station or Auto-mood change: the logo of what is selected now, restarting the hold.
void Radio::show_logo() {
    if (station_ == 0) { logo_mood_ = classifier_.mood(); logo_id_ = cfg_.mood_logos[static_cast<int>(logo_mood_)]; }
    else logo_id_ = cfg_.stations[static_cast<size_t>(station_ - 1)].logo;
    logo_until_ = now_ + cfg_.logo_hold_s;
}
double Radio::logo_alpha(double now_s) const {
    if (!logo_visible(now_s)) return 0.0;
    if (now_s <= logo_until_ || cfg_.logo_fade_s <= 0.0) return now_s <= logo_until_ ? 1.0 : 0.0;
    return std::clamp(1.0 - (now_s - logo_until_) / cfg_.logo_fade_s, 0.0, 1.0);
}

std::string Radio::track_text(const RadioTrack& t) const {
    std::string who = t.artist.empty() ? t.title : t.artist + " – " + t.title;
    if (who.empty()) who = "?";
    const std::string head = station_ == 0 ? "AUTO " + std::string(radio_mood_label(classifier_.mood())) : station_name(station_);
    return head + " · " + who;
}

void Radio::go_silent(std::vector<RadioCommand>& out, bool fade) {
    if (playing_) { RadioCommand c; c.kind = RadioCmdKind::FadeOut; c.fade_s = fade ? cfg_.crossfade_s : 0; out.push_back(c); }
    playing_ = false;
    track_id_.clear();
}

void Radio::start_next(Why why, std::vector<RadioCommand>& out) {
    const RadioLibrary* lib = source_ && source_->status() == RadioSourceStatus::Ready ? source_->library() : nullptr;
    if (!lib || lib->empty()) {
        no_signal_ = true;
        go_silent(out, true);
        show(cfg_.no_signal_text);
        // a source still Pending is asked again on the next tick; an Unavailable one backs off
        if (source_ && source_->status() == RadioSourceStatus::Pending) retry_at_ = now_ + 1.0;
        else { retry_at_ = now_ + cfg_.backoff_s[std::min(backoff_step_, 2)]; ++backoff_step_; }
        return;
    }
    TrackRequest req;
    if (station_ == 0) { req.mood = classifier_.mood(); req.intensity = classifier_.intensity(); }
    else {
        const RadioStationDef& d = cfg_.stations[static_cast<size_t>(station_ - 1)];
        if (d.mood) { req.mood = *d.mood; req.intensity = d.intensity; }
        else { req.group = d.group; req.intensity = d.intensity; }
    }
    req.exclude_recent = recent_;
    req.has_prev = last_has_p3_;
    for (int k = 0; k < 3; ++k) req.prev_p3[k] = last_p3_[k];
    req.mood_changed = picked_once_ && picked_mood_ != req.mood;
    for (const auto& e : history_) req.history.emplace_back(e.ref, std::max(0.0, (unix_base_ + now_ - e.unix_s) / 3600.0));
    const TrackChoice pick = pick_track(*lib, queries_, req, rng_);
    if (!pick.track) { no_signal_ = true; go_silent(out, true); show(cfg_.no_signal_text); retry_at_ = now_ + 5; return; }
    no_signal_ = false;
    const double fade = playing_ || why != Why::StationChange ? cfg_.crossfade_s : cfg_.crossfade_s * 0.4;
    if (playing_) { RadioCommand fo; fo.kind = RadioCmdKind::FadeOut; fo.fade_s = cfg_.crossfade_s; out.push_back(fo); }
    RadioCommand p;
    p.kind = RadioCmdKind::Play;
    p.ref = pick.track->ref; p.title = pick.track->title; p.artist = pick.track->artist;
    p.gain_known = std::isfinite(pick.gain_db);
    p.gain_db = p.gain_known ? pick.gain_db : 0.0; p.fade_s = fade;
    p.now_playing = track_text(*pick.track);
    p.genre = pick.track->genre; p.bpm = pick.track->bpm;
    {
        const auto& pt = pick.parts;
        char buf[420];
        std::snprintf(buf, sizeof buf, "mood=%s%s intensity=%.2f genre=%s%s bpm=%.0f score=%.2f bpm=%.2f genre=%.2f group=%.2f lufs=%.2f vec=%.2f cont=%.2f history=%.2f penalty=%.0f%s",
                      station_ == 0 || cfg_.stations[static_cast<size_t>(station_ - 1)].mood ? radio_mood_name(req.mood) : "station", pick.matched ? "" : "(fallback)", req.intensity,
                      pick.track->genre.empty() ? "-" : pick.track->genre.c_str(), pick.track->genre_inferred ? "(artist)" : "", pick.track->bpm, pt.total(), pt.bpm, pt.genre, pt.group + pt.category, pt.lufs, pt.vec, pt.cont,
                      pt.history, pt.penalty, pt.avoided ? " AVOIDED" : "");
        p.pick_log = std::string(buf) + " | " + pick.track->artist + " - " + pick.track->title;
    }
    out.push_back(p);
    history_.push_back({pick.track->ref, unix_base_ + now_});
    while (static_cast<int>(history_.size()) > cfg_.history_max) history_.erase(history_.begin());
    playing_ = true;
    track_id_ = pick.track->id;
    play_started_ = now_;
    duration_s_ = pick.track->duration_s;
    picked_mood_ = req.mood;
    picked_once_ = true;
    cur_track_ = *pick.track;
    mismatch_s_ = 0;
    last_has_p3_ = pick.track->has_p3;
    for (int k = 0; k < 3; ++k) last_p3_[k] = pick.track->p3[k];
    ++tracks_started_;
    recent_.push_back(pick.track->id);
    while (static_cast<int>(recent_.size()) > cfg_.recent_window) recent_.erase(recent_.begin());
    show(track_text(*pick.track));
    RadioCommand n;
    n.kind = RadioCmdKind::ShowNowPlaying; n.text = hud_text_; n.show_s = cfg_.hud_show_s;
    out.push_back(n);
}

std::vector<RadioCommand> Radio::tick(const RadioTelemetry& t, const RadioDriveInput& drive) {
    std::vector<RadioCommand> out;
    now_ = t.t_s;
    const double dt = ticked_ ? std::max(0.0, now_ - last_tick_) : 0.0;
    ticked_ = true; last_tick_ = now_;
    classifier_.update(t);
    // under Auto the logo follows the mood: a mood change restarts the hold like a station change
    if (power_ && station_ == 0 && classifier_.mood() != logo_mood_) show_logo();

    // ducking: a dB envelope with attack / release
    double target = 0;
    if (drive.engine_load > cfg_.duck_load_min && drive.rpm_frac > cfg_.duck_rpm_min) target = std::max(target, cfg_.duck_engine_db);
    if (drive.horn) target = std::max(target, cfg_.duck_horn_db);
    const double tau = target > duck_db_ ? cfg_.duck_attack_s : cfg_.duck_release_s;
    duck_db_ = tau <= 0 ? target : duck_db_ + (target - duck_db_) * (1.0 - std::exp(-dt / tau));

    if (!power_) {
        if (playing_) { RadioCommand c; c.kind = RadioCmdKind::FadeOut; c.fade_s = cfg_.crossfade_s * 0.4; out.push_back(c); playing_ = false; track_id_.clear(); }
        return out;
    }
    if (!playing_ && !want_start_ && now_ >= retry_at_) { want_start_ = true; want_why_ = Why::Retry; }
    if (want_start_ && (now_ >= retry_at_ || want_why_ == Why::StationChange)) {
        want_start_ = false;
        retry_at_ = 0;
        start_next(want_why_, out);
        return out;
    }
    if (playing_) {
        // end of the track (its crossfade overlaps the tail)
        if (duration_s_ > 0 && now_ - play_started_ >= duration_s_ - cfg_.crossfade_s) { start_next(Why::Boundary, out); return out; }
        // Auto: a far mood change does not wait for the boundary
        if (station_ == 0 && picked_mood_ != classifier_.mood()) {
            const double gap = std::fabs(classifier_.config().energy[static_cast<int>(picked_mood_)] - classifier_.config().energy[static_cast<int>(classifier_.mood())]);
            if (gap >= classifier_.config().far_energy_gap && now_ - classifier_.last_switch_t() >= cfg_.urgent_switch_s) { start_next(Why::Mood, out); return out; }
        }
        // Auto: the playing track no longer suits the mood (owner 2026-12-11: do not let every song play to its end)
        if (station_ == 0 && early_switch_due(dt)) { last_early_t_ = now_; start_next(Why::Mood, out); }
    }
    return out;
}

bool Radio::early_switch_due(double dt) {
    const RadioLibrary* lib = source_ ? source_->library() : nullptr;
    if (!lib || queries_.mismatch_fit_min <= 0 || !picked_once_) return false;
    if (now_ - last_early_t_ < queries_.mismatch_cooldown_s || now_ - last_fit_check_ < 0.5) return false;
    last_fit_check_ = now_;
    const RadioMood mood = classifier_.mood();
    const TrackFit fit = track_fit(*lib, queries_, cur_track_, mood, classifier_.intensity());
    const bool avoided = fit.avoided;
    const bool played_enough = now_ - play_started_ >= queries_.mismatch_min_play_s;
    if (!avoided && (fit.score >= queries_.mismatch_fit_min || !played_enough || picked_mood_ == mood)) { mismatch_s_ = 0; return false; } // same mood: the pick stands
    mismatch_s_ += 0.5;
    (void)dt;
    const auto& e = classifier_.config().energy;
    const bool up = e[static_cast<int>(mood)] > e[static_cast<int>(picked_mood_)];
    const double need = avoided ? queries_.mismatch_avoid_delay_s : (up ? queries_.mismatch_up_delay_s : queries_.mismatch_down_delay_s);
    return mismatch_s_ >= need;
}

void Radio::set_history(std::vector<HistoryEntry> h, double unix_now) {
    history_ = std::move(h);
    while (static_cast<int>(history_.size()) > cfg_.history_max) history_.erase(history_.begin());
    unix_base_ = unix_now - now_;
}

RadioMix Radio::mix(const RadioListener& l, bool paused, double master_volume) const {
    RadioMix m;
    double db = -duck_db_;
    if (paused) db += cfg_.pause_db;
    if (!l.inside_cabin) {
        db -= l.cabin_loss_db >= 0 ? l.cabin_loss_db : cfg_.outside_loss_db;
        if (l.foot_distance_m > cfg_.foot_ref_m) db -= cfg_.foot_db_per_doubling * std::log2(l.foot_distance_m / cfg_.foot_ref_m);
        m.lowpass_hz = cfg_.outside_lowpass_hz;
    } else {
        m.highpass_hz = l.car_highpass_hz;
        for (int i = 0; i < 6; ++i) m.eq_db[i] = l.car_eq_db[i];
        m.lowpass_hz = l.car_lowpass_hz;
        db += l.car_gain_db;
    }
    if (l.car_muted) db = -200.0; // no speakers: nothing to hear, inside or outside
    m.gain = power_ && playing_ ? std::clamp(volume_ * master_volume, 0.0, 1.0) * std::pow(10.0, db / 20.0) : 0.0;
    return m;
}

} // namespace rg
