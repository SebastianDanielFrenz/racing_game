#include "rg_radio.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <string>

namespace rg_godot {

using godot::Array;
using godot::Dictionary;
using godot::String;

namespace {
std::string to_std(const String& s) { return std::string(s.utf8().get_data()); }
String from_std(const std::string& s) { return String::utf8(s.c_str()); }
double num(const Dictionary& d, const char* k, double def) {
    const godot::Variant v = d.get(k, def);
    return (v.get_type() == godot::Variant::FLOAT || v.get_type() == godot::Variant::INT) ? static_cast<double>(v) : def;
}
bool flag(const Dictionary& d, const char* k) { return static_cast<bool>(d.get(k, false)); }
} // namespace

RgRadio::~RgRadio() {
    if (scanning_ && scan_.valid()) scan_.wait();
}

String RgRadio::initialize(const String& data_dir) {
    const std::string dir = to_std(data_dir) + "/radio/";
    std::string err;
    auto mood = rg::load_radio_mood_config(dir + "mood.json", &err);
    if (!mood) return from_std(err);
    auto queries = rg::load_radio_query_table(dir + "mood_queries.json", &err);
    if (!queries) return from_std(err);
    auto cfg = rg::load_radio_config(dir + "stations.json", &err);
    if (!cfg) return from_std(err);
    radio_ = std::make_unique<rg::Radio>(std::move(*cfg), rg::RadioMoodClassifier(std::move(*mood)), std::move(*queries));
    source_ = rg::RadioLibrarySource();
    radio_->set_source(&source_);
    return String();
}

void RgRadio::set_source_off() {
    if (scanning_ && scan_.valid()) scan_.wait();
    scanning_ = false;
    source_ = rg::RadioLibrarySource();
    if (radio_) radio_->set_source(&source_);
}
void RgRadio::set_history(const Array& entries, double unix_now) {
    if (!radio_) return;
    std::vector<rg::Radio::HistoryEntry> h;
    for (int i = 0; i < entries.size(); ++i) {
        const Dictionary d = entries[i];
        if (!d.has("ref") || !d.has("t")) continue;
        h.push_back({to_std(String(d["ref"])), static_cast<double>(d["t"])});
    }
    radio_->set_history(std::move(h), unix_now);
}
Array RgRadio::get_history() const {
    Array out;
    if (!radio_) return out;
    for (const auto& e : radio_->history()) { Dictionary d; d["ref"] = from_std(e.ref); d["t"] = e.unix_s; out.push_back(d); }
    return out;
}

void RgRadio::set_source_folder(const String& folder) {
    if (scanning_ && scan_.valid()) scan_.wait();
    source_.set_pending(rg::RadioSourceKind::Folder);
    if (radio_) { radio_->set_source(&source_); radio_->source_replaced(); }
    const std::string path = to_std(folder);
    scan_ = std::async(std::launch::async, [path]() { std::string err; return rg::scan_music_folder(path, &err); });
    scanning_ = true;
}
void RgRadio::set_source_service_pending() { source_.set_pending(rg::RadioSourceKind::Service); if (radio_) { radio_->set_source(&source_); radio_->source_replaced(); } }
void RgRadio::set_source_service_library(const String& json) {
    std::string err;
    auto lib = rg::parse_service_library(to_std(json), &err);
    all_filtered_ = false;
    if (lib && radio_) {
        const size_t dropped = lib->retain_formats(radio_->config().formats); // only what the player can decode
        all_filtered_ = lib->empty() && dropped > 0;
        if (dropped > 0) godot::UtilityFunctions::print(String("RG_RADIO library: ") + String::num_int64(static_cast<int64_t>(dropped)) + " tracks in formats the player cannot decode were left out");
    }
    if (!lib || lib->empty()) { source_.set_unavailable(); last_error_ = from_std(all_filtered_ ? "no playable format" : err.empty() ? "empty library" : err); return; }
    source_.set_library(std::move(*lib));
    last_error_ = String();
}
void RgRadio::set_source_unavailable() { source_.set_unavailable(); if (radio_) radio_->source_replaced(); }

void RgRadio::poll_scan() {
    if (!scanning_ || !scan_.valid()) return;
    if (scan_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    auto lib = scan_.get();
    scanning_ = false;
    if (lib && !lib->empty()) source_.set_library(std::move(*lib)); else source_.set_unavailable();
}

Array RgRadio::tick(const Dictionary& t, const Dictionary& drive) {
    Array out;
    if (!radio_) return out;
    poll_scan();
    rg::RadioTelemetry s;
    s.t_s = num(t, "t", 0);
    s.speed_mps = num(t, "speed_mps", 0);
    s.rear_slip_deg = num(t, "rear_slip_deg", 0);
    s.yaw_rate_rad_s = num(t, "yaw_rate", 0);
    s.lat_g = num(t, "lat_g", 0);
    s.long_g = num(t, "long_g", 0);
    s.throttle = num(t, "throttle", 0);
    s.brake = num(t, "brake", 0);
    const int road = static_cast<int>(num(t, "road", 0));
    s.road = road >= 1 && road <= 3 ? static_cast<rg::RadioRoadClass>(road) : rg::RadioRoadClass::Unknown;
    s.urban = flag(t, "urban");
    s.sun_elevation_deg = num(t, "sun_deg", 45);
    s.rain = flag(t, "rain");
    s.fog = flag(t, "fog");
    rg::RadioDriveInput d;
    d.engine_load = num(drive, "engine_load", 0);
    d.rpm_frac = num(drive, "rpm_frac", 0);
    d.horn = flag(drive, "horn");
    d.paused = flag(drive, "paused");
    for (const rg::RadioCommand& c : radio_->tick(s, d)) {
        Dictionary e;
        switch (c.kind) {
        case rg::RadioCmdKind::Play:
            e["kind"] = "play"; e["ref"] = from_std(c.ref); e["title"] = from_std(c.title); e["artist"] = from_std(c.artist);
            e["gain_db"] = c.gain_db; e["gain_known"] = c.gain_known; e["fade_s"] = c.fade_s; e["now_playing"] = from_std(c.now_playing);
            e["pick_log"] = from_std(c.pick_log); e["genre"] = from_std(c.genre); e["bpm"] = c.bpm;
            break;
        case rg::RadioCmdKind::FadeOut: e["kind"] = "fade_out"; e["fade_s"] = c.fade_s; break;
        case rg::RadioCmdKind::ShowNowPlaying: e["kind"] = "show"; e["text"] = from_std(c.text); e["show_s"] = c.show_s; break;
        case rg::RadioCmdKind::Stop: e["kind"] = "stop"; break;
        }
        out.push_back(e);
    }
    return out;
}

Dictionary RgRadio::road_from_speed_limit(int kind, double kph) const {
    Dictionary d;
    d["road"] = 0; d["urban"] = false;
    if (!radio_) return d;
    const rg::RadioRoadInfo r = rg::radio_road_from_speed_limit(radio_->classifier().config(), kind, kph);
    d["road"] = static_cast<int>(r.road);
    d["urban"] = r.urban;
    return d;
}

Dictionary RgRadio::road_from_osm(int highway_rank, int kind, double kph) const {
    Dictionary d;
    d["road"] = 0; d["urban"] = false;
    if (!radio_) return d;
    const rg::RadioRoadInfo r = rg::radio_road_from_osm(radio_->classifier().config(), highway_rank, kind, kph);
    d["road"] = static_cast<int>(r.road);
    d["urban"] = r.urban;
    return d;
}

void RgRadio::set_power(bool on) { if (radio_) radio_->set_power(on); }
void RgRadio::toggle_power() { if (radio_) radio_->toggle_power(); }
void RgRadio::next_station() { if (radio_) radio_->next_station(); }
void RgRadio::next_or_power_on() { if (radio_) radio_->next_or_power_on(); }
void RgRadio::prev_station() { if (radio_) radio_->prev_station(); }
void RgRadio::select_station(int index) { if (radio_) radio_->select_station(index); }
double RgRadio::loudness_gain_db(double lufs, double headroom_db) const {
    return radio_ ? rg::loudness_gain_db(radio_->loudness_law(), lufs, headroom_db) : 0.0;
}

String RgRadio::availability_hint(const String& source, bool has_key) const {
    if (!radio_) return String();
    const std::string h = radio_->availability_hint(to_std(source), has_key);
    return from_std(all_filtered_ && h == radio_->config().hint_no_tracks ? radio_->config().hint_no_playable : h);
}
void RgRadio::toggle_auto() { if (radio_) radio_->toggle_auto(); }
void RgRadio::skip() { if (radio_) radio_->skip(); }
void RgRadio::set_volume(double v) { if (radio_) radio_->set_volume(v); }
void RgRadio::on_track_ended() { if (radio_) radio_->on_track_ended(); }
String RgRadio::on_track_failed(int reason) {
    if (!radio_) return String();
    const rg::RadioFail r = reason == 1 ? rg::RadioFail::Auth : reason == 2 ? rg::RadioFail::Format : reason == 3 ? rg::RadioFail::NoAudio : rg::RadioFail::Fetch;
    return from_std(radio_->on_track_failed(r));
}

Dictionary RgRadio::get_state(double now_s) const {
    Dictionary d;
    d["ready"] = radio_ != nullptr;
    if (!radio_) return d;
    d["power"] = radio_->power();
    d["station"] = radio_->station();
    d["station_name"] = from_std(radio_->station_name(radio_->station()));
    d["auto"] = radio_->is_auto();
    d["volume"] = radio_->volume();
    d["no_signal"] = radio_->no_signal();
    d["playing"] = radio_->playing();
    d["hud_text"] = from_std(radio_->hud_text());
    d["hud_visible"] = radio_->hud_visible(now_s);
    d["logo_id"] = from_std(radio_->logo_id());
    d["logo_alpha"] = radio_->logo_alpha(now_s);
    d["logo_left_px"] = radio_->config().logo_left_px;
    d["logo_size_px"] = radio_->config().logo_size_px;
    d["logo_center_y"] = radio_->config().logo_center_y;
    d["mood"] = from_std(rg::radio_mood_name(radio_->classifier().mood()));
    d["mood_label"] = from_std(rg::radio_mood_label(radio_->classifier().mood()));
    d["intensity"] = radio_->classifier().intensity();
    {   // why Auto is where it is (logged by radio_player.gd on every mood or candidate change)
        const auto& c = radio_->classifier();
        const auto& f = c.features();
        d["mood_candidate"] = from_std(rg::radio_mood_name(c.candidate()));
        d["speed_kph"] = f.speed_kph; d["speed_rel"] = f.speed_rel; d["aggression"] = f.aggression;
        d["drift_share"] = f.drift_share; d["drift_linked"] = f.drift_linked;
        d["urban"] = f.urban; d["night"] = f.night; d["weather"] = f.weather; d["idle"] = f.idle;
    }
    d["duck_db"] = radio_->duck_db();
    d["tracks_started"] = radio_->tracks_started();
    const char* st = "none";
    switch (source_.status()) {
    case rg::RadioSourceStatus::Pending: st = "loading"; break;
    case rg::RadioSourceStatus::Ready: st = "ready"; break;
    case rg::RadioSourceStatus::Unavailable: st = source_.kind() == rg::RadioSourceKind::None ? "off" : "unavailable"; break;
    }
    d["source_status"] = st;
    d["source_error"] = last_error_;
    Array names;
    for (int i = 0; i < radio_->station_count(); ++i) names.push_back(from_std(radio_->station_name(i)));
    d["stations"] = names;
    return d;
}

Dictionary RgRadio::get_mix(const Dictionary& l, bool paused, double master_volume) const {
    Dictionary d;
    d["gain"] = 0.0; d["highpass_hz"] = 0.0; d["lowpass_hz"] = 0.0;
    if (!radio_) return d;
    rg::RadioListener ls;
    ls.inside_cabin = static_cast<bool>(l.get("inside_cabin", true));
    ls.cabin_loss_db = num(l, "cabin_loss_db", -1);
    ls.foot_distance_m = num(l, "foot_distance_m", 0);
    ls.car_highpass_hz = num(l, "car_highpass_hz", 0);
    ls.car_lowpass_hz = num(l, "car_lowpass_hz", 0);
    ls.car_gain_db = num(l, "car_gain_db", 0);
    ls.car_muted = static_cast<bool>(l.get("car_muted", false));
    if (l.has("car_eq_db")) {
        const godot::PackedFloat32Array eq = l["car_eq_db"];
        for (int i = 0; i < 6 && i < eq.size(); ++i) ls.car_eq_db[i] = eq[i];
    }
    const rg::RadioMix m = radio_->mix(ls, paused, master_volume);
    d["gain"] = m.gain; d["highpass_hz"] = m.highpass_hz; d["lowpass_hz"] = m.lowpass_hz;
    godot::PackedFloat32Array eq;
    for (double g : m.eq_db) eq.push_back(static_cast<float>(g));
    d["eq_db"] = eq;
    return d;
}

Dictionary RgRadio::parse_credentials(const String& text) {
    const rg::RadioCredentials c = rg::parse_radio_credentials(to_std(text));
    Dictionary d;
    d["has_key"] = c.has_key();
    d["api_key"] = from_std(c.api_key);
    return d;
}
String RgRadio::log_safe(const String& line, const String& api_key) {
    rg::RadioCredentials c;
    c.api_key = to_std(api_key);
    return from_std(rg::radio_log_safe(to_std(line), c));
}
String RgRadio::percent_encode(const String& s) { return from_std(rg::percent_encode(to_std(s))); }

void RgRadio::_bind_methods() {
    using godot::D_METHOD;
    using godot::ClassDB;
    ClassDB::bind_method(D_METHOD("initialize", "data_dir"), &RgRadio::initialize);
    ClassDB::bind_method(D_METHOD("is_initialized"), &RgRadio::is_initialized);
    ClassDB::bind_method(D_METHOD("set_history", "entries", "unix_now"), &RgRadio::set_history);
    ClassDB::bind_method(D_METHOD("get_history"), &RgRadio::get_history);
    ClassDB::bind_method(D_METHOD("set_source_off"), &RgRadio::set_source_off);
    ClassDB::bind_method(D_METHOD("set_source_folder", "folder"), &RgRadio::set_source_folder);
    ClassDB::bind_method(D_METHOD("set_source_service_pending"), &RgRadio::set_source_service_pending);
    ClassDB::bind_method(D_METHOD("set_source_service_library", "json"), &RgRadio::set_source_service_library);
    ClassDB::bind_method(D_METHOD("set_source_unavailable"), &RgRadio::set_source_unavailable);
    ClassDB::bind_method(D_METHOD("tick", "telemetry", "drive"), &RgRadio::tick);
    ClassDB::bind_method(D_METHOD("road_from_speed_limit", "kind", "kph"), &RgRadio::road_from_speed_limit);
    ClassDB::bind_method(D_METHOD("road_from_osm", "highway_rank", "kind", "kph"), &RgRadio::road_from_osm);
    ClassDB::bind_method(D_METHOD("set_power", "on"), &RgRadio::set_power);
    ClassDB::bind_method(D_METHOD("toggle_power"), &RgRadio::toggle_power);
    ClassDB::bind_method(D_METHOD("next_station"), &RgRadio::next_station);
    ClassDB::bind_method(D_METHOD("prev_station"), &RgRadio::prev_station);
    ClassDB::bind_method(D_METHOD("select_station", "index"), &RgRadio::select_station);
    ClassDB::bind_method(D_METHOD("toggle_auto"), &RgRadio::toggle_auto);
    ClassDB::bind_method(D_METHOD("next_or_power_on"), &RgRadio::next_or_power_on);
    ClassDB::bind_method(D_METHOD("availability_hint", "source", "has_key"), &RgRadio::availability_hint);
    ClassDB::bind_method(D_METHOD("loudness_gain_db", "lufs", "headroom_db"), &RgRadio::loudness_gain_db);
    ClassDB::bind_method(D_METHOD("skip"), &RgRadio::skip);
    ClassDB::bind_method(D_METHOD("set_volume", "v"), &RgRadio::set_volume);
    ClassDB::bind_method(D_METHOD("on_track_ended"), &RgRadio::on_track_ended);
    ClassDB::bind_method(D_METHOD("on_track_failed", "reason"), &RgRadio::on_track_failed);
    ClassDB::bind_method(D_METHOD("get_state", "now_s"), &RgRadio::get_state);
    ClassDB::bind_method(D_METHOD("get_mix", "listener", "paused", "master_volume"), &RgRadio::get_mix);
    ClassDB::bind_static_method("RgRadio", D_METHOD("parse_credentials", "text"), &RgRadio::parse_credentials);
    ClassDB::bind_static_method("RgRadio", D_METHOD("log_safe", "line", "api_key"), &RgRadio::log_safe);
    ClassDB::bind_static_method("RgRadio", D_METHOD("percent_encode", "s"), &RgRadio::percent_encode);
}

} // namespace rg_godot
