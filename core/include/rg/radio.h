// radio.h - rg::Radio: stations, track choice, crossfade and duck decisions (docs/radio_plan.md sections 3-4).
// Engine-neutral and presentation-only: the adapter fills RadioTelemetry/RadioDriveInput each frame, executes the
// commands (fetch + decode + play) and reports back (track ended / failed). Time is the telemetry clock.
#pragma once

#include "rg/radio_library.h"
#include "rg/radio_mood.h"

#include <optional>
#include <string>
#include <vector>

namespace rg {

struct RadioStationDef {
    std::string id, name;
    std::optional<RadioMood> mood; // a station bound to a mood ...
    std::string group;             // ... or to a playlist / folder name (lower-case); one of the two
    double intensity = 0.5;        // the intensity a mood-bound station plays at
    std::string logo;              // logo id shown on a change (default = id)
};

struct RadioConfig {
    double crossfade_s = 2.5, hud_show_s = 4, urgent_switch_s = 20;
    int recent_window = 20;
    int max_consecutive_failures = 3;
    double backoff_s[3] = {30, 120, 600};
    double duck_engine_db = 5, duck_horn_db = 6, duck_load_min = 0.8, duck_rpm_min = 0.7, duck_attack_s = 0.2, duck_release_s = 1.5;
    double pause_db = -10;
    // mix (compute_radio_mix)
    double outside_lowpass_hz = 800, outside_loss_db = 14, foot_ref_m = 3, foot_db_per_doubling = 6;
    double default_volume = 0.7;
    std::uint64_t seed = 7;   // 0 = a fresh seed from the OS every run (the shipped value; owner 2026-12-11: the same pick every start); tests give a fixed one
    int history_max = 200;    // played tracks remembered across restarts (the adapter stores them)
    std::string auto_name = "Auto", no_signal_text = "No signal";
    // short HUD hints for a press the radio cannot serve yet (first use): source off / no key / no tracks / still loading
    std::string hint_no_source = "Radio: set source in Settings", hint_no_key = "Radio: no key", hint_no_tracks = "Radio: no tracks", hint_loading = "Radio: loading";
    // why a track could not start (shown when the radio gives up after max_consecutive_failures)
    std::string hint_fetch_failed = "Radio: fetch failed", hint_auth = "Radio: key rejected", hint_format = "Radio: format", hint_no_audio = "Radio: no audio", hint_no_playable = "Radio: no playable files";
    double retry_gap_s = 1.5; // between two failed attempts (no skip storm)
    std::vector<std::string> formats = {"mp3", "ogg", "wav"}; // what the adapter can decode
    std::vector<RadioStationDef> stations; // selectable stations after Auto
    // Station / mood logo on the left screen edge (owner 2026-12-11): visible for logo_hold_s after the LAST station or Auto-mood
    // change, then a short fade. The adapter draws it at the given place (px at 720p logical, centre height as a screen fraction).
    double logo_hold_s = 3, logo_fade_s = 0.4, logo_left_px = 28, logo_size_px = 88, logo_center_y = 0.5;
    std::string mood_logos[kRadioMoodCount]; // the logo id of each mood under Auto
};
std::optional<RadioConfig> parse_radio_config(const std::string& json_text, std::string* err); // data/radio/stations.json
std::optional<RadioConfig> load_radio_config(const std::string& path, std::string* err);

struct RadioDriveInput {
    double engine_load = 0, rpm_frac = 0; // 0..1
    bool horn = false;
    bool paused = false;
};

enum class RadioFail { Fetch, Auth, Format, NoAudio };
enum class RadioCmdKind { Play, FadeOut, ShowNowPlaying, Stop };
struct RadioCommand {
    RadioCmdKind kind = RadioCmdKind::Stop;
    std::string ref, title, artist; // Play
    std::string now_playing;        // Play: the HUD text to show once the track really starts
    std::string pick_log;           // Play: why this track (mood, genre, bpm, score parts, history) for the RG_RADIO_PICK log line
    std::string genre; double bpm = 0; // Play: for the mood CSV
    std::string text;               // ShowNowPlaying
    double gain_db = 0;             // Play: the track's levelling gain (0 and gain_known = false: the player measures it)
    bool gain_known = false;
    double fade_s = 0;              // Play: fade in; FadeOut: fade out
    double show_s = 0;              // ShowNowPlaying
};

// What the adapter's mixer should do right now.
struct RadioMix {
    double gain = 0;           // linear, applied to the whole radio bus
    double highpass_hz = 0;    // 0 = off
    double lowpass_hz = 0;     // 0 = off
    double eq_db[6] = {0, 0, 0, 0, 0, 0}; // inside the cabin: the car's speaker EQ (32 / 100 / 320 / 1000 / 3200 / 10000 Hz)
};
struct RadioListener {
    bool inside_cabin = true;
    double cabin_loss_db = -1;   // extra attenuation outside the car; <0 = use the config default
    double foot_distance_m = 0;  // on foot: distance from the car (0 = not on foot)
    // The car's own speaker character inside the cabin (rg/car_speakers.h; all 0 = flat: no data for the car, or the setting is off).
    double car_highpass_hz = 0, car_lowpass_hz = 0, car_gain_db = 0;
    bool car_muted = false;      // no audio system fitted: the radio is silent
    double car_eq_db[6] = {0, 0, 0, 0, 0, 0}; // six-band EQ of the audio system (rg/car_speakers.h); the player applies it
};

class Radio {
public:
    Radio(RadioConfig cfg, RadioMoodClassifier classifier, RadioQueryTable queries);

    // The source: nullptr / Unavailable = no signal. The library must outlive its use here.
    void set_source(const IRadioSource* source);

    // ---- player controls (all safe while driving; the SOURCE is not switchable here, only in settings) ----
    void set_power(bool on);
    void toggle_power() { set_power(!power_); }
    void next_station() { step_station(+1); }
    void prev_station() { step_station(-1); }
    void select_station(int index); // 0 = Auto
    // The adapter replaced the music source and stopped its players (a live settings change): forget the running track, start a new one.
    void source_replaced();
    // The pad's "next station": while the radio is off it turns it on (first use), later presses step the station.
    void next_or_power_on();
    // "" when the radio can serve a press, else the short hint to show: source_setting is the settings value (off | folder | service),
    // has_key whether the credentials file holds a key (only asked for the service).
    std::string availability_hint(const std::string& source_setting, bool has_key) const;
    void toggle_auto();             // Auto <-> the last manual station
    void skip();                    // next track on the current station
    void set_volume(double v);

    // ---- adapter events ----
    void on_track_ended();
    // Why a track could not start; on_track_failed returns the short HUD hint when the radio gives up (3 in a row), else "".
    std::string on_track_failed(RadioFail reason = RadioFail::Fetch);

    // One call per frame. Returns the commands to execute.
    std::vector<RadioCommand> tick(const RadioTelemetry& t, const RadioDriveInput& drive);

    // ---- state for UI ----
    bool power() const { return power_; }
    bool is_auto() const { return station_ == 0; }
    int station() const { return station_; }
    int station_count() const { return static_cast<int>(cfg_.stations.size()) + 1; }
    std::string station_name(int index) const;
    double volume() const { return volume_; }
    bool no_signal() const { return no_signal_; }
    bool playing() const { return playing_; }
    const std::string& track_id() const { return track_id_; }
    const std::string& hud_text() const { return hud_text_; }
    bool hud_visible(double now_s) const { return !hud_text_.empty() && now_s < hud_until_; }
    // The logo of the current station (Auto: of the current mood). Hidden while the radio is off; each change restarts the hold.
    const std::string& logo_id() const { return logo_id_; }
    bool logo_visible(double now_s) const { return power_ && !logo_id_.empty() && now_s < logo_until_ + cfg_.logo_fade_s; }
    double logo_alpha(double now_s) const; // 1 during the hold, then a linear fade to 0 over logo_fade_s
    const RadioConfig& config() const { return cfg_; }
    const LoudnessLaw loudness_law() const { return queries_.law(); }
    double duck_db() const { return duck_db_; }
    const RadioMoodClassifier& classifier() const { return classifier_; }
    int tracks_started() const { return tracks_started_; }

    RadioMix mix(const RadioListener& listener, bool paused, double master_volume) const;

    // ---- played-recently memory across restarts (local only; the adapter stores it as user://radio_history.json) ----
    struct HistoryEntry { std::string ref; double unix_s = 0; };
    // `unix_now`: the wall clock at this call; entries keep wall-clock times so their age survives a restart
    void set_history(std::vector<HistoryEntry> h, double unix_now);
    const std::vector<HistoryEntry>& history() const { return history_; }

private:
    enum class Why { Boundary, StationChange, Mood, Retry };
    void step_station(int dir);
    void start_next(Why why, std::vector<RadioCommand>& out);
    void go_silent(std::vector<RadioCommand>& out, bool fade);
    void show(const std::string& text);
    std::string track_text(const RadioTrack& t) const;

    RadioConfig cfg_;
    RadioMoodClassifier classifier_;
    RadioQueryTable queries_;
    RadioRng rng_;
    const IRadioSource* source_ = nullptr;
    bool power_ = false;
    int station_ = 0, last_manual_ = 1;
    double volume_;
    double now_ = 0, last_tick_ = 0;
    bool ticked_ = false;
    bool playing_ = false, no_signal_ = false;
    std::string track_id_;
    double play_started_ = 0, duration_s_ = 0;
    RadioMood picked_mood_ = RadioMood::OpenRoad;
    bool picked_once_ = false, last_has_p3_ = false;
    RadioTrack cur_track_;            // the playing track (re-scored against the current mood)
    double mismatch_s_ = 0, last_early_t_ = -1e9, last_fit_check_ = -1e9;
    double last_p3_[3] = {0, 0, 0}; // the map position of the track picked last (continuity)
    bool want_start_ = false;      // power on / station change / skip waiting for the next tick
    Why want_why_ = Why::StationChange;
    int failures_ = 0, backoff_step_ = 0;
    double retry_at_ = 0;
    std::vector<std::string> recent_;
    std::vector<HistoryEntry> history_;
    double unix_base_ = 0; // wall-clock seconds at radio time 0
    std::string hud_text_;
    bool early_switch_due(double dt);
    double hud_until_ = 0;
    std::string logo_id_;
    double logo_until_ = 0;
    RadioMood logo_mood_ = RadioMood::OpenRoad;
    void show_logo();
    double duck_db_ = 0;
    int tracks_started_ = 0;
};

} // namespace rg
