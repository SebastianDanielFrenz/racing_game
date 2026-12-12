// godot_ext/src/rg_radio.h - RgRadio: thin Godot binding of rg::Radio (rg/radio.h). Conversion only: the mood model, station
// logic, track choice, crossfade/duck decisions and the cabin mix are rg_core's. GDScript (radio_player.gd) fetches, decodes
// and plays. The music source is set from settings only (folder or service), never from a driving control.
#pragma once

#include "rg/radio.h"
#include "rg/radio_library.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/string.hpp>

#include <future>
#include <memory>
#include <optional>

namespace rg_godot {

class RgRadio : public godot::RefCounted {
    GDCLASS(RgRadio, godot::RefCounted)

public:
    ~RgRadio() override;
    // Loads <data_dir>/radio/{mood,mood_queries,stations}.json; "" on success, else the error text.
    godot::String initialize(const godot::String& data_dir);
    [[nodiscard]] bool is_initialized() const { return radio_ != nullptr; }

    // The source (called when the world loads, from the settings values; never while driving).
    void set_source_off();
    void set_source_folder(const godot::String& folder);          // scans on a worker thread
    void set_source_service_pending();                            // the adapter is fetching the library
    void set_source_service_library(const godot::String& json);   // "" error text on success
    void set_source_unavailable();

    godot::Array tick(const godot::Dictionary& telemetry, const godot::Dictionary& drive);
    // played-recently memory (user://radio_history.json): [{ref, t}] with t = unix seconds; set before the first pick
    void set_history(const godot::Array& entries, double unix_now);
    godot::Array get_history() const;
    godot::Dictionary road_from_speed_limit(int kind, double kph) const; // {road:int, urban:bool}
    godot::Dictionary road_from_osm(int highway_rank, int kind, double kph) const; // the same, the way's highway tier first

    void set_power(bool on);
    void toggle_power();
    void next_station();
    void next_or_power_on();
    void prev_station();
    void select_station(int index);
    void toggle_auto();
    void skip();
    void set_volume(double v);
    void on_track_ended();
    godot::String on_track_failed(int reason); // 0 fetch, 1 auth, 2 format, 3 no audio; returns the HUD hint when the radio gives up

    godot::Dictionary get_state(double now_s) const;
    godot::Dictionary get_mix(const godot::Dictionary& listener, bool paused, double master_volume) const;

    // The credentials file text -> {has_key, api_key}. The key is for the request header only; never print it.
    godot::String availability_hint(const godot::String& source, bool has_key) const;
    // The levelling gain (dB) for a measured track: min(target - lufs, ceiling - peak); NaN if an input is not finite.
    double loudness_gain_db(double lufs, double headroom_db) const;
    static godot::Dictionary parse_credentials(const godot::String& text);
    // `line` with the key, every query string and any X-API-Key header text removed.
    static godot::String log_safe(const godot::String& line, const godot::String& api_key);
    static godot::String percent_encode(const godot::String& s);

protected:
    static void _bind_methods();

private:
    void poll_scan();
    std::unique_ptr<rg::Radio> radio_;
    rg::RadioLibrarySource source_;
    std::future<std::optional<rg::RadioLibrary>> scan_;
    bool scanning_ = false;
    godot::String last_error_;
    bool all_filtered_ = false; // the service library held only formats the player cannot decode
};

} // namespace rg_godot
