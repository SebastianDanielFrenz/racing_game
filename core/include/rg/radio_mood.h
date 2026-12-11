// radio_mood.h - the radio's mood classifier (docs/radio_plan.md section 2). Engine-neutral, presentation only.
// A pure function of the telemetry sequence and the config: the clock is RadioTelemetry::t_s, never the wall clock.
#pragma once

#include <array>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace rg {

enum class RadioMood { Drift, CityInsane, AutobahnFlatOut, NightCruise, CityNormal, OpenRoad, Spirited, Parked };
constexpr int kRadioMoodCount = 8;
const char* radio_mood_name(RadioMood m); // "drift", "city_insane", ...
std::optional<RadioMood> parse_radio_mood(const std::string& name);
const char* radio_mood_label(RadioMood m); // short HUD word: "DRIFT", "CITY", ...

enum class RadioRoadClass { Unknown, Urban, Rural, Motorway };

// What the adapter fills each frame (and tests fill from recorded drives). Units: SI, angles in degrees where named.
struct RadioTelemetry {
    double t_s = 0;               // monotonically increasing clock
    double speed_mps = 0;
    double rear_slip_deg = 0;     // mean |slip angle| of the rear axle
    double yaw_rate_rad_s = 0;    // signed
    double lat_g = 0;             // signed
    double long_g = 0;            // signed
    double throttle = 0;          // 0..1
    double brake = 0;             // 0..1
    RadioRoadClass road = RadioRoadClass::Unknown;
    bool urban = false;           // the G5 flag
    double sun_elevation_deg = 45;
    bool rain = false;
    bool fog = false;
};

struct RadioMoodConfig {
    // typical speeds per road class (km/h)
    double typical_urban_kph = 50, typical_rural_kph = 100, typical_motorway_kph = 130;
    // smoothing: tau of the falling side (speed_tau_s, aggression_tau_s) and of the rising side (*_attack_tau_s): fast attack, slow release
    double speed_tau_s = 5, aggression_tau_s = 10, speed_attack_tau_s = 1.5, aggression_attack_tau_s = 2;
    // aggression = throttle_w*throttle + lat_w*min(|lat_g|/lat_ref_g,1) + long_w*min(|long_g|/long_ref_g,1)
    double throttle_w = 0.4, lat_w = 0.4, long_w = 0.2, lat_ref_g = 0.8, long_ref_g = 0.5;
    // drift sample: rear slip and yaw rate above these
    double drift_slip_deg = 10, drift_yaw_rad_s = 0.3, drift_window_s = 20, drift_link_gap_s = 4;
    // Road-class filtering (owner 2026-12-10, drive log): an unknown match keeps the last known class for road_hold_s; a changed class
    // (and the urban flag) must persist road_debounce_s before it counts; leaving a motorway above road_fast_kph needs road_fast_debounce_s
    // (a track beside a trunk road must not win for a frame). urban_hold_s = the debounce of the urban flag alone.
    double urban_hold_s = 3, road_hold_s = 5, road_debounce_s = 2, road_fast_kph = 120, road_fast_debounce_s = 8;
    // evidence per mood: a mood whose rule hits gains dt, otherwise it loses dt * evidence_leak; it commits at entry_s (no continuous run needed)
    double evidence_leak = 0.5;
    // a car this many times faster than the road's typical speed outside town is spirited even without hard driving
    double rural_insane_speed_rel = 2.0;
    double night_sun_deg = -4;
    // road class from the OSM speed limit while no road-class feed exists (G3/G5): limit <= urban_limit -> urban, >= motorway_limit or unrestricted -> motorway
    double urban_limit_kph_max = 60, motorway_limit_kph_min = 110;
    // OSM highway tier (geo2map RoadSegment::rank, see session.h road_highway_rank): >= motorway_rank_min (trunk 8, motorway 9) is
    // a motorway; <= local_rank_max (track .. unclassified) is a local street (urban unless its numeric limit says otherwise).
    double motorway_rank_min = 8, local_rank_max = 4;
    double idle_speed_kph = 5, idle_time_s = 20;
    // mood thresholds
    double drift_share_min = 0.35;
    int drift_linked_min = 3;
    double insane_speed_rel = 1.8, city_speed_rel_max = 1.3;
    double autobahn_kph = 220;
    double night_speed_rel_max = 1.1, night_aggression_max = 0.35;
    double spirited_aggression_min = 0.6;
    // intensity = weighted mix of min(speed_rel/intensity_speed_rel_full,1), aggression, drift share
    double intensity_speed_w = 0.45, intensity_aggression_w = 0.35, intensity_drift_w = 0.2, intensity_speed_rel_full = 1.5;
    double intensity_rise_s = 3, intensity_fall_s = 8, weather_intensity_cut = 0.15;
    // hysteresis
    // entry_s: evidence a mood needs before it is committed (up-moves, towards higher energy, ignore min_hold_s);
    // exit_s: how long the CURRENT mood trails off after its own rule stopped holding before a lower-energy mood may take over (down-moves)
    std::array<double, kRadioMoodCount> entry_s{}, exit_s{}; // per mood, indexed by RadioMood
    double min_hold_s = 45; // holds a mood against DOWN-moves only
    RadioMood initial = RadioMood::OpenRoad;
    std::vector<RadioMood> priority; // evaluation order; OpenRoad is the fallback when nothing matches
    // energy of each mood 0..1: two moods further apart than far_energy_gap switch early (Radio)
    std::array<double, kRadioMoodCount> energy{};
    double far_energy_gap = 0.5;
};

// Strict parse of data/radio/mood.json (rg.radio_mood/1): every key required, unknown keys refused.
std::optional<RadioMoodConfig> parse_radio_mood_config(const std::string& json_text, std::string* err);
std::optional<RadioMoodConfig> load_radio_mood_config(const std::string& path, std::string* err);

struct RadioFeatures {
    double speed_kph = 0, speed_rel = 0, aggression = 0, drift_share = 0;
    int drift_linked = 0;
    bool urban = false, night = false, weather = false, idle = false;
};

class RadioMoodClassifier {
public:
    explicit RadioMoodClassifier(RadioMoodConfig cfg) : cfg_(std::move(cfg)), mood_(cfg_.initial) {}
    // Feed one sample; returns the committed (hysteresis-filtered) mood.
    RadioMood update(const RadioTelemetry& t);
    RadioMood mood() const { return mood_; }
    RadioMood candidate() const { return candidate_; } // what the rules say right now
    double intensity() const { return intensity_; }
    const RadioFeatures& features() const { return features_; }
    int switch_count() const { return switches_; }
    double last_switch_t() const { return last_switch_t_; }
    const RadioMoodConfig& config() const { return cfg_; }

private:
    std::array<bool, kRadioMoodCount> rule_hits() const; // every mood whose rule holds now (OpenRoad = none of the others)
    RadioMood evaluate_rules() const;
    RadioMoodConfig cfg_;
    bool started_ = false;
    bool last_road_motorway_ = false;
    // road filter state
    RadioRoadClass road_ = RadioRoadClass::Unknown;
    double road_known_t_ = -1e9;          // last time a known class was seen
    RadioRoadClass road_pending_ = RadioRoadClass::Unknown;
    double road_pending_since_ = 0;
    double urban_pending_since_ = 0;
    bool urban_pending_ = false;
    std::array<double, kRadioMoodCount> evidence_{};
    double own_off_s_ = 0; // leaky time the current mood's own rule has not held
    double last_t_ = 0;
    RadioMood mood_;
    RadioMood candidate_ = RadioMood::OpenRoad;
    RadioMood pending_ = RadioMood::OpenRoad;
    bool has_pending_ = false;
    double pending_since_ = 0, hold_until_ = 0, last_switch_t_ = 0;
    int switches_ = 0;
    // smoothed state
    double speed_ema_kph_ = 0, aggression_ema_ = 0, intensity_ = 0;
    bool urban_held_ = false;
    double idle_since_ = -1;
    // drift window: (t, drifting flag, yaw sign)
    struct DriftSample { double t; bool drifting; int sign; };
    std::deque<DriftSample> drift_;
    RadioFeatures features_;
};

struct RadioRoadInfo { RadioRoadClass road = RadioRoadClass::Unknown; bool urban = false; };
// limit_kind: 0 unknown, 1 numeric (limit_kph), 2 unrestricted (RoadSpeedMatch kind of the speed-limit dashboard).
RadioRoadInfo radio_road_from_speed_limit(const RadioMoodConfig& cfg, int limit_kind, double limit_kph);
// The matched way's highway tier first (rank < 0 = none known: the speed-limit rule above decides alone):
// trunk / motorway (and their links) -> Motorway whatever the limit; else a numeric limit <= urban_limit_kph_max -> Urban;
// a local street (rank <= local_rank_max) with no numeric limit -> Urban; everything else -> Rural.
RadioRoadInfo radio_road_from_osm(const RadioMoodConfig& cfg, int highway_rank, int limit_kind, double limit_kph);

// CSV of recorded telemetry: header line then rows
// t,speed_mps,rear_slip_deg,yaw_rate,lat_g,long_g,throttle,brake,road(0..3),urban,sun_deg,rain,fog
std::optional<std::vector<RadioTelemetry>> parse_telemetry_csv(const std::string& text, std::string* err);

} // namespace rg
