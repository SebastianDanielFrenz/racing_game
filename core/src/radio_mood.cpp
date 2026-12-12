#include "rg/radio_mood.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

namespace rg {

namespace {
struct MoodInfo { const char* name; const char* label; };
constexpr MoodInfo kMoods[kRadioMoodCount] = {
    {"drift", "DRIFT"}, {"city_insane", "CITY RUSH"}, {"autobahn_flat_out", "AUTOBAHN"}, {"night_cruise", "NIGHT"},
    {"city_normal", "CITY"}, {"open_road", "OPEN ROAD"}, {"spirited", "SPIRITED"}, {"parked", "PARKED"}};
double clamp01(double v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }
} // namespace

const char* radio_mood_name(RadioMood m) { return kMoods[static_cast<int>(m)].name; }
const char* radio_mood_label(RadioMood m) { return kMoods[static_cast<int>(m)].label; }
std::optional<RadioMood> parse_radio_mood(const std::string& name) {
    for (int i = 0; i < kRadioMoodCount; ++i)
        if (name == kMoods[i].name) return static_cast<RadioMood>(i);
    return std::nullopt;
}

// ---------------------------------------------------------------------------------------------------------------------
// config
// ---------------------------------------------------------------------------------------------------------------------
std::optional<RadioMoodConfig> parse_radio_mood_config(const std::string& text, std::string* err) {
    using detail::json;
    auto fail = [&](const std::string& m) -> std::optional<RadioMoodConfig> { if (err) *err = "radio mood: " + m; return std::nullopt; };
    auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) return fail("not a JSON object");
    RadioMoodConfig c;
    struct Field { const char* key; double* dst; double lo, hi; };
    const Field fields[] = {
        {"typical_urban_kph", &c.typical_urban_kph, 1, 500}, {"typical_rural_kph", &c.typical_rural_kph, 1, 500},
        {"typical_motorway_kph", &c.typical_motorway_kph, 1, 500}, {"speed_tau_s", &c.speed_tau_s, 0, 600}, {"speed_attack_tau_s", &c.speed_attack_tau_s, 0, 600}, {"aggression_attack_tau_s", &c.aggression_attack_tau_s, 0, 600},
        {"aggression_tau_s", &c.aggression_tau_s, 0, 600}, {"throttle_w", &c.throttle_w, 0, 1}, {"lat_w", &c.lat_w, 0, 1},
        {"long_w", &c.long_w, 0, 1}, {"lat_ref_g", &c.lat_ref_g, 0.01, 10}, {"long_ref_g", &c.long_ref_g, 0.01, 10},
        {"drift_slip_deg", &c.drift_slip_deg, 0, 90}, {"drift_yaw_rad_s", &c.drift_yaw_rad_s, 0, 10},
        {"drift_window_s", &c.drift_window_s, 1, 600}, {"drift_link_gap_s", &c.drift_link_gap_s, 0, 60},
        {"urban_hold_s", &c.urban_hold_s, 0, 600}, {"road_hold_s", &c.road_hold_s, 0, 600}, {"road_debounce_s", &c.road_debounce_s, 0, 60},
        {"road_fast_kph", &c.road_fast_kph, 0, 1000}, {"road_fast_debounce_s", &c.road_fast_debounce_s, 0, 120}, {"evidence_leak", &c.evidence_leak, 0, 10},
        {"rural_insane_speed_rel", &c.rural_insane_speed_rel, 0, 20}, {"night_sun_deg", &c.night_sun_deg, -90, 90}, {"urban_limit_kph_max", &c.urban_limit_kph_max, 1, 300}, {"motorway_limit_kph_min", &c.motorway_limit_kph_min, 1, 300},
        {"motorway_rank_min", &c.motorway_rank_min, 0, 20}, {"local_rank_max", &c.local_rank_max, -1, 20},
        {"idle_speed_kph", &c.idle_speed_kph, 0, 100}, {"idle_time_s", &c.idle_time_s, 0, 3600},
        {"drift_share_min", &c.drift_share_min, 0, 1}, {"insane_speed_rel", &c.insane_speed_rel, 0, 20},
        {"city_speed_rel_max", &c.city_speed_rel_max, 0, 20}, {"autobahn_kph", &c.autobahn_kph, 0, 1000},
        {"night_speed_rel_max", &c.night_speed_rel_max, 0, 20}, {"night_aggression_max", &c.night_aggression_max, 0, 1},
        {"spirited_aggression_min", &c.spirited_aggression_min, 0, 1}, {"intensity_speed_w", &c.intensity_speed_w, 0, 1},
        {"intensity_aggression_w", &c.intensity_aggression_w, 0, 1}, {"intensity_drift_w", &c.intensity_drift_w, 0, 1},
        {"intensity_speed_rel_full", &c.intensity_speed_rel_full, 0.1, 20}, {"intensity_rise_s", &c.intensity_rise_s, 0, 600},
        {"intensity_fall_s", &c.intensity_fall_s, 0, 600}, {"weather_intensity_cut", &c.weather_intensity_cut, 0, 1},
        {"min_hold_s", &c.min_hold_s, 0, 3600}, {"far_energy_gap", &c.far_energy_gap, 0, 1}};
    std::set<std::string> known = {"format", "drift_linked_min", "entry_s", "exit_s", "energy", "priority", "initial", "source"};
    for (const auto& f : fields) known.insert(f.key);
    for (auto it = doc->begin(); it != doc->end(); ++it)
        if (!known.count(it.key())) return fail("unknown key '" + it.key() + "'");
    std::string fmt;
    if (!detail::get_string(*doc, "format", fmt) || fmt != "rg.radio_mood/1") return fail("format must be rg.radio_mood/1");
    for (const auto& f : fields) {
        double v;
        if (!detail::get_number(*doc, f.key, v)) return fail(std::string("missing or non-numeric '") + f.key + "'");
        if (!(v >= f.lo && v <= f.hi)) return fail(std::string("'") + f.key + "' out of range");
        *f.dst = v;
    }
    double linked;
    if (!detail::get_number(*doc, "drift_linked_min", linked) || linked < 1 || linked > 50) return fail("bad drift_linked_min");
    c.drift_linked_min = static_cast<int>(linked);
    auto per_mood = [&](const char* key, std::array<double, kRadioMoodCount>& out, double hi) -> bool {
        auto it = doc->find(key);
        if (it == doc->end() || !it->is_object()) return false;
        std::set<std::string> seen;
        for (auto m = it->begin(); m != it->end(); ++m) {
            auto mood = parse_radio_mood(m.key());
            if (!mood || !m.value().is_number()) return false;
            double v = m.value().get<double>();
            if (!(v >= 0 && v <= hi)) return false;
            out[static_cast<int>(*mood)] = v;
            seen.insert(m.key());
        }
        return static_cast<int>(seen.size()) == kRadioMoodCount;
    };
    if (!per_mood("entry_s", c.entry_s, 3600)) return fail("'entry_s' must give every mood a number");
    if (!per_mood("exit_s", c.exit_s, 3600)) return fail("'exit_s' must give every mood a number");
    if (!per_mood("energy", c.energy, 1)) return fail("'energy' must give every mood a number in 0..1");
    std::string init;
    if (!detail::get_string(*doc, "initial", init) || !parse_radio_mood(init)) return fail("bad 'initial'");
    c.initial = *parse_radio_mood(init);
    auto pr = doc->find("priority");
    if (pr == doc->end() || !pr->is_array()) return fail("'priority' must be an array");
    std::set<RadioMood> seen;
    for (const auto& e : *pr) {
        auto mood = e.is_string() ? parse_radio_mood(e.get<std::string>()) : std::nullopt;
        if (!mood || *mood == RadioMood::OpenRoad || !seen.insert(*mood).second) return fail("bad 'priority' entry");
        c.priority.push_back(*mood);
    }
    if (c.priority.empty()) return fail("'priority' is empty");
    return c;
}

std::optional<RadioMoodConfig> load_radio_mood_config(const std::string& path, std::string* err) {
    auto text = detail::read_text_file(path);
    if (!text) { if (err) *err = "radio mood: cannot read " + path; return std::nullopt; }
    return parse_radio_mood_config(*text, err);
}

// ---------------------------------------------------------------------------------------------------------------------
// classifier
// ---------------------------------------------------------------------------------------------------------------------
std::array<bool, kRadioMoodCount> RadioMoodClassifier::rule_hits() const {
    const RadioFeatures& f = features_;
    std::array<bool, kRadioMoodCount> out{};
    bool any = false;
    for (RadioMood m : cfg_.priority) {
        bool hit = false;
        switch (m) {
        case RadioMood::Drift: hit = f.drift_share > cfg_.drift_share_min || f.drift_linked >= cfg_.drift_linked_min; break;
        case RadioMood::CityInsane: hit = f.urban && f.speed_rel > cfg_.insane_speed_rel; break;
        case RadioMood::AutobahnFlatOut: hit = last_road_motorway_ && f.speed_kph > cfg_.autobahn_kph; break;
        case RadioMood::NightCruise: hit = f.night && f.speed_rel < cfg_.night_speed_rel_max && f.aggression < cfg_.night_aggression_max; break;
        case RadioMood::CityNormal: hit = f.urban && f.speed_rel <= cfg_.city_speed_rel_max; break;
        case RadioMood::Spirited: hit = !f.urban && ((f.aggression > cfg_.spirited_aggression_min && f.drift_share <= cfg_.drift_share_min) || f.speed_rel > cfg_.rural_insane_speed_rel); break;
        case RadioMood::Parked: hit = f.idle; break;
        case RadioMood::OpenRoad: break;
        }
        out[static_cast<int>(m)] = hit;
        any = any || hit;
    }
    out[static_cast<int>(RadioMood::OpenRoad)] = !any;
    return out;
}

RadioMood RadioMoodClassifier::evaluate_rules() const {
    const auto hits = rule_hits();
    for (RadioMood m : cfg_.priority)
        if (hits[static_cast<int>(m)]) return m;
    return RadioMood::OpenRoad;
}

RadioMood RadioMoodClassifier::update(const RadioTelemetry& t) {
    const double dt = started_ ? std::max(0.0, t.t_s - last_t_) : 0.0;
    auto ema = [&](double& state, double input, double tau) {
        if (!started_ || tau <= 0) state = input;
        else state += (input - state) * (1.0 - std::exp(-dt / tau));
    };
    const double kph = t.speed_mps * 3.6;
    auto ema_ar = [&](double& state, double input, double tau_up, double tau_down) { ema(state, input, input > state ? tau_up : tau_down); };
    ema_ar(speed_ema_kph_, kph, cfg_.speed_attack_tau_s, cfg_.speed_tau_s);

    // road class and urban flag, filtered: unknown holds the last known class for road_hold_s, a change must persist (debounce)
    if (!started_) {
        road_ = t.road; urban_held_ = t.urban; road_known_t_ = t.road == RadioRoadClass::Unknown ? -1e9 : t.t_s;
        road_pending_ = road_; urban_pending_ = t.urban;
    } else if (t.road == RadioRoadClass::Unknown) {
        if (t.t_s - road_known_t_ > cfg_.road_hold_s) { road_ = RadioRoadClass::Unknown; }
    } else {
        road_known_t_ = t.t_s;
        if (t.road == road_) road_pending_ = road_;
        else {
            if (road_pending_ != t.road) { road_pending_ = t.road; road_pending_since_ = t.t_s; }
            const bool leaving_fast = road_ == RadioRoadClass::Motorway && speed_ema_kph_ > cfg_.road_fast_kph;
            const double need = road_ == RadioRoadClass::Unknown ? 0.0 : (leaving_fast ? cfg_.road_fast_debounce_s : cfg_.road_debounce_s);
            if (t.t_s - road_pending_since_ >= need) { road_ = t.road; road_pending_ = road_; }
        }
        if (t.urban == urban_held_) urban_pending_ = urban_held_;
        else {
            if (urban_pending_ != t.urban) { urban_pending_ = t.urban; urban_pending_since_ = t.t_s; }
            const bool leaving_fast = urban_held_ == false && road_ == RadioRoadClass::Motorway && speed_ema_kph_ > cfg_.road_fast_kph;
            if (t.t_s - urban_pending_since_ >= (leaving_fast ? cfg_.road_fast_debounce_s : cfg_.urban_hold_s)) { urban_held_ = t.urban; urban_pending_ = urban_held_; }
        }
    }

    double typical = urban_held_ ? cfg_.typical_urban_kph : cfg_.typical_rural_kph;
    if (road_ == RadioRoadClass::Motorway) typical = cfg_.typical_motorway_kph;
    else if (road_ == RadioRoadClass::Urban) typical = cfg_.typical_urban_kph;
    else if (road_ == RadioRoadClass::Rural) typical = cfg_.typical_rural_kph;
    last_road_motorway_ = road_ == RadioRoadClass::Motorway;

    const double inst_aggr = clamp01(cfg_.throttle_w * clamp01(t.throttle) + cfg_.lat_w * std::min(std::fabs(t.lat_g) / cfg_.lat_ref_g, 1.0) +
                                     cfg_.long_w * std::min(std::fabs(t.long_g) / cfg_.long_ref_g, 1.0));
    ema_ar(aggression_ema_, inst_aggr, cfg_.aggression_attack_tau_s, cfg_.aggression_tau_s);

    // drift window
    const bool drifting = std::fabs(t.rear_slip_deg) > cfg_.drift_slip_deg && std::fabs(t.yaw_rate_rad_s) > cfg_.drift_yaw_rad_s;
    drift_.push_back({t.t_s, drifting, t.yaw_rate_rad_s >= 0 ? 1 : -1});
    while (drift_.size() > 1 && t.t_s - drift_.front().t > cfg_.drift_window_s) drift_.pop_front();
    double drift_time = 0;
    int linked = 0, chain = 0;
    double last_end = -1e9;
    int prev_sign = 0;
    bool prev_drifting = false;
    for (size_t i = 0; i < drift_.size(); ++i) {
        const double next_t = i + 1 < drift_.size() ? drift_[i + 1].t : drift_[i].t;
        const double seg = next_t - drift_[i].t;
        if (drift_[i].drifting) {
            drift_time += seg;
            // a corner = a new drift episode or the yaw direction flipping inside one
            if (!prev_drifting || drift_[i].sign != prev_sign) {
                if (drift_[i].t - last_end <= cfg_.drift_link_gap_s) ++chain; else chain = 1;
                linked = std::max(linked, chain);
            }
            last_end = next_t;
        }
        prev_drifting = drift_[i].drifting;
        prev_sign = drift_[i].sign;
    }
    // a chain that has aged out of the window does not count
    if (t.t_s - last_end > cfg_.drift_link_gap_s) linked = 0;
    const double share = clamp01(drift_time / cfg_.drift_window_s);

    // idle
    if (kph < cfg_.idle_speed_kph) { if (idle_since_ < 0) idle_since_ = t.t_s; } else idle_since_ = -1;

    RadioFeatures& f = features_;
    f.speed_kph = speed_ema_kph_;
    f.speed_rel = speed_ema_kph_ / typical;
    f.aggression = aggression_ema_;
    f.drift_share = share;
    f.drift_linked = linked;
    f.urban = urban_held_;
    f.night = t.sun_elevation_deg < cfg_.night_sun_deg;
    f.weather = t.rain || t.fog;
    f.idle = idle_since_ >= 0 && t.t_s - idle_since_ > cfg_.idle_time_s;

    // intensity: 3 s rise, 8 s fall
    double target = clamp01(cfg_.intensity_speed_w * std::min(f.speed_rel / cfg_.intensity_speed_rel_full, 1.0) +
                            cfg_.intensity_aggression_w * f.aggression + cfg_.intensity_drift_w * std::min(f.drift_share / std::max(cfg_.drift_share_min, 1e-6), 1.0));
    if (f.weather) target = clamp01(target - cfg_.weather_intensity_cut);
    if (!started_) intensity_ = target;
    else ema(intensity_, target, target > intensity_ ? cfg_.intensity_rise_s : cfg_.intensity_fall_s);

    // hysteresis by accumulated evidence: a mood whose rule holds gains dt, otherwise it leaks; it commits once its evidence reaches
    // entry_s and the hold of the current mood is over (several short hits count, one flicker frame cannot reset them all)
    candidate_ = evaluate_rules();
    if (!started_) { hold_until_ = t.t_s; last_switch_t_ = t.t_s; }
    const auto hits = rule_hits();
    for (int i = 0; i < kRadioMoodCount; ++i) {
        const double cap = cfg_.entry_s[static_cast<std::size_t>(i)];
        evidence_[static_cast<std::size_t>(i)] = hits[static_cast<std::size_t>(i)] ? std::min(cap, evidence_[static_cast<std::size_t>(i)] + dt)
                                                                                   : std::max(0.0, evidence_[static_cast<std::size_t>(i)] - dt * cfg_.evidence_leak);
    }
    has_pending_ = candidate_ != mood_;
    if (has_pending_ && (pending_ != candidate_)) { pending_ = candidate_; pending_since_ = t.t_s; }
    {
        const bool own_holds = hits[static_cast<int>(mood_)];
        own_off_s_ = own_holds ? std::max(0.0, own_off_s_ - dt) : own_off_s_ + dt;
        const double e_now = cfg_.energy[static_cast<int>(mood_)];
        for (int k = 0; k <= static_cast<int>(cfg_.priority.size()); ++k) {
            const RadioMood m = k < static_cast<int>(cfg_.priority.size()) ? cfg_.priority[static_cast<std::size_t>(k)] : RadioMood::OpenRoad;
            if (m == mood_ || !hits[static_cast<int>(m)] || evidence_[static_cast<int>(m)] < cfg_.entry_s[static_cast<int>(m)]) continue;
            const bool up = cfg_.energy[static_cast<int>(m)] > e_now;
            // up (more energy): quick, no hold. down: only once the current mood's own rule has been off for its exit_s and the hold is over
            if (!up && (own_holds || own_off_s_ < cfg_.exit_s[static_cast<int>(mood_)] || t.t_s < hold_until_)) continue;
            mood_ = m;
            has_pending_ = false;
            hold_until_ = t.t_s + cfg_.min_hold_s;
            last_switch_t_ = t.t_s;
            own_off_s_ = 0;
            ++switches_;
            break;
        }
    }
    started_ = true;
    last_t_ = t.t_s;
    return mood_;
}

RadioRoadInfo radio_road_from_speed_limit(const RadioMoodConfig& cfg, int limit_kind, double limit_kph) {
    RadioRoadInfo r;
    if (limit_kind == 2) { r.road = RadioRoadClass::Motorway; return r; }
    if (limit_kind != 1) return r;
    if (limit_kph <= cfg.urban_limit_kph_max) { r.road = RadioRoadClass::Urban; r.urban = true; }
    else if (limit_kph >= cfg.motorway_limit_kph_min) r.road = RadioRoadClass::Motorway;
    else r.road = RadioRoadClass::Rural;
    return r;
}

RadioRoadInfo radio_road_from_osm(const RadioMoodConfig& cfg, int highway_rank, int limit_kind, double limit_kph) {
    if (highway_rank < 0) return radio_road_from_speed_limit(cfg, limit_kind, limit_kph);
    RadioRoadInfo r;
    if (highway_rank >= cfg.motorway_rank_min) { r.road = RadioRoadClass::Motorway; return r; }
    const bool numeric = limit_kind == 1;
    if ((numeric && limit_kph <= cfg.urban_limit_kph_max) || (!numeric && highway_rank <= cfg.local_rank_max)) { r.road = RadioRoadClass::Urban; r.urban = true; return r; }
    r.road = RadioRoadClass::Rural;
    return r;
}

// ---------------------------------------------------------------------------------------------------------------------
std::optional<std::vector<RadioTelemetry>> parse_telemetry_csv(const std::string& text, std::string* err) {
    std::istringstream in(text);
    std::string line;
    std::vector<RadioTelemetry> out;
    bool header = true;
    int ln = 0;
    while (std::getline(in, line)) {
        ++ln;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        if (header) { header = false; continue; }
        std::vector<double> v;
        std::stringstream ls(line);
        std::string cell;
        while (std::getline(ls, cell, ',')) {
            char* end = nullptr;
            double d = std::strtod(cell.c_str(), &end);
            if (end == cell.c_str()) { if (err) *err = "telemetry csv line " + std::to_string(ln) + ": bad number"; return std::nullopt; }
            v.push_back(d);
        }
        if (v.size() != 13) { if (err) *err = "telemetry csv line " + std::to_string(ln) + ": expected 13 columns"; return std::nullopt; }
        RadioTelemetry t;
        t.t_s = v[0]; t.speed_mps = v[1]; t.rear_slip_deg = v[2]; t.yaw_rate_rad_s = v[3]; t.lat_g = v[4]; t.long_g = v[5];
        t.throttle = v[6]; t.brake = v[7];
        t.road = v[8] >= 1 && v[8] <= 3 ? static_cast<RadioRoadClass>(static_cast<int>(v[8])) : RadioRoadClass::Unknown;
        t.urban = v[9] != 0; t.sun_elevation_deg = v[10]; t.rain = v[11] != 0; t.fog = v[12] != 0;
        out.push_back(t);
    }
    return out;
}

} // namespace rg
