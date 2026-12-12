// rg/settings.cpp — see settings.h.
#include "rg/settings.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <system_error>

namespace rg {

namespace {

using detail::json;

SettingDef make_bool(const char* section, const char* name, const char* label, const char* help, bool def) {
    SettingDef d;
    d.section = section;
    d.key = std::string(section) + "." + name;
    d.label = label;
    d.help = help;
    d.type = SettingType::Bool;
    d.default_value = def;
    return d;
}

SettingDef make_int(const char* section, const char* name, const char* label, const char* help, std::int64_t def,
                    double lo, double hi, double step) {
    SettingDef d;
    d.section = section;
    d.key = std::string(section) + "." + name;
    d.label = label;
    d.help = help;
    d.type = SettingType::Int;
    d.default_value = def;
    d.min = lo;
    d.max = hi;
    d.step = step;
    return d;
}

SettingDef make_float(const char* section, const char* name, const char* label, const char* help, double def,
                      double lo, double hi, double step) {
    SettingDef d;
    d.section = section;
    d.key = std::string(section) + "." + name;
    d.label = label;
    d.help = help;
    d.type = SettingType::Float;
    d.default_value = def;
    d.min = lo;
    d.max = hi;
    d.step = step;
    return d;
}

SettingDef make_choice(const char* section, const char* name, const char* label, const char* help, const char* def,
                       std::vector<std::string> choices) {
    SettingDef d;
    d.section = section;
    d.key = std::string(section) + "." + name;
    d.label = label;
    d.help = help;
    d.type = SettingType::Choice;
    d.default_value = std::string(def);
    d.choices = std::move(choices);
    return d;
}

std::vector<SettingDef> build_schema() {
    std::vector<SettingDef> s;
    s.push_back(make_choice("graphics", "window_mode", "Window mode",
                            "Windowed, borderless full screen, or exclusive full screen.", "windowed",
                            {"windowed", "fullscreen", "exclusive_fullscreen"}));
    {
        // Mobile renderer (2026-10-15): the engine renderer. The choice ids are engine-neutral words; the Godot
        // adapter maps them to its rendering methods (main.gd, user://renderer_override.cfg).
        SettingDef r = make_choice("graphics", "renderer", "Renderer",
                                   "mobile = the Vulkan renderer (default, the one VR uses; fewer draw calls). "
                                   "compatibility = the OpenGL renderer the game used before, as a fallback for "
                                   "drivers where Vulkan fails or looks wrong. forward_plus = the desktop quality "
                                   "renderer (Vulkan/D3D12; more lights per object, room for screen-space effects; "
                                   "costs more GPU time; not for the standalone headset). A --rendering-method on the "
                                   "command line wins over this setting.",
                                   "mobile", {"mobile", "compatibility", "forward_plus"});
        r.applies_live = false;
        r.applies_on_restart = true;
        s.push_back(std::move(r));
    }
    s.push_back(make_bool("graphics", "vsync", "Vertical sync", "Wait for the display refresh (no tearing).", true));
    s.push_back(make_int("graphics", "max_fps", "Maximum frame rate",
                         "Caps the render rate. 0 = unlimited. The simulation runs at its own fixed rate either way.", 0,
                         0.0, 360.0, 10.0));
    s.push_back(make_choice("graphics", "surface_detail", "Surface detail",
                            "Ground and road textures. off = plain colours (cheapest), low = colour textures, high = "
                            "colour and relief (normal) textures, wet-road reflections.",
                            "high", {"off", "low", "high"}));
    // fields plan F3/F4/F5: the colour tier, the low tier and the billboard, medium and high tiers (docs/fields_plan.md 2.3, 2.6).
    s.push_back(make_choice("graphics", "field_detail", "Field colours",
                            "Crop colour and detail on fields. Higher costs GPU time.",
                            "colour", {"off", "colour", "low", "billboard", "medium", "high"}));
    // perf (2026-10-15): both default to the look before they existed.
    s.push_back(make_choice("graphics", "shadow_quality", "Sun shadows",
                            "high = four shadow cascades to 300 m, terrain casts (the full look). medium = two "
                            "cascades. low = two cascades to 150 m, terrain does not cast. off = no sun shadows. "
                            "Each cascade draws every shadow caster again.",
                            "high", {"off", "low", "medium", "high"}));
    s.push_back(make_float("graphics", "render_scale", "3D resolution scale",
                           "Renders the 3D world at this share of the window resolution and scales it up; menus and "
                           "the HUD stay sharp. 1 = native. Helps when the graphics card is the limit (4K).",
                           1.0, 0.5, 1.0, 0.05));
    {
        SettingDef lod = make_choice("graphics", "car_lod", "Car detail at a distance",
                                     "full = every car model at full detail at any distance (the full look). high / "
                                     "medium / low = cars whose model has coarser LOD files switch to them beyond the "
                                     "model's own distances for that tier (high: 15 m and 60 m for the shipped cars); "
                                     "small details such as plate text drop out first. Applies when a car is loaded.",
                                     "full", {"full", "high", "medium", "low"});
        lod.applies_live = false;
        s.push_back(lod);
    }
    s.push_back(make_float("graphics", "rain_density", "Rain drops",
                           "Density of the falling rain and snow around the camera. 0 = none (the road still gets wet).",
                           1.0, 0.0, 1.0, 0.1));
    s.push_back(make_float("graphics", "smoke_density", "Tyre smoke",
                           "How much tyre smoke is drawn (0 = none, 1 = the full particle budget).", 1.0, 0.0, 1.0, 0.1));
    s.push_back(make_float("camera", "fov_deg", "Field of view",
                           "Vertical field of view of the driving cameras, in degrees.", 70.0, 50.0, 110.0, 1.0));
    s.push_back(make_float("camera", "body_motion", "Driver body motion",
                           "How strongly the driver's head moves with the car's forces in the cockpit views (VR "
                           "included). 0 = off, 1 = full.",
                           1.0, 0.0, 1.0, 0.05));
    s.push_back(make_float("audio", "master_volume", "Master volume", "Scales every sound.", 1.0, 0.0, 1.0, 0.05));
    s.push_back(make_float("audio", "engine_volume", "Engine volume", "Engine sound level, before the master volume.",
                           1.0, 0.0, 1.0, 0.05));
    s.push_back(make_float("audio", "tyre_volume", "Tyre volume", "Tyre noise level, before the master volume.", 1.0,
                           0.0, 1.0, 0.05));
    s.push_back(make_float("audio", "wind_volume", "Wind volume", "Wind noise level, before the master volume.", 1.0,
                           0.0, 1.0, 0.05));
    // Difficulty (owner on PR #33): the mechanical damage model (rg/damage.h) - parts that wear when the engine runs too
    // hot. Separate from any later collision damage, which gets its own switch here.
    s.push_back(make_bool("difficulty", "mechanical_damage", "Mechanical damage",
                          "Engine and cooling parts wear when they run too hot (radiator, fan, head gasket, crank "
                          "bearings, pistons) and a worn-out engine seizes until the car is repaired (pause menu or "
                          "garage). Off = nothing wears and stored damage has no effect; it is kept and acts again when "
                          "this is switched back on. Collision damage is not part of this switch.",
                          true));
    // Tyre wear (RACE-14, physics_sim tyre wear): the game multiplier makes a set of tyres last a play session rather than
    // a season. Applies when the next world loads (the physics World is built with it).
    {
        SettingDef on = make_bool("difficulty", "tyre_wear", "Tyre wear",
                                  "Tyres lose tread and heat up, and worn or cold tyres grip less. Off = tyres stay as new. "
                                  "Takes effect when the next world loads.",
                                  true);
        on.applies_live = false;
        s.push_back(std::move(on));
        SettingDef mult = make_float("difficulty", "tyre_wear_multiplier", "Tyre wear speed",
                                     "How much faster than real life tyres wear (1 = real). Takes effect when the next world "
                                     "loads.",
                                     20.0, 0.0, 1000.0, 1.0);
        mult.applies_live = false;
        s.push_back(std::move(mult));
        SettingDef vis = make_float("difficulty", "tyre_wear_visual_scale", "Tyre wear visual scale",
                                    "Scales the displayed wear rate only (smoke, effects); it never changes the wear. Takes "
                                    "effect when the next world loads.",
                                    1.0, 0.0, 100.0, 0.1);
        vis.applies_live = false;
        s.push_back(std::move(vis));
        SettingDef zones = make_bool("difficulty", "tyre_wear_zones", "Tyre tread zones",
                                     "Wear and heat each tyre in three zones (inner, middle, outer), so camber and cornering "
                                     "wear one edge faster. Off = one tread zone. Takes effect when the next world loads.",
                                     true);
        zones.applies_live = false;
        s.push_back(std::move(zones));
    }
    SettingDef store;
    store.section = "map_data";
    store.key = "map_data.store_dir";
    store.label = "Map data folder";
    store.help = "Folder holding the geo2map tile store (tiles.sqlite3). Empty = RG_G2M_HOME, else cache/g2m/home-r1 in "
                 "the game folder. Takes effect when the next world loads.";
    store.type = SettingType::Path;
    store.default_value = std::string();
    store.applies_live = false;
    s.push_back(std::move(store));
    SettingDef server;
    server.section = "network"; server.key = "network.server_url";
    server.label = "World server URL";
    server.help = "HTTP endpoint, e.g. http://127.0.0.1:47101. Empty = local single player. Takes effect when the next world loads; RG_SERVER_URL overrides this setting.";
    server.type = SettingType::Path; server.default_value = std::string(); server.applies_live = false;
    s.push_back(std::move(server));

    // In-car radio (docs/radio_plan.md; owner decisions 2026-12-10): the music source is chosen here and never while driving;
    // a change applies at once (no world reload, owner 2026-12-11): the radio rebuilds its source in the background. The AtriHord API key is NOT a setting: it lives in radio_credentials.cfg.
    {
        SettingDef src = make_choice("radio", "source", "Music source",
                                     "Where the radio gets its music: a folder on this PC, or a music service with the AtriHord "
                                     "API (the key goes in radio_credentials.cfg). Applies at once.",
                                     "off", {"off", "folder", "service"});
        src.applies_live = true;
        s.push_back(std::move(src));
        SettingDef folder;
        folder.section = "radio"; folder.key = "radio.folder"; folder.label = "Music folder";
        folder.help = "Folder with music (mp3, ogg, wav). Subfolders named like a mood (night, fast, city, drift, ...) or like a "
                      "station pick that music. Applies at once.";
        folder.type = SettingType::Path; folder.default_value = std::string(); folder.applies_live = true;
        s.push_back(std::move(folder));
        SettingDef url;
        url.section = "radio"; url.key = "radio.service_url"; url.label = "Music service URL";
        url.help = "Address of the music service, e.g. https://music.example.org. Applies at once.";
        url.type = SettingType::Path; url.default_value = std::string(); url.applies_live = true;
        s.push_back(std::move(url));
        // In the Audio section with the other volumes (owner 2026-12-10; was radio.volume, a same-day key, not migrated).
        s.push_back(make_float("audio", "radio_volume", "Radio volume", "Radio level, before the master volume.", 0.7, 0.0, 1.0, 0.05));
        // Owner 2026-12-11: optional speed-dependent radio volume. "Radio volume" is the level at speed; the ramp lowers it
        // toward a standstill by up to 15 dB at full strength, so a fast car never pushes the radio past its own level (no clipping).
        s.push_back(make_bool("audio", "radio_speed_volume", "Radio louder with speed", "The radio gets quieter when slow and back to its volume at speed (about 160 km/h).", false));
        s.push_back(make_float("audio", "radio_speed_volume_amount", "Speed volume strength", "How much quieter the radio is when standing still, with the option above on. 1 = 15 dB.", 0.5, 0.0, 1.0, 0.05));
        s.push_back(make_bool("audio", "radio_car_speakers", "Car speaker sound", "The radio inside the car sounds like the car's own speakers (a bass cut, a treble roll-off; some cars have none). Off: the radio is played flat inside. Outside the car it is always muffled.", true));
        SettingDef st = make_int("radio", "station", "Radio station", "The radio's last station (0 = Auto).", 0, 0, 31, 1);
        st.shown = false;
        s.push_back(std::move(st));
        SettingDef pw = make_bool("radio", "power", "Radio on", "The radio's power switch.", false);
        pw.shown = false;
        s.push_back(std::move(pw));
    }

    // Car browser view state (R6c): persisted, not shown on the settings screen.
    const auto hidden = [](SettingDef d) {
        d.shown = false;
        if (d.help.empty()) d.help = "Car browser view state.";
        return d;
    };
    s.push_back(hidden(make_choice("browser", "group_by", "Browser grouping", "", "body_type",
                                   {"body_type", "drive_layout", "power_band", "manufacturer", "none"})));
    s.push_back(hidden(make_choice("browser", "sort_key", "Browser sort", "", "name",
                                   {"name", "power", "torque", "mass", "power_to_weight", "displacement"})));
    s.push_back(hidden(make_bool("browser", "sort_desc", "Browser sort descending", "", false)));
    for (const char* name : {"filter_layouts", "filter_body_types", "filter_power_bands"}) {
        SettingDef d;
        d.section = "browser";
        d.key = std::string("browser.") + name;
        d.label = std::string("Browser ") + name;
        d.type = SettingType::Path; // a comma-separated list of ids
        d.default_value = std::string();
        s.push_back(hidden(std::move(d)));
    }
    // Headlamp switch position (rg::LightMode, the lights action cycles it): persisted like the
    // auto-shift preference survives, not shown on the settings screen.
    SettingDef light = make_choice("cabin", "light_mode", "Headlamp switch", "", "auto", {"auto", "on", "off"});
    light.shown = false;
    light.help = "Headlamp switch position: auto (light sensor), on (dipped beam) or off. The lights key cycles it.";
    s.push_back(std::move(light));
    // Telemetry overlay (RACE-13): on/off is a normal setting, the last tab is persisted state (hidden).
    s.push_back(make_bool("graphics", "telemetry_overlay", "Telemetry overlay",
                          "Shows the telemetry panel (speeds, inputs, tyres, suspension) over the game. The telemetry key "
                          "switches it too; the tab keys change the page.",
                          false));
    {
        SettingDef tab = make_int("graphics", "telemetry_tab", "Telemetry tab", "The telemetry overlay's last page.", 0, 0, 3, 1);
        tab.shown = false;
        s.push_back(std::move(tab));
    }
    // Garage upgrade lists: show the choices the car cannot fit too (greyed out with the reason). Persisted, hidden.
    s.push_back(hidden(make_bool("garage", "show_all_upgrades", "Show all upgrades", "", false)));
    return s;
}

bool is_integral(double v) { return std::isfinite(v) && v == std::floor(v) && std::fabs(v) < 9.0e15; }

bool valid_path(const std::string& p) {
    if (p.size() > 1024) return false;
    return std::none_of(p.begin(), p.end(), [](unsigned char c) { return c < 0x20 || c == 0x7f; });
}

double clamp_to(double v, double lo, double hi, bool& clamped) {
    if (v < lo) {
        clamped = true;
        return lo;
    }
    if (v > hi) {
        clamped = true;
        return hi;
    }
    return v;
}

// Converts `in` to the def's type, validating. On success sets `out` and, for
// numbers, *clamped. On failure sets *err.
bool coerce(const SettingDef& def, const SettingValue& in, SettingValue& out, bool* clamped, std::string* err) {
    bool was_clamped = false;
    const auto set_err = [&](const std::string& m) {
        if (err != nullptr) *err = def.key + ": " + m;
        return false;
    };
    switch (def.type) {
        case SettingType::Bool:
            if (const bool* b = std::get_if<bool>(&in)) {
                out = *b;
                return true;
            }
            return set_err("expected a boolean");
        case SettingType::Int: {
            double v = 0.0;
            if (const auto* i = std::get_if<std::int64_t>(&in)) v = static_cast<double>(*i);
            else if (const auto* d = std::get_if<double>(&in)) {
                if (!is_integral(*d)) return set_err("expected a whole number");
                v = *d;
            } else return set_err("expected a whole number");
            out = static_cast<std::int64_t>(clamp_to(v, def.min, def.max, was_clamped));
            break;
        }
        case SettingType::Float: {
            double v = 0.0;
            if (const auto* i = std::get_if<std::int64_t>(&in)) v = static_cast<double>(*i);
            else if (const auto* d = std::get_if<double>(&in)) v = *d;
            else return set_err("expected a number");
            if (!std::isfinite(v)) return set_err("expected a finite number");
            out = clamp_to(v, def.min, def.max, was_clamped);
            break;
        }
        case SettingType::Choice: {
            const std::string* s = std::get_if<std::string>(&in);
            if (s == nullptr) return set_err("expected a string");
            if (std::find(def.choices.begin(), def.choices.end(), *s) == def.choices.end()) {
                return set_err("\"" + *s + "\" is not one of the choices");
            }
            out = *s;
            return true;
        }
        case SettingType::Path: {
            const std::string* s = std::get_if<std::string>(&in);
            if (s == nullptr) return set_err("expected a string");
            if (!valid_path(*s)) return set_err("not a valid path");
            out = *s;
            return true;
        }
    }
    if (clamped != nullptr) *clamped = was_clamped;
    return true;
}

SettingValue neutral_for(SettingType t) {
    switch (t) {
        case SettingType::Bool: return false;
        case SettingType::Int: return std::int64_t{0};
        case SettingType::Float: return 0.0;
        case SettingType::Choice:
        case SettingType::Path: return std::string();
    }
    return false;
}

bool scalar_from_json(const json& j, SettingValue& out) {
    if (j.is_boolean()) out = j.get<bool>();
    else if (j.is_number_integer()) out = j.get<std::int64_t>();
    else if (j.is_number_float()) out = j.get<double>();
    else if (j.is_string()) out = j.get<std::string>();
    else return false;
    return true;
}

json json_from_value(const SettingValue& v) {
    if (const bool* b = std::get_if<bool>(&v)) return *b;
    if (const auto* i = std::get_if<std::int64_t>(&v)) return *i;
    if (const double* d = std::get_if<double>(&v)) return *d;
    return std::get<std::string>(v);
}

} // namespace

namespace {
std::vector<SettingDef>& mutable_schema() {
    static std::vector<SettingDef> schema = build_schema();
    return schema;
}
std::map<std::string, std::string>& extension_titles() {
    static std::map<std::string, std::string> titles;
    return titles;
}
} // namespace

const std::vector<SettingDef>& settings_schema() { return mutable_schema(); }

void extend_settings_schema(const std::vector<SettingDef>& defs, const std::string& section,
                            const std::string& section_title) {
    std::vector<SettingDef>& schema = mutable_schema();
    for (const SettingDef& d : defs) {
        const auto it = std::find_if(schema.begin(), schema.end(), [&](const SettingDef& e) { return e.key == d.key; });
        if (it != schema.end()) *it = d;
        else schema.push_back(d);
    }
    if (!section.empty()) extension_titles()[section] = section_title;
}

const SettingDef* find_setting(const std::string& key) {
    for (const SettingDef& d : settings_schema()) {
        if (d.key == key) return &d;
    }
    return nullptr;
}

std::vector<std::string> settings_sections() {
    std::vector<std::string> out;
    for (const SettingDef& d : settings_schema()) {
        if (!d.shown) continue;
        if (std::find(out.begin(), out.end(), d.section) == out.end()) out.push_back(d.section);
    }
    return out;
}

std::string settings_section_title(const std::string& section) {
    if (section == "graphics") return "Graphics";
    if (section == "camera") return "Camera";
    if (section == "audio") return "Audio";
    if (section == "difficulty") return "Difficulty";
    if (section == "network") return "Network";
    if (section == "map_data") return "Map data";
    if (section == "radio") return "Radio";
    if (const auto it = extension_titles().find(section); it != extension_titles().end()) return it->second;
    return section;
}

const std::vector<SettingsMigration>& default_settings_migrations() {
    static const std::vector<SettingsMigration> none;
    return none;
}

Settings::Settings() { reset_all(); dirty_ = false; }

void Settings::reset_all() {
    values_.clear();
    for (const SettingDef& d : settings_schema()) values_[d.key] = d.default_value;
    dirty_ = true;
}

void Settings::reset(const std::string& key) {
    if (const SettingDef* d = find_setting(key)) {
        values_[key] = d->default_value;
        dirty_ = true;
    }
}

SettingValue Settings::get(const std::string& key) const {
    const auto it = values_.find(key);
    if (it != values_.end()) return it->second;
    const SettingDef* d = find_setting(key);
    return d != nullptr ? d->default_value : SettingValue(false);
}

bool Settings::get_bool(const std::string& key) const {
    const SettingValue v = get(key);
    const bool* b = std::get_if<bool>(&v);
    return b != nullptr && *b;
}

std::int64_t Settings::get_int(const std::string& key) const {
    const SettingValue v = get(key);
    if (const auto* i = std::get_if<std::int64_t>(&v)) return *i;
    if (const double* d = std::get_if<double>(&v)) return static_cast<std::int64_t>(*d);
    return 0;
}

double Settings::get_float(const std::string& key) const {
    const SettingValue v = get(key);
    if (const double* d = std::get_if<double>(&v)) return *d;
    if (const auto* i = std::get_if<std::int64_t>(&v)) return static_cast<double>(*i);
    return 0.0;
}

std::string Settings::get_string(const std::string& key) const {
    const SettingValue v = get(key);
    const std::string* s = std::get_if<std::string>(&v);
    return s != nullptr ? *s : std::string();
}

bool Settings::set(const std::string& key, const SettingValue& value, std::string* err, bool* clamped) {
    if (clamped != nullptr) *clamped = false;
    const SettingDef* def = find_setting(key);
    if (def == nullptr) {
        if (err != nullptr) *err = key + ": unknown setting";
        return false;
    }
    SettingValue coerced;
    if (!coerce(*def, value, coerced, clamped, err)) return false;
    if (values_[key] != coerced) {
        values_[key] = coerced;
        dirty_ = true;
    }
    return true;
}

std::string Settings::display_value(const std::string& key) const {
    const SettingDef* def = find_setting(key);
    if (def == nullptr) return {};
    char buf[64];
    switch (def->type) {
        case SettingType::Bool: return get_bool(key) ? "on" : "off";
        case SettingType::Int:
            if (key == "graphics.max_fps" && get_int(key) == 0) return "unlimited";
            return std::to_string(get_int(key));
        case SettingType::Float:
            if (def->decimals >= 0) std::snprintf(buf, sizeof(buf), "%.*f", def->decimals, get_float(key));
            else std::snprintf(buf, sizeof(buf), def->max <= 1.0 ? "%.2f" : "%.0f", get_float(key));
            return buf;
        case SettingType::Choice: return get_string(key);
        case SettingType::Path: return get_string(key).empty() ? "(default)" : get_string(key);
    }
    return {};
}

SettingsLoadReport Settings::load_text(const std::string& json_text, const std::vector<SettingsMigration>& migrations) {
    SettingsLoadReport report;
    reset_all();
    extras_.clear();
    dirty_ = false;

    const std::optional<json> parsed = detail::parse_json(json_text);
    if (!parsed || !parsed->is_object()) {
        report.parse_error = true;
        return report;
    }

    // Version.
    std::string format;
    if (detail::get_string(*parsed, "format", format) && format.rfind("rg.settings/", 0) == 0) {
        const std::string tail = format.substr(12);
        if (!tail.empty() && std::all_of(tail.begin(), tail.end(), [](unsigned char c) { return c >= '0' && c <= '9'; }) &&
            tail.size() < 6) {
            report.version_found = std::stoi(tail);
        }
    }
    report.from_newer = report.version_found > kSettingsFormatVersion;

    // Flatten: scalar members of the section objects (and scalars at top level)
    // into a SettingsDoc, everything else into extras as raw JSON.
    SettingsDoc doc;
    for (auto it = parsed->begin(); it != parsed->end(); ++it) {
        const std::string& name = it.key();
        if (name == "format") continue;
        if (it->is_object()) {
            for (auto m = it->begin(); m != it->end(); ++m) {
                const std::string key = name + "." + m.key();
                SettingValue v;
                if (scalar_from_json(*m, v)) doc[key] = v;
                else extras_[key] = m->dump();
            }
        } else {
            SettingValue v;
            if (scalar_from_json(*it, v)) doc[name] = v;
            else extras_[name] = it->dump();
        }
    }

    // Migrate older documents.
    if (report.version_found >= 1 && report.version_found < kSettingsFormatVersion) {
        for (int v = report.version_found; v < kSettingsFormatVersion; ++v) {
            for (const SettingsMigration& m : migrations) {
                if (m.from == v && m.apply) {
                    m.apply(doc);
                    report.migrated = true;
                }
            }
        }
    } else if (report.version_found == 0 && !migrations.empty()) {
        // A document with no readable format string is treated as version 0.
        for (int v = 0; v < kSettingsFormatVersion; ++v) {
            for (const SettingsMigration& m : migrations) {
                if (m.from == v && m.apply) {
                    m.apply(doc);
                    report.migrated = true;
                }
            }
        }
    }

    // Apply to the schema.
    for (const auto& [key, value] : doc) {
        const SettingDef* def = find_setting(key);
        if (def == nullptr) {
            extras_[key] = json_from_value(value).dump();
            report.unknown_keys.push_back(key);
            continue;
        }
        SettingValue coerced;
        bool clamped = false;
        if (!coerce(*def, value, coerced, &clamped, nullptr)) {
            report.invalid_keys.push_back(key);
            continue; // keeps the default
        }
        if (clamped) report.clamped_keys.push_back(key);
        values_[key] = coerced;
    }
    for (const auto& [key, raw] : extras_) {
        if (std::find(report.unknown_keys.begin(), report.unknown_keys.end(), key) == report.unknown_keys.end()) {
            report.unknown_keys.push_back(key);
        }
    }
    std::sort(report.unknown_keys.begin(), report.unknown_keys.end());
    dirty_ = !report.invalid_keys.empty() || !report.clamped_keys.empty() || report.migrated;
    return report;
}

SettingsLoadReport Settings::load_file(const std::string& path, const std::vector<SettingsMigration>& migrations) {
    const std::optional<std::string> text = detail::read_text_file(path);
    if (!text) {
        SettingsLoadReport r;
        reset_all();
        extras_.clear();
        dirty_ = false;
        r.file_missing = true;
        return r;
    }
    return load_text(*text, migrations);
}

std::string Settings::to_json() const {
    json root = json::object();
    root["format"] = "rg.settings/" + std::to_string(kSettingsFormatVersion);
    for (const SettingDef& d : settings_schema()) {
        root[d.section][d.key.substr(d.section.size() + 1)] = json_from_value(get(d.key));
    }
    for (const auto& [key, raw] : extras_) {
        const json value = json::parse(raw, nullptr, false);
        if (value.is_discarded()) continue;
        const std::size_t dot = key.find('.');
        if (dot == std::string::npos) root[key] = value;
        else root[key.substr(0, dot)][key.substr(dot + 1)] = value;
    }
    return root.dump(2) + "\n";
}

bool Settings::save_file(const std::string& path, std::string* err) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path target(path);
    if (target.has_parent_path()) fs::create_directories(target.parent_path(), ec);
    const fs::path tmp = fs::path(path + ".tmp");
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) {
            if (err != nullptr) *err = path + ": cannot write";
            return false;
        }
        out << to_json();
        out.flush();
        if (!out) {
            if (err != nullptr) *err = path + ": write failed";
            return false;
        }
    }
    ec.clear();
    fs::rename(tmp, target, ec);
    if (ec) {
        if (err != nullptr) *err = path + ": rename failed: " + ec.message();
        fs::remove(tmp, ec);
        return false;
    }
    dirty_ = false;
    return true;
}

} // namespace rg
