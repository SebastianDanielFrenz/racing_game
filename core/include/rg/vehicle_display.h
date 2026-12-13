// rg/vehicle_display.h - the screens inside a vehicle's cabin (engine-neutral, no Godot type; shared by the racing
// game and the farm game).
//
// A vehicle's display file (data/displays/<model stem>.json, format rg.vehicle_display/1, strictly validated) lists its
// screens. A screen either shows the driving cluster ("content": "cluster"; drawn by the adapter's existing cluster)
// or runs the PAGE MODEL ("content": "pages"): a top menu of pages, one page shown below it.
//
// Page kinds:
//   stats        sections of rows; a row reads one named live value ("powertrain.drive_power_kw") or text
//                ("nitrous.state") from DisplayValues, which the adapter fills from the frame snapshot's published
//                groups. A row or section with "when" shows only while that value is non-zero (N2O rows on a car
//                without a kit vanish); a row whose value is absent shows "-".
//   maintenance  a list of DisplayNotice (label, text, severity, optional health bar), worst first. The source is the
//                game: cars pass damage_notices() of rg/damage.h, the farm game passes its service items and faults.
//                rg_core never includes a farm header.
// More kinds (navigation, ...) are added here; the loader refuses a kind it does not know.
//
// The model owns the layout in screen fractions (0..1, origin top-left), so a touch on the screen is resolved here
// against exactly what the last update() returned, and the adapter only draws rectangles and texts.
#pragma once

#include "rg/damage.h"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rg {

enum class DisplaySeverity { Normal = 0, Advice = 1, Warning = 2, Critical = 3 };
enum class DisplayPageKind { Stats, Maintenance };
enum class DisplayContent { Pages, Cluster };
enum class DisplayInput { NextPage, PreviousPage, Select, Back };

[[nodiscard]] std::string_view display_severity_name(DisplaySeverity s); // "normal" "advice" "warning" "critical"
[[nodiscard]] std::string_view display_page_kind_name(DisplayPageKind k);
// The action ids of the control schema (data/controls/actions.json) that drive a display, in DisplayInput order.
[[nodiscard]] std::string_view display_input_action(DisplayInput in);
[[nodiscard]] std::optional<DisplayInput> display_input_from_action(std::string_view action_id);

struct DisplayRowDef {
    std::string label;
    std::string value; // numeric source id, or empty
    std::string text;  // text source id, or empty (exactly one of value / text is set)
    std::string unit;
    std::string when;  // numeric source id: shown only while it is non-zero; empty = always
    double scale = 1.0, offset = 0.0; // shown = raw * scale + offset
    int decimals = 1;                 // at most (rg::format_number)
    bool has_bar = false;
    double bar_min = 0.0, bar_max = 1.0; // of the SHOWN value
    std::optional<double> warn_above, critical_above, warn_below, critical_below; // of the SHOWN value
};
struct DisplaySectionDef {
    std::string title; // empty = no header row
    std::string when;
    std::vector<DisplayRowDef> rows;
};
struct DisplayPageDef {
    std::string id, title;
    DisplayPageKind kind = DisplayPageKind::Stats;
    std::vector<DisplaySectionDef> sections; // stats
    std::string empty_text;                  // maintenance: shown when there is no notice
};
struct DisplayLayout {
    double menu_height = 0.17;  // top menu, fraction of the screen height
    int rows = 6;               // row slots below the menu
    double scroll_width = 0.09; // right strip with the scroll buttons (only when the page overflows)
};
struct DisplayDef {
    std::string id;
    std::string node; // the model node whose surface shows this screen
    DisplayContent content = DisplayContent::Pages;
    int width_px = 0, height_px = 0;
    bool touch = false;
    DisplayLayout layout;
    std::string start_page;
    std::vector<DisplayPageDef> pages;
};

struct VehicleDisplayConfig {
    std::vector<DisplayDef> displays;
    [[nodiscard]] const DisplayDef* find(std::string_view id) const;
};
// Exception-free; nullopt and *error (a sentence naming the display / page / row) on any problem.
[[nodiscard]] std::optional<VehicleDisplayConfig> parse_vehicle_display(std::string_view json_text, std::string* error);
[[nodiscard]] std::optional<VehicleDisplayConfig> load_vehicle_display(const std::string& path, std::string* error);

// Live values by source id. Booleans are 0 / 1.
struct DisplayValues {
    std::map<std::string, double, std::less<>> numbers;
    std::map<std::string, std::string, std::less<>> texts;
    void set(std::string_view id, double v) { numbers.insert_or_assign(std::string(id), v); }
    void set_text(std::string_view id, std::string_view v) { texts.insert_or_assign(std::string(id), std::string(v)); }
    [[nodiscard]] std::optional<double> number(std::string_view id) const;
    [[nodiscard]] const std::string* text(std::string_view id) const;
};

struct DisplayNotice {
    std::string id, label, text;
    DisplaySeverity severity = DisplaySeverity::Normal;
    double fraction = -1.0; // 0..1 bar (health, remaining), < 0 = none
};
// A car's damage parts as notices: every part with its health in percent; a damaged part is Advice, below
// `warning_health` Warning, the part that seized the engine Critical.
inline constexpr double kDamageWarningHealth = 0.5;
[[nodiscard]] std::vector<DisplayNotice> damage_notices(const std::vector<DamagePartView>& parts,
                                                        double warning_health = kDamageWarningHealth);

struct DisplayRect {
    double x = 0, y = 0, w = 0, h = 0;
    [[nodiscard]] bool contains(double u, double v) const { return u >= x && u < x + w && v >= y && v < y + h; }
};
struct DisplayTabView {
    std::string id, title;
    bool active = false;
    DisplaySeverity badge = DisplaySeverity::Normal; // worst notice of a maintenance page
    DisplayRect rect;
};
enum class DisplayRowKind { Section, Value, Notice, Empty };
struct DisplayRowView {
    DisplayRowKind kind = DisplayRowKind::Value;
    std::string label, text, unit;
    double bar = -1.0; // 0..1, < 0 = none
    DisplaySeverity severity = DisplaySeverity::Normal;
    DisplayRect rect;
};
struct DisplayView {
    std::string display_id, page_id, page_title;
    DisplayPageKind kind = DisplayPageKind::Stats;
    std::vector<DisplayTabView> tabs;
    std::vector<DisplayRowView> rows; // only the visible ones
    int first_row = 0, total_rows = 0;
    bool can_scroll_up = false, can_scroll_down = false;
    DisplayRect scroll_up, scroll_down; // zero-sized when the page fits
};

// One "pages" screen: which page is up and how far it is scrolled.
class DisplayModel {
public:
    DisplayModel() = default;
    explicit DisplayModel(DisplayDef def);
    [[nodiscard]] const DisplayDef& def() const { return def_; }
    [[nodiscard]] const std::string& page_id() const;
    [[nodiscard]] int page_index() const { return page_; }
    bool set_page(std::string_view id);
    // NextPage / PreviousPage wrap. Select scrolls one screenful down and wraps to the top at the end. Back scrolls to
    // the top, or from there returns to the start page. True when something changed.
    bool input(DisplayInput in);
    // A touch at screen fractions (u right, v down) against the last update(): a tab selects its page, the scroll
    // buttons scroll. True when something changed.
    bool touch(double u, double v);
    // Clamps the scroll position to the page as it is now and returns what to draw.
    const DisplayView& update(const DisplayValues& values, const std::vector<DisplayNotice>& notices);
    [[nodiscard]] const DisplayView& view() const { return view_; }
    [[nodiscard]] std::uint64_t revision() const { return revision_; } // counts page / scroll changes

private:
    bool scroll_to(int first);
    DisplayDef def_;
    int page_ = 0, start_ = 0, first_ = 0;
    std::uint64_t revision_ = 0;
    DisplayView view_;
};

// Where a ray meets a rectangular screen given by three of its corners (any frame, any unit): u runs from the
// top-left to the top-right corner, v from the top-left to the bottom-left one, both 0..1 on the screen; distance is
// along the (not necessarily unit) direction. nullopt when the ray is parallel, points away or misses the rectangle.
struct DisplayTouchPoint {
    double u = 0, v = 0, distance = 0;
};
[[nodiscard]] std::optional<DisplayTouchPoint> display_ray_uv(const double origin[3], const double direction[3],
                                                              const double top_left[3], const double top_right[3],
                                                              const double bottom_left[3]);

} // namespace rg

