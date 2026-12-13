// vehicle_display.cpp - rg/vehicle_display.h: the display file loader and the page model.
#include "rg/vehicle_display.h"

#include "json_util.h"
#include "rg/number_format.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <set>

namespace rg {
namespace {

using detail::json;

constexpr std::array<std::string_view, 4> kInputActions{"display_next", "display_previous", "display_select",
                                                        "display_back"};

bool fail(std::string* error, const std::string& message) {
    if (error != nullptr) *error = message;
    return false;
}

// Every key of `o` must be in `allowed`.
bool only_keys(const json& o, std::initializer_list<const char*> allowed, const std::string& where,
               std::string* error) {
    for (auto it = o.begin(); it != o.end(); ++it) {
        bool known = false;
        for (const char* a : allowed) known = known || it.key() == a;
        if (!known) return fail(error, where + ": unknown key \"" + it.key() + "\"");
    }
    return true;
}

bool need_string(const json& o, const char* key, std::string& out, const std::string& where, std::string* error) {
    if (!detail::get_string(o, key, out) || out.empty())
        return fail(error, where + ": \"" + key + "\" must be a non-empty string");
    return true;
}

bool optional_string(const json& o, const char* key, std::string& out, const std::string& where,
                     std::string* error) {
    if (!o.contains(key)) return true;
    return need_string(o, key, out, where, error);
}

bool optional_number(const json& o, const char* key, std::optional<double>& out, const std::string& where,
                     std::string* error) {
    if (!o.contains(key)) return true;
    double v = 0.0;
    if (!detail::get_number(o, key, v) || !std::isfinite(v))
        return fail(error, where + ": \"" + key + "\" must be a number");
    out = v;
    return true;
}

bool parse_row(const json& j, DisplayRowDef& row, const std::string& where_in, std::string* error) {
    if (!j.is_object()) return fail(error, where_in + ": a row must be an object");
    std::string where = where_in;
    if (!need_string(j, "label", row.label, where, error)) return false;
    where = where_in + " \"" + row.label + "\"";
    if (!only_keys(j, {"label", "value", "text", "unit", "when", "scale", "offset", "decimals", "bar", "warn_above",
                       "critical_above", "warn_below", "critical_below"},
                   where, error))
        return false;
    if (j.contains("value") == j.contains("text"))
        return fail(error, where + ": needs exactly one of \"value\" and \"text\"");
    if (!optional_string(j, "value", row.value, where, error) || !optional_string(j, "text", row.text, where, error) ||
        !optional_string(j, "unit", row.unit, where, error) || !optional_string(j, "when", row.when, where, error))
        return false;
    const bool numeric = !row.value.empty();
    for (const char* key : {"scale", "offset", "decimals", "bar", "warn_above", "critical_above", "warn_below",
                            "critical_below", "unit"}) {
        if (!numeric && j.contains(key)) return fail(error, where + ": \"" + key + "\" needs a \"value\" row");
    }
    std::optional<double> scale, offset, decimals;
    if (!optional_number(j, "scale", scale, where, error) || !optional_number(j, "offset", offset, where, error) ||
        !optional_number(j, "decimals", decimals, where, error) ||
        !optional_number(j, "warn_above", row.warn_above, where, error) ||
        !optional_number(j, "critical_above", row.critical_above, where, error) ||
        !optional_number(j, "warn_below", row.warn_below, where, error) ||
        !optional_number(j, "critical_below", row.critical_below, where, error))
        return false;
    if (scale) row.scale = *scale;
    if (offset) row.offset = *offset;
    if (row.scale == 0.0) return fail(error, where + ": \"scale\" must not be 0");
    if (decimals) {
        if (*decimals < 0.0 || *decimals > 8.0 || *decimals != std::floor(*decimals))
            return fail(error, where + ": \"decimals\" must be a whole number from 0 to 8");
        row.decimals = static_cast<int>(*decimals);
    }
    if (j.contains("bar")) {
        const json& b = j["bar"];
        if (!b.is_array() || b.size() != 2 || !b[0].is_number() || !b[1].is_number() ||
            !(b[0].get<double>() < b[1].get<double>()))
            return fail(error, where + ": \"bar\" must be [min, max] with min < max");
        row.has_bar = true;
        row.bar_min = b[0].get<double>();
        row.bar_max = b[1].get<double>();
    }
    return true;
}

bool parse_page(const json& j, DisplayPageDef& page, const std::string& where_in, std::string* error) {
    if (!j.is_object()) return fail(error, where_in + ": a page must be an object");
    std::string where = where_in;
    if (!need_string(j, "id", page.id, where, error)) return false;
    where = where_in + " page \"" + page.id + "\"";
    std::string kind;
    if (!need_string(j, "title", page.title, where, error) || !need_string(j, "kind", kind, where, error))
        return false;
    if (kind == "stats") {
        page.kind = DisplayPageKind::Stats;
        if (!only_keys(j, {"id", "title", "kind", "sections"}, where, error)) return false;
        const auto it = j.find("sections");
        if (it == j.end() || !it->is_array() || it->empty())
            return fail(error, where + ": \"sections\" must be a non-empty array");
        for (const json& js : *it) {
            if (!js.is_object()) return fail(error, where + ": a section must be an object");
            DisplaySectionDef section;
            if (!only_keys(js, {"title", "when", "rows"}, where + " section", error) ||
                !optional_string(js, "title", section.title, where + " section", error))
                return false;
            const std::string swhere = where + " section \"" + section.title + "\"";
            if (!optional_string(js, "when", section.when, swhere, error)) return false;
            const auto rows = js.find("rows");
            if (rows == js.end() || !rows->is_array() || rows->empty())
                return fail(error, swhere + ": \"rows\" must be a non-empty array");
            for (const json& jr : *rows) {
                DisplayRowDef row;
                if (!parse_row(jr, row, swhere + " row", error)) return false;
                section.rows.push_back(std::move(row));
            }
            page.sections.push_back(std::move(section));
        }
    } else if (kind == "maintenance") {
        page.kind = DisplayPageKind::Maintenance;
        if (!only_keys(j, {"id", "title", "kind", "empty_text"}, where, error) ||
            !need_string(j, "empty_text", page.empty_text, where, error))
            return false;
    } else {
        return fail(error, where + ": unknown kind \"" + kind + "\" (stats, maintenance)");
    }
    return true;
}

bool parse_display(const json& j, DisplayDef& d, std::string* error) {
    if (!j.is_object()) return fail(error, "a display must be an object");
    std::string where = "display";
    if (!need_string(j, "id", d.id, where, error)) return false;
    where = "display \"" + d.id + "\"";
    std::string content;
    if (!need_string(j, "node", d.node, where, error) || !need_string(j, "content", content, where, error))
        return false;
    const auto size = j.find("size_px");
    if (size == j.end() || !size->is_array() || size->size() != 2 || !(*size)[0].is_number_integer() ||
        !(*size)[1].is_number_integer())
        return fail(error, where + ": \"size_px\" must be [width, height] in whole pixels");
    d.width_px = (*size)[0].get<int>();
    d.height_px = (*size)[1].get<int>();
    if (d.width_px < 64 || d.height_px < 64 || d.width_px > 4096 || d.height_px > 4096)
        return fail(error, where + ": \"size_px\" must be 64 to 4096 pixels each way");
    if (content == "cluster") {
        d.content = DisplayContent::Cluster;
        return only_keys(j, {"id", "node", "content", "size_px"}, where, error);
    }
    if (content != "pages") return fail(error, where + ": unknown content \"" + content + "\" (pages, cluster)");
    d.content = DisplayContent::Pages;
    if (!only_keys(j, {"id", "node", "content", "size_px", "touch", "layout", "start_page", "pages"}, where, error))
        return false;
    if (!detail::get_bool(j, "touch", d.touch)) return fail(error, where + ": \"touch\" must be true or false");
    const auto layout = j.find("layout");
    if (layout == j.end() || !layout->is_object()) return fail(error, where + ": \"layout\" must be an object");
    if (!only_keys(*layout, {"menu_height", "rows", "scroll_width"}, where + " layout", error)) return false;
    double rows = 0.0;
    if (!detail::get_number(*layout, "menu_height", d.layout.menu_height) ||
        !detail::get_number(*layout, "rows", rows) ||
        !detail::get_number(*layout, "scroll_width", d.layout.scroll_width))
        return fail(error, where + " layout: needs the numbers \"menu_height\", \"rows\" and \"scroll_width\"");
    if (!(d.layout.menu_height >= 0.05 && d.layout.menu_height <= 0.5))
        return fail(error, where + " layout: \"menu_height\" must be 0.05 to 0.5 of the screen height");
    if (rows < 1.0 || rows > 40.0 || rows != std::floor(rows))
        return fail(error, where + " layout: \"rows\" must be a whole number from 1 to 40");
    d.layout.rows = static_cast<int>(rows);
    if (!(d.layout.scroll_width >= 0.02 && d.layout.scroll_width <= 0.3))
        return fail(error, where + " layout: \"scroll_width\" must be 0.02 to 0.3 of the screen width");
    const auto pages = j.find("pages");
    if (pages == j.end() || !pages->is_array() || pages->empty())
        return fail(error, where + ": \"pages\" must be a non-empty array");
    std::set<std::string> ids;
    for (const json& jp : *pages) {
        DisplayPageDef page;
        if (!parse_page(jp, page, where, error)) return false;
        if (!ids.insert(page.id).second) return fail(error, where + ": page id \"" + page.id + "\" is used twice");
        d.pages.push_back(std::move(page));
    }
    if (!need_string(j, "start_page", d.start_page, where, error)) return false;
    if (ids.count(d.start_page) == 0)
        return fail(error, where + ": start_page \"" + d.start_page + "\" is not one of its pages");
    return true;
}

bool truthy(const DisplayValues& values, const std::string& when) {
    if (when.empty()) return true;
    const std::optional<double> v = values.number(when);
    return v.has_value() && *v != 0.0;
}

DisplayRowView value_row(const DisplayRowDef& def, const DisplayValues& values) {
    DisplayRowView row;
    row.kind = DisplayRowKind::Value;
    row.label = def.label;
    if (!def.text.empty()) {
        const std::string* text = values.text(def.text);
        row.text = (text != nullptr && !text->empty()) ? *text : "-";
        return row;
    }
    const std::optional<double> raw = values.number(def.value);
    if (!raw || !std::isfinite(*raw)) {
        row.text = "-";
        return row;
    }
    const double shown = *raw * def.scale + def.offset;
    row.text = format_number(shown, def.decimals);
    row.unit = def.unit;
    if (def.has_bar) row.bar = std::clamp((shown - def.bar_min) / (def.bar_max - def.bar_min), 0.0, 1.0);
    if ((def.critical_above && shown >= *def.critical_above) || (def.critical_below && shown <= *def.critical_below))
        row.severity = DisplaySeverity::Critical;
    else if ((def.warn_above && shown >= *def.warn_above) || (def.warn_below && shown <= *def.warn_below))
        row.severity = DisplaySeverity::Warning;
    return row;
}

std::vector<DisplayRowView> page_rows(const DisplayPageDef& page, const DisplayValues& values,
                                      const std::vector<DisplayNotice>& notices) {
    std::vector<DisplayRowView> rows;
    if (page.kind == DisplayPageKind::Stats) {
        for (const DisplaySectionDef& section : page.sections) {
            if (!truthy(values, section.when)) continue;
            std::vector<DisplayRowView> shown;
            for (const DisplayRowDef& def : section.rows)
                if (truthy(values, def.when)) shown.push_back(value_row(def, values));
            if (shown.empty()) continue;
            if (!section.title.empty()) {
                DisplayRowView header;
                header.kind = DisplayRowKind::Section;
                header.label = section.title;
                rows.push_back(std::move(header));
            }
            for (DisplayRowView& r : shown) rows.push_back(std::move(r));
        }
        return rows;
    }
    std::vector<const DisplayNotice*> sorted;
    for (const DisplayNotice& n : notices) sorted.push_back(&n);
    std::stable_sort(sorted.begin(), sorted.end(), [](const DisplayNotice* a, const DisplayNotice* b) {
        return static_cast<int>(a->severity) > static_cast<int>(b->severity);
    });
    for (const DisplayNotice* n : sorted) {
        DisplayRowView row;
        row.kind = DisplayRowKind::Notice;
        row.label = n->label;
        row.text = n->text;
        row.severity = n->severity;
        row.bar = n->fraction < 0.0 ? -1.0 : std::clamp(n->fraction, 0.0, 1.0);
        rows.push_back(std::move(row));
    }
    if (rows.empty()) {
        DisplayRowView row;
        row.kind = DisplayRowKind::Empty;
        row.label = page.empty_text;
        rows.push_back(std::move(row));
    }
    return rows;
}

} // namespace

std::string_view display_severity_name(DisplaySeverity s) {
    switch (s) {
    case DisplaySeverity::Advice: return "advice";
    case DisplaySeverity::Warning: return "warning";
    case DisplaySeverity::Critical: return "critical";
    case DisplaySeverity::Normal: break;
    }
    return "normal";
}

std::string_view display_page_kind_name(DisplayPageKind k) {
    return k == DisplayPageKind::Maintenance ? "maintenance" : "stats";
}

std::string_view display_input_action(DisplayInput in) { return kInputActions[static_cast<std::size_t>(in)]; }

std::optional<DisplayInput> display_input_from_action(std::string_view action_id) {
    for (std::size_t i = 0; i < kInputActions.size(); ++i)
        if (kInputActions[i] == action_id) return static_cast<DisplayInput>(i);
    return std::nullopt;
}

const DisplayDef* VehicleDisplayConfig::find(std::string_view id) const {
    for (const DisplayDef& d : displays)
        if (d.id == id) return &d;
    return nullptr;
}

std::optional<VehicleDisplayConfig> parse_vehicle_display(std::string_view json_text, std::string* error) {
    const std::optional<json> root = detail::parse_json(std::string(json_text));
    if (!root || !root->is_object()) {
        fail(error, "not a JSON object");
        return std::nullopt;
    }
    std::string format;
    if (!detail::get_string(*root, "format", format) || format != "rg.vehicle_display/1") {
        fail(error, "\"format\" must be \"rg.vehicle_display/1\"");
        return std::nullopt;
    }
    if (!only_keys(*root, {"format", "source", "displays"}, "display file", error)) return std::nullopt;
    const auto displays = root->find("displays");
    if (displays == root->end() || !displays->is_array() || displays->empty()) {
        fail(error, "\"displays\" must be a non-empty array");
        return std::nullopt;
    }
    VehicleDisplayConfig config;
    std::set<std::string> ids, nodes;
    for (const json& jd : *displays) {
        DisplayDef d;
        if (!parse_display(jd, d, error)) return std::nullopt;
        if (!ids.insert(d.id).second) {
            fail(error, "display id \"" + d.id + "\" is used twice");
            return std::nullopt;
        }
        if (!nodes.insert(d.node).second) {
            fail(error, "node \"" + d.node + "\" carries two displays");
            return std::nullopt;
        }
        config.displays.push_back(std::move(d));
    }
    return config;
}

std::optional<VehicleDisplayConfig> load_vehicle_display(const std::string& path, std::string* error) {
    const std::optional<std::string> text = detail::read_text_file(path);
    if (!text) {
        fail(error, "cannot read " + path);
        return std::nullopt;
    }
    std::string inner;
    std::optional<VehicleDisplayConfig> config = parse_vehicle_display(*text, &inner);
    if (!config) fail(error, path + ": " + inner);
    return config;
}

std::optional<double> DisplayValues::number(std::string_view id) const {
    const auto it = numbers.find(id);
    if (it == numbers.end()) return std::nullopt;
    return it->second;
}

const std::string* DisplayValues::text(std::string_view id) const {
    const auto it = texts.find(id);
    return it == texts.end() ? nullptr : &it->second;
}

std::vector<DisplayNotice> damage_notices(const std::vector<DamagePartView>& parts, double warning_health) {
    std::vector<DisplayNotice> out;
    for (const DamagePartView& p : parts) {
        DisplayNotice n;
        n.id = p.id;
        n.label = p.label.empty() ? p.id : p.label;
        const double health = std::clamp(p.health, 0.0, 1.0);
        n.fraction = health;
        n.text = format_number(std::floor(health * 100.0 + 1e-9), 0) + " %";
        if (p.seized) {
            n.severity = DisplaySeverity::Critical;
            n.text = "Seized";
        } else if (p.damaged) {
            n.severity = health < warning_health ? DisplaySeverity::Warning : DisplaySeverity::Advice;
        }
        out.push_back(std::move(n));
    }
    return out;
}

DisplayModel::DisplayModel(DisplayDef def) : def_(std::move(def)) {
    for (std::size_t i = 0; i < def_.pages.size(); ++i)
        if (def_.pages[i].id == def_.start_page) start_ = static_cast<int>(i);
    page_ = start_;
}

const std::string& DisplayModel::page_id() const {
    static const std::string none;
    return def_.pages.empty() ? none : def_.pages[static_cast<std::size_t>(page_)].id;
}

bool DisplayModel::set_page(std::string_view id) {
    for (std::size_t i = 0; i < def_.pages.size(); ++i) {
        if (def_.pages[i].id != id) continue;
        if (static_cast<int>(i) == page_) return false;
        page_ = static_cast<int>(i);
        first_ = 0;
        ++revision_;
        return true;
    }
    return false;
}

bool DisplayModel::scroll_to(int first) {
    const int max_first = std::max(0, view_.total_rows - def_.layout.rows);
    first = std::clamp(first, 0, max_first);
    if (first == first_) return false;
    first_ = first;
    ++revision_;
    return true;
}

bool DisplayModel::input(DisplayInput in) {
    const int n = static_cast<int>(def_.pages.size());
    if (n == 0) return false;
    switch (in) {
    case DisplayInput::NextPage:
    case DisplayInput::PreviousPage: {
        if (n == 1) return false;
        const int step = in == DisplayInput::NextPage ? 1 : n - 1;
        return set_page(def_.pages[static_cast<std::size_t>((page_ + step) % n)].id);
    }
    case DisplayInput::Select: {
        const int max_first = std::max(0, view_.total_rows - def_.layout.rows);
        if (max_first == 0) return false;
        return scroll_to(first_ >= max_first ? 0 : first_ + def_.layout.rows);
    }
    case DisplayInput::Back:
        if (first_ > 0) return scroll_to(0);
        return set_page(def_.start_page);
    }
    return false;
}

bool DisplayModel::touch(double u, double v) {
    if (!def_.touch) return false;
    for (const DisplayTabView& tab : view_.tabs)
        if (tab.rect.contains(u, v)) return set_page(tab.id);
    const int step = std::max(1, def_.layout.rows / 2);
    if (view_.can_scroll_up && view_.scroll_up.contains(u, v)) return scroll_to(first_ - step);
    if (view_.can_scroll_down && view_.scroll_down.contains(u, v)) return scroll_to(first_ + step);
    return false;
}

const DisplayView& DisplayModel::update(const DisplayValues& values, const std::vector<DisplayNotice>& notices) {
    DisplayView view;
    view.display_id = def_.id;
    if (def_.pages.empty()) {
        view_ = std::move(view);
        return view_;
    }
    const DisplayPageDef& page = def_.pages[static_cast<std::size_t>(page_)];
    view.page_id = page.id;
    view.page_title = page.title;
    view.kind = page.kind;

    DisplaySeverity worst = DisplaySeverity::Normal;
    for (const DisplayNotice& n : notices)
        if (static_cast<int>(n.severity) > static_cast<int>(worst)) worst = n.severity;
    const double menu = def_.layout.menu_height;
    const double tab_w = 1.0 / static_cast<double>(def_.pages.size());
    for (std::size_t i = 0; i < def_.pages.size(); ++i) {
        DisplayTabView tab;
        tab.id = def_.pages[i].id;
        tab.title = def_.pages[i].title;
        tab.active = static_cast<int>(i) == page_;
        if (def_.pages[i].kind == DisplayPageKind::Maintenance) tab.badge = worst;
        tab.rect = DisplayRect{tab_w * static_cast<double>(i), 0.0, tab_w, menu};
        view.tabs.push_back(std::move(tab));
    }

    std::vector<DisplayRowView> rows = page_rows(page, values, notices);
    const int slots = def_.layout.rows;
    view.total_rows = static_cast<int>(rows.size());
    const int max_first = std::max(0, view.total_rows - slots);
    if (first_ > max_first) { // the page shrank (a kit was removed, a fault cleared)
        first_ = max_first;
        ++revision_;
    }
    view.first_row = first_;
    const bool overflow = max_first > 0;
    view.can_scroll_up = first_ > 0;
    view.can_scroll_down = first_ < max_first;
    const double row_h = (1.0 - menu) / static_cast<double>(slots);
    const double row_w = overflow ? 1.0 - def_.layout.scroll_width : 1.0;
    if (overflow) {
        const double half = (1.0 - menu) * 0.5;
        view.scroll_up = DisplayRect{row_w, menu, def_.layout.scroll_width, half};
        view.scroll_down = DisplayRect{row_w, menu + half, def_.layout.scroll_width, half};
    }
    for (int i = 0; i < slots && first_ + i < view.total_rows; ++i) {
        DisplayRowView row = std::move(rows[static_cast<std::size_t>(first_ + i)]);
        row.rect = DisplayRect{0.0, menu + row_h * static_cast<double>(i), row_w, row_h};
        view.rows.push_back(std::move(row));
    }
    view_ = std::move(view);
    return view_;
}

std::optional<DisplayTouchPoint> display_ray_uv(const double origin[3], const double direction[3],
                                                const double top_left[3], const double top_right[3],
                                                const double bottom_left[3]) {
    double eu[3], ev[3], n[3], rel[3];
    for (int i = 0; i < 3; ++i) {
        eu[i] = top_right[i] - top_left[i];
        ev[i] = bottom_left[i] - top_left[i];
        rel[i] = top_left[i] - origin[i];
    }
    n[0] = eu[1] * ev[2] - eu[2] * ev[1];
    n[1] = eu[2] * ev[0] - eu[0] * ev[2];
    n[2] = eu[0] * ev[1] - eu[1] * ev[0];
    const auto dot = [](const double a[3], const double b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const double denom = dot(direction, n);
    const double uu = dot(eu, eu), vv = dot(ev, ev);
    if (uu <= 0.0 || vv <= 0.0 || std::abs(denom) < 1e-12 * std::sqrt(dot(direction, direction) * dot(n, n))) return std::nullopt;
    const double t = dot(rel, n) / denom;
    if (!(t > 0.0)) return std::nullopt;
    double p[3];
    for (int i = 0; i < 3; ++i) p[i] = origin[i] + direction[i] * t - top_left[i];
    // The corners need not be exactly square to each other: solve p = u*eu + v*ev in the plane.
    const double uv = dot(eu, ev), pu = dot(p, eu), pv = dot(p, ev);
    const double det = uu * vv - uv * uv;
    if (det <= 0.0) return std::nullopt;
    DisplayTouchPoint out;
    out.u = (pu * vv - pv * uv) / det;
    out.v = (pv * uu - pu * uv) / det;
    out.distance = t;
    if (out.u < 0.0 || out.u > 1.0 || out.v < 0.0 || out.v > 1.0) return std::nullopt;
    return out;
}

} // namespace rg

