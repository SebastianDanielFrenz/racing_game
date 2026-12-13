// godot_ext/src/rg_vehicle_display.cpp - see rg_vehicle_display.h. Conversion only.
#include "rg_vehicle_display.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/rect2.hpp>
#include <godot_cpp/variant/variant.hpp>

#include <algorithm>

namespace rg_godot {
namespace {

std::string str(const godot::String& s) { return std::string(s.utf8().get_data()); }
godot::String gstr(std::string_view s) { return godot::String::utf8(s.data(), static_cast<int64_t>(s.size())); }
godot::Rect2 rect(const rg::DisplayRect& r) {
    return godot::Rect2(static_cast<float>(r.x), static_cast<float>(r.y), static_cast<float>(r.w),
                        static_cast<float>(r.h));
}
const char* row_kind(rg::DisplayRowKind k) {
    switch (k) {
    case rg::DisplayRowKind::Section: return "section";
    case rg::DisplayRowKind::Notice: return "notice";
    case rg::DisplayRowKind::Empty: return "empty";
    case rg::DisplayRowKind::Value: break;
    }
    return "value";
}

} // namespace

godot::String RgVehicleDisplay::load(const godot::String& path) {
    std::string error;
    std::optional<rg::VehicleDisplayConfig> config = rg::load_vehicle_display(str(path), &error);
    config_ = rg::VehicleDisplayConfig{};
    models_.clear();
    if (!config) return gstr(error);
    config_ = std::move(*config);
    for (const rg::DisplayDef& d : config_.displays)
        if (d.content == rg::DisplayContent::Pages) models_.emplace(d.id, rg::DisplayModel(d));
    return godot::String();
}

godot::Array RgVehicleDisplay::get_displays() const {
    godot::Array out;
    for (const rg::DisplayDef& d : config_.displays) {
        godot::Dictionary e;
        e["id"] = gstr(d.id);
        e["node"] = gstr(d.node);
        e["content"] = d.content == rg::DisplayContent::Cluster ? "cluster" : "pages";
        e["width_px"] = d.width_px;
        e["height_px"] = d.height_px;
        e["touch"] = d.touch;
        out.push_back(e);
    }
    return out;
}

void RgVehicleDisplay::set_values(const godot::String& group, const godot::Dictionary& values) {
    const std::string prefix = str(group) + ".";
    const godot::Array keys = values.keys();
    for (int64_t i = 0; i < keys.size(); ++i) {
        const godot::Variant key = keys[i];
        const godot::Variant value = values[key];
        const std::string id = prefix + str(godot::String(key));
        switch (value.get_type()) {
        case godot::Variant::BOOL: values_.set(id, static_cast<bool>(value) ? 1.0 : 0.0); break;
        case godot::Variant::INT: values_.set(id, static_cast<double>(static_cast<int64_t>(value))); break;
        case godot::Variant::FLOAT: values_.set(id, static_cast<double>(value)); break;
        case godot::Variant::STRING:
        case godot::Variant::STRING_NAME: values_.set_text(id, str(godot::String(value))); break;
        default: break;
        }
    }
}

void RgVehicleDisplay::clear_values() { values_ = rg::DisplayValues{}; }

void RgVehicleDisplay::set_notices(const godot::Array& notices) {
    notices_.clear();
    for (int64_t i = 0; i < notices.size(); ++i) {
        const godot::Dictionary d = notices[i];
        rg::DisplayNotice n;
        n.id = str(godot::String(d.get("id", "")));
        n.label = str(godot::String(d.get("label", "")));
        n.text = str(godot::String(d.get("text", "")));
        n.severity = static_cast<rg::DisplaySeverity>(std::clamp<int64_t>(static_cast<int64_t>(d.get("severity", 0)), 0, 3));
        n.fraction = static_cast<double>(d.get("fraction", -1.0));
        notices_.push_back(std::move(n));
    }
}

void RgVehicleDisplay::set_damage(const godot::Dictionary& damage_state) {
    std::vector<rg::DamagePartView> parts;
    if (static_cast<bool>(damage_state.get("present", false)) && static_cast<bool>(damage_state.get("enabled", true))) {
        const godot::Array list = damage_state.get("parts", godot::Array());
        for (int64_t i = 0; i < list.size(); ++i) {
            const godot::Dictionary d = list[i];
            rg::DamagePartView p;
            p.id = str(godot::String(d.get("id", "")));
            p.label = str(godot::String(d.get("label", "")));
            p.health = static_cast<double>(d.get("health", 1.0));
            p.damaged = static_cast<bool>(d.get("damaged", false));
            p.seized = static_cast<bool>(d.get("seized", false));
            parts.push_back(std::move(p));
        }
    }
    notices_ = rg::damage_notices(parts);
}

rg::DisplayModel* RgVehicleDisplay::model(const godot::String& display_id) {
    const auto it = models_.find(str(display_id));
    return it == models_.end() ? nullptr : &it->second;
}

bool RgVehicleDisplay::input(const godot::String& display_id, const godot::String& action_id) {
    rg::DisplayModel* m = model(display_id);
    const std::optional<rg::DisplayInput> in = rg::display_input_from_action(str(action_id));
    return m != nullptr && in.has_value() && m->input(*in);
}

bool RgVehicleDisplay::touch(const godot::String& display_id, double u, double v) {
    rg::DisplayModel* m = model(display_id);
    return m != nullptr && m->touch(u, v);
}

bool RgVehicleDisplay::set_page(const godot::String& display_id, const godot::String& page_id) {
    rg::DisplayModel* m = model(display_id);
    return m != nullptr && m->set_page(str(page_id));
}

godot::Dictionary RgVehicleDisplay::update(const godot::String& display_id) {
    godot::Dictionary out;
    rg::DisplayModel* m = model(display_id);
    if (m == nullptr) return out;
    const rg::DisplayView& view = m->update(values_, notices_);
    out["display_id"] = gstr(view.display_id);
    out["page_id"] = gstr(view.page_id);
    out["page_title"] = gstr(view.page_title);
    out["kind"] = gstr(rg::display_page_kind_name(view.kind));
    godot::Array tabs;
    for (const rg::DisplayTabView& t : view.tabs) {
        godot::Dictionary e;
        e["id"] = gstr(t.id);
        e["title"] = gstr(t.title);
        e["active"] = t.active;
        e["badge"] = gstr(rg::display_severity_name(t.badge));
        e["rect"] = rect(t.rect);
        tabs.push_back(e);
    }
    out["tabs"] = tabs;
    godot::Array rows;
    for (const rg::DisplayRowView& r : view.rows) {
        godot::Dictionary e;
        e["kind"] = row_kind(r.kind);
        e["label"] = gstr(r.label);
        e["text"] = gstr(r.text);
        e["unit"] = gstr(r.unit);
        e["bar"] = r.bar;
        e["severity"] = gstr(rg::display_severity_name(r.severity));
        e["rect"] = rect(r.rect);
        rows.push_back(e);
    }
    out["rows"] = rows;
    out["first_row"] = view.first_row;
    out["total_rows"] = view.total_rows;
    out["can_scroll_up"] = view.can_scroll_up;
    out["can_scroll_down"] = view.can_scroll_down;
    out["scroll_up"] = rect(view.scroll_up);
    out["scroll_down"] = rect(view.scroll_down);
    out["revision"] = static_cast<int64_t>(m->revision());
    return out;
}

std::int64_t RgVehicleDisplay::revision(const godot::String& display_id) const {
    const auto it = models_.find(str(display_id));
    return it == models_.end() ? -1 : static_cast<std::int64_t>(it->second.revision());
}

godot::Vector3 RgVehicleDisplay::ray_uv(const godot::Vector3& origin, const godot::Vector3& direction,
                                        const godot::Vector3& top_left, const godot::Vector3& top_right,
                                        const godot::Vector3& bottom_left) {
    const auto arr = [](const godot::Vector3& v, double out[3]) {
        out[0] = v.x;
        out[1] = v.y;
        out[2] = v.z;
    };
    double o[3], d[3], tl[3], tr[3], bl[3];
    arr(origin, o);
    arr(direction, d);
    arr(top_left, tl);
    arr(top_right, tr);
    arr(bottom_left, bl);
    const std::optional<rg::DisplayTouchPoint> hit = rg::display_ray_uv(o, d, tl, tr, bl);
    if (!hit) return godot::Vector3(-1.0f, -1.0f, -1.0f);
    return godot::Vector3(static_cast<float>(hit->u), static_cast<float>(hit->v), static_cast<float>(hit->distance));
}

godot::PackedStringArray RgVehicleDisplay::input_actions() {
    godot::PackedStringArray out;
    for (const rg::DisplayInput in : {rg::DisplayInput::NextPage, rg::DisplayInput::PreviousPage,
                                      rg::DisplayInput::Select, rg::DisplayInput::Back})
        out.push_back(gstr(rg::display_input_action(in)));
    return out;
}

void RgVehicleDisplay::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    ClassDB::bind_method(D_METHOD("load", "path"), &RgVehicleDisplay::load);
    ClassDB::bind_method(D_METHOD("get_displays"), &RgVehicleDisplay::get_displays);
    ClassDB::bind_method(D_METHOD("set_values", "group", "values"), &RgVehicleDisplay::set_values);
    ClassDB::bind_method(D_METHOD("clear_values"), &RgVehicleDisplay::clear_values);
    ClassDB::bind_method(D_METHOD("set_notices", "notices"), &RgVehicleDisplay::set_notices);
    ClassDB::bind_method(D_METHOD("set_damage", "damage_state"), &RgVehicleDisplay::set_damage);
    ClassDB::bind_method(D_METHOD("input", "display_id", "action_id"), &RgVehicleDisplay::input);
    ClassDB::bind_method(D_METHOD("touch", "display_id", "u", "v"), &RgVehicleDisplay::touch);
    ClassDB::bind_method(D_METHOD("set_page", "display_id", "page_id"), &RgVehicleDisplay::set_page);
    ClassDB::bind_method(D_METHOD("update", "display_id"), &RgVehicleDisplay::update);
    ClassDB::bind_method(D_METHOD("revision", "display_id"), &RgVehicleDisplay::revision);
    ClassDB::bind_static_method("RgVehicleDisplay",
                                D_METHOD("ray_uv", "origin", "direction", "top_left", "top_right", "bottom_left"),
                                &RgVehicleDisplay::ray_uv);
    ClassDB::bind_static_method("RgVehicleDisplay", D_METHOD("input_actions"), &RgVehicleDisplay::input_actions);
}

} // namespace rg_godot
