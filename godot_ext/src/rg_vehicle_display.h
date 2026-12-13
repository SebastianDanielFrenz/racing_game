// godot_ext/src/rg_vehicle_display.h - RgVehicleDisplay: thin Godot binding of rg/vehicle_display.h (the screens in
// a vehicle's cabin). Conversion only: the page model, the layout and the touch test are rg_core's.
#pragma once

#include "rg/vehicle_display.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <map>
#include <string>
#include <vector>

namespace rg_godot {

class RgVehicleDisplay : public godot::RefCounted {
    GDCLASS(RgVehicleDisplay, godot::RefCounted)

public:
    // Loads a display file (data/displays/<model stem>.json). "" on success, else the loader's sentence.
    godot::String load(const godot::String& path);
    // [{id, node, content ("pages" | "cluster"), width_px, height_px, touch}]
    [[nodiscard]] godot::Array get_displays() const;
    // Live values: every number / bool of `values` becomes "<group>.<key>", every string a text of the same id.
    void set_values(const godot::String& group, const godot::Dictionary& values);
    void clear_values();
    // Maintenance notices. set_notices: [{id, label, text, severity (0..3), fraction (< 0 = none)}] from any source
    // (the farm game's service items); set_damage: RgSimulation.get_damage_state() of a car.
    void set_notices(const godot::Array& notices);
    void set_damage(const godot::Dictionary& damage_state);
    // A menu action of the control schema ("display_next", "display_previous", "display_select", "display_back") or a
    // touch at screen fractions; true when the page or scroll position changed.
    bool input(const godot::String& display_id, const godot::String& action_id);
    bool touch(const godot::String& display_id, double u, double v);
    bool set_page(const godot::String& display_id, const godot::String& page_id);
    // What to draw: {display_id, page_id, page_title, kind, tabs [{id, title, active, badge, rect}], rows [{kind,
    // label, text, unit, bar, severity, rect}], first_row, total_rows, can_scroll_up, can_scroll_down, scroll_up,
    // scroll_down}; rects are Rect2 in screen fractions; badge / severity are "normal" "advice" "warning" "critical".
    godot::Dictionary update(const godot::String& display_id);
    [[nodiscard]] std::int64_t revision(const godot::String& display_id) const;
    // Where a ray meets a screen given by three corners (any one frame): Vector3(u, v, distance), or (-1, -1, -1).
    [[nodiscard]] static godot::Vector3 ray_uv(const godot::Vector3& origin, const godot::Vector3& direction,
                                               const godot::Vector3& top_left, const godot::Vector3& top_right,
                                               const godot::Vector3& bottom_left);
    // The control-schema action ids that drive a display, in order next, previous, select, back.
    [[nodiscard]] static godot::PackedStringArray input_actions();

protected:
    static void _bind_methods();

private:
    rg::DisplayModel* model(const godot::String& display_id);
    rg::VehicleDisplayConfig config_;
    std::map<std::string, rg::DisplayModel> models_;
    rg::DisplayValues values_;
    std::vector<rg::DisplayNotice> notices_;
};

} // namespace rg_godot
