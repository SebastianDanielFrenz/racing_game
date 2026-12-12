#pragma once
#include "rg/driver_actions.h"
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/string.hpp>

namespace rg_godot {
class RgDriverActions : public godot::RefCounted {
    GDCLASS(RgDriverActions, godot::RefCounted)
public:
    enum Kind { PRESS, RELEASE, SET, HOLD };
    enum Source { KEYBOARD, PAD, HUD, COCKPIT_MOUSE, VR_POKE, VR_GRAB, VR_RAY, SCRIPT };
    bool submit(const godot::String& id, int kind, double value, int source);
    godot::Array apply(const godot::Dictionary& snapshot, const godot::Dictionary& channels, bool driving_enabled);
    void discard_pending();
    void configure_cabin(const godot::Dictionary& values);
    void set_hold_requirement(const godot::String& id, double seconds);
    godot::Array advance(const godot::Dictionary& snapshot, const godot::Dictionary& channels, bool enabled, double dt);
    void configure_auto_shift(bool enabled);
    bool get_auto_shift() const;
    // Headlamp switch position "auto" | "on" | "off" (rg::LightMode); an unknown name is ignored.
    void set_light_mode(const godot::String& mode);
    godot::String get_light_mode() const;
    static godot::Dictionary state(const godot::String& id, const godot::Dictionary& snapshot, const godot::Dictionary& channels);
    static godot::Dictionary selector_shift(const godot::Dictionary& snapshot, int up, int down);
protected:
    static void _bind_methods();
private:
    rg::DriverActions actions_;
};
}
namespace rg_godot {
// The one Dictionary -> DriverSnapshot conversion (shared with RgCockpit).
rg::DriverSnapshot driver_snapshot_from(const godot::Dictionary& snapshot);
}
VARIANT_ENUM_CAST(rg_godot::RgDriverActions::Kind)
VARIANT_ENUM_CAST(rg_godot::RgDriverActions::Source)
