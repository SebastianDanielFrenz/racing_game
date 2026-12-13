// godot_ext/src/register_types.cpp — GDExtension entry point. See
// game/rg_godot.gdextension's entry_symbol for how Godot finds
// rg_godot_library_init below (mirrors physics_sim's own
// adapters/godot/src/register_types.cpp).

#include "register_types.h"

#include "rg/crt_guard.h"
#include "rg_assists.h"
#include "rg_driver_actions.h"
#include "rg_cockpit.h"
#include "rg_camera_math.h"
#include "rg_camera_motion.h"
#include "rg_vehicle_display.h"
#include "rg_radio.h"
#include "rg_opus_decoder.h"
#include "rg_loudness.h"
#include "rg_fpv_sound.h"
#include "rg_walker_animation.h"
#include "rg_electric_motor_sound.h"
#include "rg_tyre_sound.h"
#include "rg_wind_noise.h"
#include "rg_controls.h"
#include "rg_garage.h"
#include "rg_address_search.h"
#include "rg_ui_theme.h"
#include "rg_navigation.h"
#include "rg_render_focus.h"
#include "rg_ring_streamer.h"
#include "rg_shell.h"
#include "rg_mark_tail.h"
#include "rg_sky.h"
#include "rg_simulation.h"
#include "rg_steering_assist.h"
#include "rg_terrain_view.h"
#include "rg_field_crop_view.h"
#include "spatial_audio.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/godot.hpp>

using namespace godot;

void initialize_rg_godot_module(ModuleInitializationLevel p_level) {
    if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) return;
    // A debug-CRT assertion must never open a modal dialog in a headless or test run (--garage-test, CI): in a debug
    // build always, in a release build whenever Godot runs with --headless. Reports go to stderr with a stack trace.
#ifdef _DEBUG
    rg::install_crt_guard();
#else
    for (const String& arg : OS::get_singleton()->get_cmdline_args()) {
        if (arg == "--headless") {
            rg::install_crt_guard();
            break;
        }
    }
#endif
    ClassDB::register_class<rg_godot::RgSimulation>();
    ClassDB::register_class<rg_godot::RgShell>();
    ClassDB::register_class<rg_godot::RgControls>();
    ClassDB::register_class<rg_godot::RgGarage>();
    ClassDB::register_class<rg_godot::RgCameraMath>();
    ClassDB::register_class<rg_godot::RgCameraMotion>();
    ClassDB::register_class<rg_godot::RgVehicleDisplay>();
    ClassDB::register_class<rg_godot::RgRadio>();
    ClassDB::register_class<rg_godot::RgOpusDecoder>();
    ClassDB::register_class<rg_godot::RgLoudness>();
    ClassDB::register_class<rg_godot::RgTyreSound>();
    ClassDB::register_class<rg_godot::RgWindNoise>();
    ClassDB::register_class<rg_godot::RgFpvSound>();
    ClassDB::register_class<rg_godot::RgWalkerAnimation>();
    ClassDB::register_class<rg_godot::RgElectricMotorSound>();
    ClassDB::register_class<rg_godot::RgAssists>();
    ClassDB::register_class<rg_godot::RgDriverActions>();
    ClassDB::register_class<rg_godot::RgCockpit>();
    ClassDB::register_class<rg_godot::RgTerrainView>();
    ClassDB::register_class<rg_godot::RgFieldCropView>();
    ClassDB::register_class<rg_godot::RgNavigation>();
    ClassDB::register_class<rg_godot::RgRenderFocus>();
    ClassDB::register_class<rg_godot::RgRingStreamer>();
    ClassDB::register_class<rg_godot::RgSteeringAssist>();
    ClassDB::register_class<rg_godot::RgAddressSearch>();
    ClassDB::register_class<rg_godot::RgUiTheme>();
    ClassDB::register_class<rg_godot::RgMarkTail>();
    ClassDB::register_class<rg_godot::RgSky>();
    ClassDB::register_class<ps_godot::PsSpatialAudio>();
}

void uninitialize_rg_godot_module(ModuleInitializationLevel p_level) {
    if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) return;
}

extern "C" {
GDExtensionBool GDE_EXPORT rg_godot_library_init(GDExtensionInterfaceGetProcAddress p_get_proc_address,
                                                  GDExtensionClassLibraryPtr p_library,
                                                  GDExtensionInitialization* r_initialization) {
    godot::GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);

    init_obj.register_initializer(initialize_rg_godot_module);
    init_obj.register_terminator(uninitialize_rg_godot_module);
    init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);

    return init_obj.init();
}
}
