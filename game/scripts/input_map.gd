extends Node
const DriverState := preload("res://scripts/driver_state.gd") # preloaded once: this is called several times per frame
const LightExposure := preload("res://scripts/light_exposure.gd")
const MouseGuard := preload("res://scripts/mouse_guard.gd")
# game/scripts/input_map.gd — the input layer (a plain GDScript node, not a
# C++ class like physics_sim's PsInputMap - see this repo's CLAUDE.md). It
# only READS devices; WHAT an input means is the player's configuration, owned
# by rg_core's rg::Controls (PLAN.md R5b, through the RgControls node main.gd
# creates and loads BEFORE this node exists): every frame poll() gathers a raw
# snapshot - the physical keys any binding uses, the mouse buttons, the wheel
# ticks and mouse motion collected by _input, every connected pad's buttons and
# axes - hands it to RgControls.evaluate() and keeps the resulting action
# values behind the getters below, which are the same getters the game had
# before the controls menu (main.gd, the camera rigs, hud and gauge read them
# unchanged). Devices are identified by the engine's joypad slot here and
# mapped to profiles (SDL GUID + ordinal) by rg::Controls; the hot-plug signal
# below tells it who comes and goes.
#
# main.gd forwards the groups the mode framework says are live
# (rg_core's rg::PlayerModeMachine::effective_rules via RgSimulation.
# get_mode_state): the DRIVING group into RgSimulation.set_control, the
# CAMERA group into the active camera rig. A key shared by both groups (W/S,
# E/Q) therefore means one thing at a time. A future XR input map replaces
# this node with the same getters.
#
# Driving group (every device at once, larger magnitude wins - physics_sim's
# input_map.cpp merge convention): steer/throttle/brake/handbrake/clutch,
# shift up/down edge counts, ignition (TOGGLE, starts on), starter (held),
# assist.auto_shift (TOGGLE, starts off for manual cars).
# Camera group: move (x right, y up, z forward, each -1..1), look rate
# (yaw/pitch, -1..1: right stick or arrow keys), mouse look (captured mouse
# delta in pixels; the "mouse_capture" binding - middle button by default -
# toggles cockpit capture, Esc releases), fast. Drone-follow zoom (camera group): mouse wheel
# ticks (consume_zoom_steps) and the zoom bindings held (get_camera_zoom_key).
# Walking group (on foot, R9c): reuses the camera group's move axes and "fast" as
# RUN; adds JUMP and INTERACT edge counts. The get-out key (G by default) is the
# separate "get_out" action: edge count of that action only (the pad has none by
# default: its X is shift-down while driving).
# Global actions (edges, consumed once per frame by main.gd): cycle mode, cycle
# driving view, switch world, reset car, next drone target, truck ahead.
#
# shift_up/shift_down are per-frame-consumed EDGE COUNTS, mirroring the
# shift_up_count/shift_down_count channels' "edges since last consumed"
# contract (session.cpp's kControlChannelNames) - main.gd reads each once
# per frame.
#
# Menu navigation: the engine's ui_accept / ui_cancel are rebuilt from the
# controls' menu_confirm / menu_back actions (Enter, Esc, pad A / B always
# included) whenever the bindings change.

var controls: Node # RgControls, set by main.gd before add_child
@export var joy_device: int = 0

# True while a screen that reads devices itself (the controls screen) is up: poll()
# then drops every edge so a key pressed to bind it does not act later in the world.
var suspended: bool = false

var _prev := {}
var _shift_up_count: int = 0
var _shift_down_count: int = 0
var _cycle_camera_count: int = 0
var _cycle_mode_count: int = 0
var _cycle_view_count: int = 0
var _switch_world_count: int = 0
var _reset_car_count: int = 0
var _flip_upright_count: int = 0
var _cycle_drone_count: int = 0
var _jump_count: int = 0
var _interact_count: int = 0
var _get_out_key_count: int = 0
var _npc_truck_count: int = 0
var _trailer_hook_count: int = 0
var _trailer_spawn_count: int = 0
var _zoom_steps: float = 0.0 # mouse-wheel ticks since last consumed, + = zoom in
var _cam_zoom_key: float = 0.0 # zoom-in binding (+1) / zoom-out binding (-1) held

var _steer_keyboard: bool = false
var _steer_wheel: bool = false
var _steer: float = 0.0
var _throttle: float = 0.0
var _brake: float = 0.0
var _handbrake: float = 0.0
var _clutch: float = 0.0
var _ignition_on: bool = true # physics_sim's input_map_core default: spawn with the engine running
var _electric_drive := false
var _starter_held: bool = false
var driver_actions := RgDriverActions.new()
var _configured_vehicle_path: String = ""

var _cam_move: Vector3 = Vector3.ZERO
var _cam_look_rate: Vector2 = Vector2.ZERO
var _cam_key_look: Vector2 = Vector2.ZERO
var _cam_stick: Vector2 = Vector2.ZERO # raw pad look stick (chase orbit), x right, y up
var _cam_fast: bool = false
var _mouse_delta: Vector2 = Vector2.ZERO
var _mouse_captured: bool = false
var _cockpit_mode := false
var _world_input_active := true
var _log_marker_count := 0
var _telemetry_toggle_count := 0
var _debug_text_toggle_count := 0
# In-car radio edge presses since the last consume_radio(): action id -> count.
const RADIO_ACTIONS := ["radio_power", "radio_next_station", "radio_prev_station", "radio_auto", "radio_skip", "radio_volume_up", "radio_volume_down"]
var _radio_counts := {}
# Cabin screen menu presses (rg/vehicle_display.h) since the last consume_display(): action id -> count.
const DISPLAY_ACTIONS := ["display_next", "display_previous", "display_select", "display_back"]
var _display_counts := {}
var _telemetry_tab_steps := 0 # +1 per next-tab press, -1 per previous-tab press

# Raw input collected between two polls by _input.
var _wheel_up: float = 0.0
var _wheel_down: float = 0.0
var _wheel_left: float = 0.0
var _wheel_right: float = 0.0
var _motion: Vector2 = Vector2.ZERO

var _key_codes: Dictionary = {} # key name -> physical keycode (cache, built from the polled names)
var _polled_names: PackedStringArray = PackedStringArray()
var _polled_codes: PackedInt32Array = PackedInt32Array()
var _polled_revision: int = -1
var _wheel_connected: bool = false
var _test_snapshot: Dictionary = {}
var _use_test_snapshot: bool = false

const POLLED_PAD_BUTTONS := 48
const POLLED_PAD_AXES := 10
const POLLED_MOUSE_BUTTONS := [1, 2, 3, 8, 9]

# Gives the mouse back (pause menu opened with the keyboard while it was
# captured for looking around).
func release_mouse() -> void:
	Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
	_mouse_captured = false
	_mouse_delta = Vector2.ZERO
	_motion = Vector2.ZERO

func capture_mouse() -> void:
	MouseGuard.set_mode(Input.MOUSE_MODE_CAPTURED)
	_mouse_captured = true
	_motion = Vector2.ZERO
	_mouse_delta = Vector2.ZERO

func set_cockpit_mode(enabled: bool) -> void:
	if _cockpit_mode == enabled: return
	_cockpit_mode = enabled
	# Camera changes preserve capture; menus and the explicit toggle own releasing it.
	if enabled and _world_input_active: capture_mouse()

func set_world_input_active(enabled: bool) -> void:
	var changed := _world_input_active != enabled
	_world_input_active = enabled
	if not enabled: release_mouse()
	elif changed and _cockpit_mode: capture_mouse()

func is_world_input_active() -> bool:
	return _world_input_active

func is_mouse_captured() -> bool:
	return _mouse_captured

# `auto_shift_default` (R6): the car's assist default after its saved setup; -1 = decide
# from the controller block (a manual gearbox starts with auto-shift off).
func configure_vehicle(path: String, auto_shift_default = null) -> void:
	# Keep the driver toggle across world/reset reloads of the same car.
	var key := "%s|%s" % [path, str(auto_shift_default)]
	if key == _configured_vehicle_path:
		return
	var vehicle = JSON.parse_string(FileAccess.get_file_as_string(path))
	if not vehicle is Dictionary:
		return
	var has_hybrid := false
	var has_motor := false
	var has_engine := false
	for component in vehicle.get("powertrain",{}).get("components",[]):
		has_motor = has_motor or str(component.get("type","")) == "electric_motor"
		has_hybrid = has_hybrid or str(component.get("type","")) == "hybrid_control"
		has_engine = has_engine or str(component.get("type","")) == "engine"
	_electric_drive = has_motor and (not has_engine or has_hybrid)
	var manual := false
	for controller in vehicle.get("controllers", []):
		if controller is Dictionary and str(controller.get("type", "")) == "manual_tcu":
			manual = true
			break
	driver_actions.configure_auto_shift((has_hybrid or not manual) if auto_shift_default == null else bool(auto_shift_default))
	_configured_vehicle_path = key

var cabin_config: Dictionary = {}

func _ready() -> void:
	# Hold-to-fire actions: actions.json "hold_s" (any binding, keyboard or pad; rg_core times it).
	var schema = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/controls/actions.json")))
	if schema is Dictionary:
		for entry in schema.get("actions", []):
			if entry is Dictionary and float(entry.get("hold_s", 0.0)) > 0.0:
				driver_actions.set_hold_requirement(str(entry.get("id", "")), float(entry["hold_s"]))
	var cfg = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/controls/cabin.json")))
	if cfg is Dictionary:
		# Automatic headlamps: data/world/headlights.json "auto" (the light sensor reads light_exposure.gd).
		var auto: Dictionary = load("res://scripts/headlights.gd").load_config().get("auto", {})
		if bool(auto.get("enabled", false)):
			cfg["auto_lights"] = true
			cfg["auto_lights_on_lux"] = float(auto.get("on_lux", 0.0))
			cfg["auto_lights_off_lux"] = float(auto.get("off_lux", 0.0))
			cfg["auto_lights_on_delay_s"] = float(auto.get("on_delay_s", 0.0))
			cfg["auto_lights_off_delay_s"] = float(auto.get("off_delay_s", 0.0))
		cabin_config = cfg
		driver_actions.configure_cabin(cfg)
	if controls == null:
		push_error("input_map.gd: no RgControls (main.gd must set `controls` before add_child)")
		return
	Input.joy_connection_changed.connect(_on_joy_connection_changed)
	for device in Input.get_connected_joypads():
		_register_pad(device)
	sync_menu_actions()

# --- devices -------------------------------------------------------------------

func _register_pad(device: int) -> void:
	var info: Dictionary = Input.get_joy_info(device)
	var key: String = controls.joypad_connected(device, Input.get_joy_guid(device), Input.get_joy_name(device),
		int(info.get("vendor_id", 0)), int(info.get("product_id", 0)), Input.is_joy_known(device))
	print("RG_INPUT pad connected slot=%d name=%s guid=%s key=%s" % [device, Input.get_joy_name(device), Input.get_joy_guid(device), key])
	_refresh_device_flags()

func _on_joy_connection_changed(device: int, connected: bool) -> void:
	if controls == null:
		return
	if connected:
		_register_pad(device)
	else:
		controls.joypad_disconnected(device)
		print("RG_INPUT pad disconnected slot=%d" % device)
		_refresh_device_flags()

func _refresh_device_flags() -> void:
	_wheel_connected = false
	for d in controls.get_devices():
		if bool(d["connected"]) and str(d["class"]) == "wheel":
			_wheel_connected = true

# ui_accept / ui_cancel follow the menu_confirm / menu_back bindings (the built-in
# Enter / Esc / pad A / B aliases are always part of them).
func sync_menu_actions() -> void:
	_sync_ui_action("ui_accept", "menu_confirm")
	_sync_ui_action("ui_cancel", "menu_back")

func _sync_ui_action(ui_action: String, controls_action: String) -> void:
	if not InputMap.has_action(ui_action):
		return
	InputMap.action_erase_events(ui_action)
	for b in controls.get_menu_bindings(controls_action):
		if str(b["type"]) == "key":
			var code: int = OS.find_keycode_from_string(str(b["key"]))
			if code == 0:
				continue
			var ev := InputEventKey.new()
			ev.physical_keycode = code as Key
			InputMap.action_add_event(ui_action, ev)
		elif str(b["type"]) == "joy_button":
			var jev := InputEventJoypadButton.new()
			jev.button_index = int(b["index"]) as JoyButton
			InputMap.action_add_event(ui_action, jev)

func _input(event: InputEvent) -> void:
	if controls == null:
		return
	if get_tree().get_nodes_in_group("seat_adjustment_open").size() > 0 or get_tree().get_nodes_in_group("traffic_settings_open").size() > 0:
		_mouse_captured = false
		_motion = Vector2.ZERO
		return
	if _world_input_active and event is InputEventMouseButton and event.pressed and ((_cockpit_mode and event.button_index == MOUSE_BUTTON_MIDDLE) or controls.is_mouse_button_bound("mouse_capture", event.button_index)):
		if _cockpit_mode and _mouse_captured: release_mouse()
		else: capture_mouse()
	elif (event is InputEventKey and event.pressed and not event.echo and event.keycode == KEY_ESCAPE) 			or (event is InputEventJoypadButton and event.pressed and event.button_index == JOY_BUTTON_START):
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
		_mouse_captured = false
	elif event is InputEventMouseMotion and _mouse_captured:
		_motion += event.relative
	elif event is InputEventMouseButton and event.pressed:
		var factor: float = event.factor if event.factor > 0.0 else 1.0
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			_wheel_up += factor
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			_wheel_down += factor
		elif event.button_index == MOUSE_BUTTON_WHEEL_LEFT:
			_wheel_left += factor
		elif event.button_index == MOUSE_BUTTON_WHEEL_RIGHT:
			_wheel_right += factor

# Rising edge of `held` under `key`.
func _edge(key: String, held: bool) -> bool:
	var was: bool = _prev.get(key, false)
	_prev[key] = held
	return held and not was

func _refresh_polled_keys() -> void:
	var revision: int = controls.get_revision()
	if revision == _polled_revision:
		return
	_polled_revision = revision
	_polled_names = controls.get_polled_keys()
	_polled_codes = PackedInt32Array()
	for key_name in _polled_names:
		if not _key_codes.has(key_name):
			var code: int = OS.find_keycode_from_string(key_name)
			if code == 0:
				push_warning("input_map.gd: unknown key name '%s' in the controls" % key_name)
			_key_codes[key_name] = code
		_polled_codes.append(int(_key_codes[key_name]))
	sync_menu_actions()

# The raw snapshot rg::Controls evaluates (see RgControls for the format).
func _gather_snapshot() -> Dictionary:
	_refresh_polled_keys()
	var keys := PackedStringArray()
	for i in range(_polled_names.size()):
		var code: int = _polled_codes[i]
		if code != 0 and Input.is_physical_key_pressed(code as Key):
			keys.append(_polled_names[i])
	var buttons := PackedInt32Array()
	for b in POLLED_MOUSE_BUTTONS:
		if Input.is_mouse_button_pressed(b as MouseButton):
			buttons.append(b)
	var pads := []
	for device in Input.get_connected_joypads():
		var pressed := PackedInt32Array()
		for b in range(POLLED_PAD_BUTTONS):
			if Input.is_joy_button_pressed(device, b as JoyButton):
				pressed.append(b)
		var axes := PackedFloat32Array()
		for a in range(POLLED_PAD_AXES):
			axes.append(Input.get_joy_axis(device, a as JoyAxis))
		pads.append({"slot": device, "buttons": pressed, "axes": axes})
	var snapshot := {
		"keys": keys, "mouse_buttons": buttons, "pads": pads,
		"mouse_dx": _motion.x, "mouse_dy": _motion.y,
		"wheel_up": _wheel_up, "wheel_down": _wheel_down, "wheel_left": _wheel_left, "wheel_right": _wheel_right,
	}
	_motion = Vector2.ZERO
	_wheel_up = 0.0
	_wheel_down = 0.0
	_wheel_left = 0.0
	_wheel_right = 0.0
	return snapshot

# Test hook (tools/smoke_test.ps1 -Controls): while set, poll() evaluates this
# snapshot instead of the real devices ({} = the real devices again).
func set_test_snapshot(snapshot: Dictionary) -> void:
	_test_snapshot = snapshot
	_use_test_snapshot = not snapshot.is_empty()

func _clear_edges() -> void:
	driver_actions.discard_pending()
	_log_marker_count = 0
	_telemetry_toggle_count = 0
	_debug_text_toggle_count = 0
	_radio_counts.clear()
	_display_counts.clear()
	_telemetry_tab_steps = 0
	_shift_up_count = 0
	_shift_down_count = 0
	_cycle_camera_count = 0
	_cycle_mode_count = 0
	_cycle_view_count = 0
	_switch_world_count = 0
	_reset_car_count = 0
	_flip_upright_count = 0
	_cycle_drone_count = 0
	_jump_count = 0
	_interact_count = 0
	_get_out_key_count = 0
	_npc_truck_count = 0
	_trailer_hook_count = 0
	_trailer_spawn_count = 0
	_zoom_steps = 0.0
	_mouse_delta = Vector2.ZERO

func poll() -> void:
	if controls == null:
		return
	if suspended:
		_gather_snapshot() # drain the wheel / motion accumulators
		_clear_edges()
		return
	if not get_tree().get_nodes_in_group("address_teleport_open").is_empty():
		_cam_stick = Vector2.ZERO
		_cam_look_rate = Vector2.ZERO
		return # Text entry must not trigger R/F/V or driving/ignition actions.
	if get_viewport().gui_get_focus_owner() is LineEdit:
		_cam_stick = Vector2.ZERO # a typed value (garage value boxes, settings text) is not a key binding
		_cam_look_rate = Vector2.ZERO
		_gather_snapshot() # drain the wheel / motion accumulators like the suspended path
		_clear_edges()
		return
	var snapshot: Dictionary = _test_snapshot if _use_test_snapshot else _gather_snapshot()
	controls.evaluate(snapshot)
	var v := func(action: String) -> float: return controls.get_value(action)
	var held := func(action: String) -> bool: return controls.get_value(action) > 0.5

	# --- driving group ---
	var steer_kb: float = controls.get_keyboard_value("steer")
	var steer_pad: float = controls.get_pad_value("steer")
	_steer_keyboard = absf(steer_kb) > absf(steer_pad)
	_steer_wheel = _wheel_connected or controls.get_source("steer") == 3 # DeviceClass::Wheel
	# ISO 8855 sign flip (the "steer" channel: positive = LEFT).
	_steer = -v.call("steer")
	_throttle = v.call("throttle")
	_brake = v.call("brake")
	_handbrake = v.call("handbrake")
	_clutch = v.call("clutch")
	if _edge("shift_up", held.call("shift_up")):
		_shift_up_count += 1
	if _edge("shift_down", held.call("shift_down")):
		_shift_down_count += 1
	if _edge("ignition", held.call("ignition")):
		_ignition_on = not _ignition_on
	if _electric_drive and _edge("electric_ready",held.call("starter")):
		driver_actions.submit("start_stop",RgDriverActions.PRESS,1.0,RgDriverActions.KEYBOARD)
	_starter_held = held.call("starter") and not _electric_drive
	# Sampled device levels only: rg_core owns rising edges and toggle/cycle state.
	for action in ["auto_shift","traction_control","toggle_aero","drive_mode","toggle_launch_control","toggle_nitrous","park","epb","start_stop","hazard","indicator_left","indicator_right","horn","lights","main_beam","transmission_mode","manual_mode","toggle_abs","cycle_esc","electric_mode"]:
		var source: int = RgDriverActions.PAD if controls.get_source(action) >= 2 else RgDriverActions.KEYBOARD
		driver_actions.submit(action,RgDriverActions.HOLD,1.0 if held.call(action) else 0.0,source)

	# --- camera group ---
	_cam_move = Vector3(v.call("cam_move_x"), v.call("cam_move_y"), v.call("cam_move_z"))
	_cam_key_look = Vector2(controls.get_keyboard_value("cam_look_x"), controls.get_keyboard_value("cam_look_y"))
	_cam_stick = Vector2(controls.get_pad_raw("cam_look_x"), controls.get_pad_raw("cam_look_y"))
	_cam_look_rate = Vector2(v.call("cam_look_x"), v.call("cam_look_y"))
	_cam_fast = held.call("cam_fast")
	_cam_zoom_key = v.call("cam_zoom_in") - v.call("cam_zoom_out")
	_zoom_steps += controls.get_pulses("cam_zoom_in") - controls.get_pulses("cam_zoom_out")
	_mouse_delta += Vector2(v.call("mouse_look_x"), v.call("mouse_look_y"))

	# --- global actions ---
	if _edge("log_marker", held.call("log_marker")):
		_log_marker_count += 1
	if _edge("telemetry_toggle", held.call("telemetry_toggle")):
		_telemetry_toggle_count += 1
	if _edge("debug_text_toggle", held.call("debug_text_toggle")):
		_debug_text_toggle_count += 1
	for radio_action in RADIO_ACTIONS:
		if _edge(radio_action, held.call(radio_action)):
			_radio_counts[radio_action] = int(_radio_counts.get(radio_action, 0)) + 1
	for display_action in DISPLAY_ACTIONS:
		if _edge(display_action, held.call(display_action)):
			_display_counts[display_action] = int(_display_counts.get(display_action, 0)) + 1
	if _edge("telemetry_next_tab", held.call("telemetry_next_tab")):
		_telemetry_tab_steps += 1
	if _edge("telemetry_prev_tab", held.call("telemetry_prev_tab")):
		_telemetry_tab_steps -= 1
	if _edge("cycle_camera", held.call("cycle_camera")):
		_cycle_camera_count += 1
	if _edge("cycle_mode", held.call("cycle_mode")):
		_cycle_mode_count += 1
	if _edge("cycle_view", held.call("cycle_view")):
		_cycle_view_count += 1
	if _edge("switch_world", held.call("switch_world")):
		_switch_world_count += 1
	if _edge("reset_car", held.call("reset_car")):
		_reset_car_count += 1
	if _edge("flip_upright", held.call("flip_upright")):
		_flip_upright_count += 1
	if _edge("cycle_drone_target", held.call("cycle_drone_target")):
		_cycle_drone_count += 1
	if _edge("npc_truck", held.call("npc_truck")):
		_npc_truck_count += 1
	if _edge("trailer_hook", held.call("trailer_hook")):
		_trailer_hook_count += 1
	if _edge("trailer_spawn", held.call("trailer_spawn")):
		_trailer_spawn_count += 1
	# --- walking group edges (on foot) ---
	if _edge("jump", held.call("jump")):
		_jump_count += 1
	if _edge("interact", held.call("interact")):
		_interact_count += 1
	if _edge("get_out", held.call("get_out")):
		_get_out_key_count += 1

# --- driving group getters ---
func get_steer() -> float:
	return _steer

func get_throttle() -> float:
	return _throttle

func get_brake() -> float:
	return _brake

func get_handbrake() -> float:
	return _handbrake

func get_clutch() -> float:
	return _clutch

func get_ignition() -> bool:
	return _ignition_on

# The cockpit's ignition key (cockpit_controls.gd) sets the same state the ignition key toggles.
func set_ignition(on: bool) -> void:
	_ignition_on = on

func get_starter() -> bool:
	return _starter_held

func get_auto_shift() -> bool:
	return driver_actions.get_auto_shift()

# Headlamp switch position "auto" | "on" | "off" (rg::LightMode; the lights key cycles it). main.gd
# restores it from the hidden setting cabin.light_mode and saves it when it changes.
func get_light_mode() -> String:
	return str(driver_actions.get_light_mode())

func set_light_mode(mode: String) -> void:
	driver_actions.set_light_mode(mode)

func consume_shift_up_count() -> int:
	var n := _shift_up_count
	_shift_up_count = 0
	return n

func consume_shift_down_count() -> int:
	var n := _shift_down_count
	_shift_down_count = 0
	return n

# --- camera group getters ---
func get_camera_move() -> Vector3:
	return _cam_move

func get_camera_look_rate() -> Vector2:
	return _cam_look_rate

func get_camera_key_look() -> Vector2:
	return _cam_key_look

func get_camera_diagnostics() -> Dictionary:
	return {"device": -1, "name": "controls", "stick_x": _cam_stick.x, "stick_y": _cam_stick.y, "connected": Array(Input.get_connected_joypads())}

func get_camera_stick() -> Vector2:
	return _cam_stick

func get_camera_fast() -> bool:
	return _cam_fast

# Zoom-in (+1) / zoom-out (-1) bindings held (PageUp / PageDown by default): drone-follow zoom.
func get_camera_zoom_key() -> float:
	return _cam_zoom_key

# Mouse-wheel ticks since the last call (+ = zoom in, by default wheel up).
func consume_zoom_steps() -> float:
	var n := _zoom_steps
	_zoom_steps = 0.0
	return n

# Captured-mouse motion since the last call, in pixels.
func consume_mouse_delta() -> Vector2:
	var d := _mouse_delta
	_mouse_delta = Vector2.ZERO
	return d

# --- walking group getters (on foot) ---
# x = right, y = forward, each -1..1 (the camera group's move, horizontal part).
func get_walk_move() -> Vector2:
	return Vector2(_cam_move.x, _cam_move.z)

func get_walk_run() -> bool:
	return _cam_fast

func consume_jump_count() -> int:
	var n := _jump_count
	_jump_count = 0
	return n

# The "interact" binding (G / gamepad X by default): get into the own car when on foot.
func consume_interact_count() -> int:
	var n := _interact_count
	_interact_count = 0
	return n

# The "get_out" binding (G by default): get out of the car in drive mode.
func consume_get_out_key_count() -> int:
	var n := _get_out_key_count
	_get_out_key_count = 0
	return n

# --- global actions (edge counts, read-and-reset once per frame) ---
func consume_cycle_mode() -> int:
	var n := _cycle_mode_count
	_cycle_mode_count = 0
	return n

func consume_cycle_view() -> int:
	var n := _cycle_view_count
	_cycle_view_count = 0
	return n

func consume_cycle_drone_target() -> int:
	var n := _cycle_drone_count
	_cycle_drone_count = 0
	return n

func consume_switch_world() -> int:
	var n := _switch_world_count
	_switch_world_count = 0
	return n

func consume_reset_car() -> int:
	var n := _reset_car_count
	_reset_car_count = 0
	return n

func consume_npc_truck() -> int:
	var n := _npc_truck_count
	_npc_truck_count = 0
	return n



func consume_flip_upright() -> int:
	var n := _flip_upright_count
	_flip_upright_count = 0
	return n

# R0 has no haptics (tach_gauge.gd's RUMBLE lamp reads this).
func get_rumble_enabled() -> bool:
	return false

func steering_uses_keyboard() -> bool:
	return _steer_keyboard

func steering_uses_wheel() -> bool:
	return _steer_wheel and not _steer_keyboard

func consume_cycle_camera() -> int:
	var count := _cycle_camera_count
	_cycle_camera_count = 0
	return count

# Variant conversion and channel forwarding only; timed cabin behaviours live in rg_core.
func advance_cabin(sim: Node, snapshot: Dictionary, delta: float, enabled: bool, vehicle_name: String) -> void:
	var context := snapshot.duplicate()
	context["speed_mps"] = sim.get_body_speed_mps("chassis")
	context["steering_wheel_deg"] = rad_to_deg(sim.get_wheel_steer_angle(vehicle_name,0)) * float(cabin_config["steering_ratio"]) if cabin_config.has("steering_ratio") else 0.0
	if is_finite(LightExposure.ambient_lux):
		context["ambient_lux"] = LightExposure.ambient_lux
	var values: Dictionary = DriverState.channels(sim)
	for write in driver_actions.advance(context,values,enabled,delta):
		sim.set_control(write["channel"],float(write["value"]))

func sync_ignition(value: float) -> void:
	_ignition_on = value != 0

# Top-left debug read-out toggle (owner 2026-12-11: off by default, Numpad 5).
func consume_debug_text_toggle() -> int:
	var count := _debug_text_toggle_count
	_debug_text_toggle_count = 0
	return count

# Telemetry overlay (RACE-13): toggle presses and the net tab steps since the last call.
func consume_telemetry_toggle() -> int:
	var count := _telemetry_toggle_count
	_telemetry_toggle_count = 0
	return count

# In-car radio: the presses of one radio action since the last call (consumed every frame, so a press in a menu never arrives later).
func consume_radio(action: String) -> int:
	var count := int(_radio_counts.get(action, 0))
	_radio_counts.erase(action)
	return count

# Cabin screen: the presses of one menu action since the last call (consumed every frame, like the radio's).
func consume_display(action: String) -> int:
	var count := int(_display_counts.get(action, 0))
	_display_counts.erase(action)
	return count

func consume_telemetry_tab_steps() -> int:
	var steps := _telemetry_tab_steps
	_telemetry_tab_steps = 0
	return steps

func consume_log_marker() -> int:
	var count := _log_marker_count
	_log_marker_count = 0
	return count

# Towing: the hook / unhook key and the bring / stand-up / remove key (edge counts).
func consume_trailer_hook() -> int:
	var n := _trailer_hook_count
	_trailer_hook_count = 0
	return n

func consume_trailer_spawn() -> int:
	var n := _trailer_spawn_count
	_trailer_spawn_count = 0
	return n
