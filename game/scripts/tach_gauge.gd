extends Control
# game/scripts/tach_gauge.gd — driver HUD tachometer gauge, reused
# near-verbatim from physics_sim's own adapters/godot/demo/scripts/
# tach_gauge.gd (read-only reference, not a submodule file). Depends only on
# RgSimulation.get_vehicle_names/get_vehicle_gauge_info/get_vehicle_
# powertrain/get_vehicle_ground_speed_mps, all implemented with the same
# names/Dictionary-key contract as physics_sim's own PsSimulation (see
# godot_ext/src/rg_simulation.cpp), so no logic change was needed beyond
# this header comment. Electronic-throttle vehicles expose the live TC lamp;
# other assist slots remain hidden until their controllers are fitted.
#
# All the non-rendering math (tick/label layout, needle angle, max-rpm
# rounding, lamp state, needle smoothing) lives in gauge_logic.gd (copied
# verbatim - see that file's own header) as plain static functions with no
# Godot Control/_draw() dependency, so it ports to UE5 UMG/C++ untouched
# (this repo's CLAUDE.md engine-neutral-logic rule); only this file is
# Godot-specific.

@export var simulation_path: NodePath
@export var input_map_path: NodePath
@export var vehicle_name: String = ""

# Explicit preload (not a bare "GaugeLogic" reference) - see the reference
# file's own comment: this project also builds its scene procedurally at
# runtime, before Godot has necessarily rescanned res:// for global
# class_name declarations.
const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const GaugeLogic := preload("res://scripts/gauge_logic.gd")
# Engine temperature readout (coolant bar + oil), shared with the cockpit cluster; shown only for a car that has a
# thermal model (RgSimulation.get_vehicle_thermal -> rg::engine_thermal_hud).
const ThermalReadout := preload("res://scripts/thermal_readout.gd")
# Drive-mode theme colours (ECO blue / NORMAL gray / SPORT orange); a car without drive modes keeps its look.
const DriveModeTheme := preload("res://scripts/drive_mode_theme.gd")

var _simulation: Node
# True speed over ground (|linear velocity|, world frame), drawn small above
# the indicated speed so the speedo's gearbox-output-derived value can be
# compared against it - same testing aid as the reference.
var _gps_kmh: float = 0.0
var _input_map: Node

var _gauge_info: Dictionary = {}
var _last_pt: Dictionary = {}
const PowertrainFeed := preload("res://scripts/powertrain_feed.gd")
var _feed := PowertrainFeed.new("tach")
const HybridDial := preload("res://scripts/hybrid_dial.gd")
var _display_motor_rpm: float = 0.0
var _speed_limit: Dictionary = {}
var _thermal: Dictionary = {}
# Nitrous kit (RgSimulation.get_vehicle_nitrous; present false / empty = no kit, nothing drawn).
const NitrousBadge := preload("res://scripts/nitrous_badge.gd")
var _nitrous: Dictionary = {}
# Pedal inputs as sent to the sim this frame (RgSimulation.get_control, like hud.gd's debug lines); empty while the
# driving inputs are not live (free cam, on foot, unattended car), which hides the pedal bars.
var _pedals: Dictionary = {}

var _display_rpm: float = 0.0
const NEEDLE_SMOOTH_RATE_PER_S := 10.0


const SYSTEM_LAMP_NAMES := ["ABS", "TC", "ESP", "LC", "HILL"]
const SYSTEM_LAMP_SLOTS_CLOCK_DEG := [250.0, 322.0, 34.0, 106.0, 178.0]

# R6: a different car (garage): the gauge info is read again for it.
func set_vehicle_name(name_in: String) -> void:
	vehicle_name = name_in
	_gauge_info = {}

func _ready() -> void:
	set_anchors_preset(Control.PRESET_FULL_RECT)
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	_simulation = get_node_or_null(simulation_path)
	_input_map = get_node_or_null(input_map_path)
	_dial = _DialLayer.new()
	_dial.gauge = self
	_dial.show_behind_parent = true
	add_child(_dial)

const FrameProbe := preload("res://scripts/frame_probe.gd")
func _process(delta: float) -> void:
	var probe_t0 := Time.get_ticks_usec()
	_process_body(delta)
	FrameProbe.add("tach", Time.get_ticks_usec() - probe_t0)
func _process_body(delta: float) -> void:
	if _simulation != null and vehicle_name != "" and _simulation.get_vehicle_names().has(vehicle_name):
		if _gauge_info.is_empty():
			_gauge_info = _simulation.get_vehicle_gauge_info(vehicle_name)
		var misses_before: int = _feed.misses
		_last_pt = _feed.read(_simulation, vehicle_name).duplicate() # copy: the hybrid remap below must not touch the held reading
		if (int(_last_pt.get("transmission_kind",0)) == 4 or bool(_last_pt.get("hybrid_fitted",false))):
			_last_pt["combustion_state"] = _last_pt.get("engine_state", "Off")
			_last_pt["engine_state"] = "running" if bool(_last_pt.get("electric_ready",false)) else "off"

		_speed_limit = _simulation.get_vehicle_speed_limit(vehicle_name)
		_thermal = _simulation.get_vehicle_thermal(vehicle_name)
		_nitrous = _simulation.get_vehicle_nitrous(vehicle_name) if _simulation.has_method("get_vehicle_nitrous") else {}
		if _feed.misses == misses_before:
			_gps_kmh = _simulation.get_vehicle_ground_speed_mps(vehicle_name) * 3.6
		_pedals = {}
		if bool(_simulation.get_mode_state().get("driving_inputs_live", false)):
			_pedals = {"clutch": _simulation.get_control("clutch"), "brake": _simulation.get_control("brake"),
				"throttle": _simulation.get_control("throttle")}
		var target_rpm: float = _last_pt.get("rpm", 0.0)
		_display_rpm = GaugeLogic.smooth_towards(_display_rpm, target_rpm, NEEDLE_SMOOTH_RATE_PER_S, delta)
		_display_motor_rpm = GaugeLogic.smooth_towards(_display_motor_rpm, float(_last_pt.get("traction_motor_rpm", 0.0)), NEEDLE_SMOOTH_RATE_PER_S, delta)
	else:
		_last_pt = {}
		_speed_limit = {}
		_thermal = {}
		_nitrous = {}
		_pedals = {}
	# Redraw only what changed on screen (perf, 2026-10-15): the dial (face, ticks, numbers, rings) is its own canvas
	# item, recorded once per car / window size / drive-mode colour; the needle, gear, lamps, speed and bars are
	# recorded again only when a value they show changes (needle in 0.05 deg steps, i.e. under a third of a pixel at
	# the tip at 4K). Before, both were recorded every frame (tach_draw 0.5 ms per frame in the owner's 4K log).
	var static_sig := _static_signature()
	if static_sig != _static_sig:
		_static_sig = static_sig
		_dial.queue_redraw()
	# Fast path while driving: a moved needle redraws anyway, so the full signature is not built (it is rebuilt, and
	# compared, on the next frame the needle holds still).
	var needle_q := -1
	if _visible_content():
		needle_q = int(round(GaugeLogic.clock_deg_for_rpm(_display_rpm, GaugeLogic.max_rpm_for_limiter(float(_gauge_info.get("limiter_rpm", 0.0)))) * 20.0))
	if needle_q != _needle_q:
		_needle_q = needle_q
		_dynamic_sig = []
		queue_redraw()
		return
	var dynamic_sig := _dynamic_signature()
	if dynamic_sig != _dynamic_sig:
		_dynamic_sig = dynamic_sig
		queue_redraw()

var _dial: _DialLayer
var _static_sig: Array = []
var _dynamic_sig: Array = []
var _needle_q := -2

# The dial face: drawn behind the gauge's own (moving) content.
class _DialLayer extends Node2D:
	var gauge: Control
	func _draw() -> void:
		var probe_t0 := Time.get_ticks_usec()
		gauge._draw_dial(self)
		preload("res://scripts/frame_probe.gd").add("tach_draw", Time.get_ticks_usec() - probe_t0)

func _visible_content() -> bool:
	return not (_simulation == null or vehicle_name == "" or _gauge_info.is_empty() or _last_pt.is_empty())

func _static_signature() -> Array:
	if not _visible_content():
		return [false]
	return [true, UiTheme.generation(), get_viewport_rect().size, _gauge_info.get("idle_rpm", 0.0), _gauge_info.get("limiter_rpm", 0.0),
		DriveModeTheme.is_themed(_last_pt), DriveModeTheme.accent(_last_pt, UiTheme.role(&"gauge_tick_minor")),
		str(_gauge_info.get("tach_kind", "ice")), _gauge_info.get("motor_dial_max_rpm", 0.0), _gauge_info.get("motor_dial_tick_rpm", 0.0)]

# Every input of _draw_body, quantised to what the drawing shows (texts as drawn, blink phases as booleans).
func _dynamic_signature() -> Array:
	if not _visible_content():
		return [false]
	var limiter_rpm: float = _gauge_info.get("limiter_rpm", 0.0)
	var max_rpm: float = GaugeLogic.max_rpm_for_limiter(limiter_rpm)
	var lamps := []
	var lamp_blinks: bool = int(_last_pt.get("launch_lamp", 0)) == 3
	for row in _existing_assist_lamp_states():
		lamps.append(row["state"])
		lamp_blinks = lamp_blinks or row["state"] == GaugeLogic.LampState.INTERVENING
	# A blink phase counts only while something on the gauge blinks with it, so a quiet gauge is not redrawn.
	var t := Time.get_ticks_msec() / 1000.0
	var engine_state := String(_last_pt.get("engine_state", "off"))
	var fast_blinks: bool = bool(_last_pt.get("grind_active", false)) or (ThermalReadout.is_present(_thermal) and int(_thermal.get("level_code", 1)) == 3)
	var blink_on: bool = fast_blinks and fmod(t, 0.3) < 0.15
	var lamp_blink: bool = lamp_blinks and fmod(t, 0.4) < 0.2
	var slow_blink_on: bool = engine_state == "stalled" and fmod(t, 1.0) < 0.7
	var pedals := []
	for k in ["clutch", "brake", "throttle"]:
		pedals.append(int(round(float(_pedals.get(k, -1.0)) * 400.0)) if not _pedals.is_empty() else -1)
	var thermal := []
	if ThermalReadout.is_present(_thermal):
		thermal = [int(_thermal.get("level_code", 1)), int(round(float(_thermal.get("coolant_c", 0.0)))), int(round(float(_thermal.get("oil_c", 0.0)))),
			int(round(clampf(float(_thermal.get("gauge", 0.0)), 0.0, 1.0) * 600.0)), bool(_thermal.get("fan_on", false))]
	return [true, UiTheme.generation(), get_viewport_rect().size, int(round(GaugeLogic.clock_deg_for_rpm(_display_rpm, max_rpm) * 20.0)),
		limiter_rpm > 0.0 and _display_rpm >= limiter_rpm, int(_last_pt.get("gear", 0)), engine_state,
		bool(_last_pt.get("grind_active", false)), blink_on, lamp_blink, slow_blink_on,
		_gauge_info.get("fitted_assists", PackedStringArray()), bool(_last_pt.get("assist_traction_control", false)),
		bool(_last_pt.get("traction_control_intervening", false)), int(_last_pt.get("launch_lamp", 0)), lamps,
		DriveModeTheme.is_themed(_last_pt), DriveModeTheme.label(_last_pt) if DriveModeTheme.is_themed(_last_pt) else "",
		DriveModeTheme.accent(_last_pt, UiTheme.role(&"gauge_tick_minor")), int(round(float(_last_pt.get("speedo_kmh", 0.0)))), int(round(_gps_kmh)),
		_speed_limit.get("kind", "unknown"), int(round(float(_speed_limit.get("kph", 0.0)))), bool(_speed_limit.get("conditional", false)),
		int(_last_pt.get("battery_percent", 0)), int(_last_pt.get("battery_level", 0)), int(round(float(_last_pt.get("electric_power_kw",0)))), str(_last_pt.get("regen_label", "")),
		int(round(GaugeLogic.clock_deg_for_rpm(_display_motor_rpm, float(_gauge_info.get("motor_dial_max_rpm", 0.0))) * 20.0)),
		str(_last_pt.get("combustion_state", "Off")), bool(_last_pt.get("hybrid_charging",false)), int(round(10*float(_last_pt.get("fuel_cell_hydrogen_kg",0)))), int(round(float(_last_pt.get("fuel_cell_power_kw",0)))),
		thermal, pedals, int(round(clampf(1.0 - float(_last_pt.get("clutch_engagement", 1.0)), 0.0, 1.0) * 400.0)),
		NitrousBadge.signature(_nitrous, t)]

func _clock_rad(clock_deg: float) -> float:
	return deg_to_rad(clock_deg - 90.0)

func _polar(center: Vector2, radius: float, clock_deg: float) -> Vector2:
	var rad: float = _clock_rad(clock_deg)
	return center + radius * Vector2(cos(rad), sin(rad))

func _draw_centered_text(font: Font, pos: Vector2, text: String, font_size: int, color: Color) -> void:
	var text_size: Vector2 = font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
	_shadow_text(self, font, pos - Vector2(text_size.x * 0.5, -text_size.y * 0.35), text, font_size, color)

# The launch-control lamp ("LC"), RgAssists/rg::LaunchLamp codes from get_vehicle_powertrain().launch_lamp: 1 fitted but
# off (gray), 2 on (green), 3 armed (blinking amber), 4 launching (solid amber). 0 = no launch control: nothing drawn.
func _draw_launch_lamp(font: Font, pos: Vector2, lamp: int, dot_radius: float, font_size: int) -> void:
	if lamp <= 0:
		return
	var color: Color = UiTheme.role(&"gauge_lamp_off")
	if lamp == 2:
		color = UiTheme.role(&"good")
	elif lamp == 3:
		color = UiTheme.role(&"warning") if fmod(Time.get_ticks_msec() / 1000.0, 0.4) < 0.2 else UiTheme.role(&"gauge_lamp_off")
	elif lamp >= 4:
		color = UiTheme.role(&"warning")
	draw_circle(pos, dot_radius, color)
	_draw_centered_text(font, pos + Vector2(0, dot_radius + font_size * 0.9), "LC", font_size, color)

func _draw_lamp(font: Font, pos: Vector2, label: String, state: int, dot_radius: float, font_size: int) -> void:
	var color: Color
	if state == GaugeLogic.LampState.ON:
		color = UiTheme.role(&"good")
	elif state == GaugeLogic.LampState.INTERVENING:
		var blink: bool = fmod(Time.get_ticks_msec() / 1000.0, 0.4) < 0.2
		color = UiTheme.role(&"warning") if blink else UiTheme.role(&"gauge_lamp_off")
	else:
		color = UiTheme.role(&"gauge_lamp_off")
	draw_circle(pos, dot_radius, color)
	_draw_centered_text(font, pos + Vector2(0, dot_radius + font_size * 0.9), label, font_size, color)

# R0 has no haptics (input_map.gd.get_rumble_enabled() always returns
# false), so the RUMBLE lamp below is always off but still drawn - same
# "one table, lamp name -> field" pattern as the reference, minus its
# now-unused fitted-per-vehicle-assist plumbing (R0's gauge_info never
# reports any).
func _existing_assist_lamp_states() -> Array:
	var rumble_on: bool = _input_map != null and bool(_input_map.get_rumble_enabled())
	var table := [
		{"name": "CLUTCH", "active": bool(_last_pt.get("assist_auto_clutch", false))},
		{"name": "BLIP", "active": bool(_last_pt.get("assist_auto_blip", false))},
		{"name": "SHIFT", "active": bool(_last_pt.get("assist_auto_shift", false))},
		{"name": "RUMBLE", "active": rumble_on},
		# Headlamp switch in AUTO (channel cabin.light_mode 0, rg::LightMode::Auto).
		{"name": "AUTO", "active": _simulation != null and _simulation.has_method("get_control") and int(_simulation.get_control("cabin.light_mode")) == 0},
	]
	var out := []
	for row in table:
		out.append({"name": row["name"], "state": GaugeLogic.lamp_state(true, row["active"], false)})
	return out

# _draw runs in the deferred canvas redraw after every _process (not inside the _process probe): timed on its own.
func _draw() -> void:
	var probe_t0 := Time.get_ticks_usec()
	_draw_body()
	FrameProbe.add("tach_draw", Time.get_ticks_usec() - probe_t0)

# Dial geometry in real pixels (FARM-8 rev counter): `radius` is the scale arc, `scale` the unit every other size here
# is written in (150 = the old dial radius), so lamps, bars and readouts keep their proportions to the ring. The box is 196
# layout units at 720p, grown by the farm curve (UiTheme.screen_scale), no disc behind it.
func _metrics() -> Dictionary:
	var vp_size: Vector2 = get_viewport_rect().size
	var radius: float = 88.0 * UiTheme.screen_scale(vp_size.y)
	var scale: float = radius / 150.0
	var margin: float = 64.0 * scale
	return {"vp": vp_size, "radius": radius, "scale": scale, "margin": margin,
		"center": Vector2(vp_size.x - margin - radius, vp_size.y - margin - radius * 1.5)}

# Text straight on the world: the HUD shadow first, then the figure.
func _shadow_text(canvas: CanvasItem, font: Font, pos: Vector2, text: String, font_size: int, color: Color) -> void:
	canvas.draw_string_outline(font, pos, text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, maxi(2, font_size / 5), UiTheme.role(&"hud_shadow"))
	canvas.draw_string(font, pos, text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, color)

func _shadow_centered(canvas: CanvasItem, font: Font, pos: Vector2, text: String, font_size: int, color: Color) -> void:
	var text_size: Vector2 = font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
	_shadow_text(canvas, font, pos - Vector2(text_size.x * 0.5, -text_size.y * 0.35), text, font_size, color)

# The static dial face on the _DialLayer canvas item (behind the needle): the 270 degree scale arc, the red zone, one tick
# and number per 1000 rpm (red inside the red zone), the idle dot. No disc and no minor ticks.
func _draw_dial(canvas: CanvasItem) -> void:
	if not _visible_content():
		return
	var idle_rpm: float = _gauge_info.get("idle_rpm", 0.0)
	var limiter_rpm: float = _gauge_info.get("limiter_rpm", 0.0)
	var max_rpm: float = GaugeLogic.max_rpm_for_limiter(limiter_rpm)
	var m := _metrics()
	var radius: float = m["radius"]
	var scale: float = m["scale"]
	var center: Vector2 = m["center"]
	var font: Font = get_theme_default_font()
	var font_size_tick: int = int(round(15.0 * scale))
	var white := UiTheme.role(&"text_on_scene")
	var red := UiTheme.role(&"gauge_redline")
	var shadow := UiTheme.role(&"hud_shadow")
	# Drive modes (assists I7): the scale arc and the gear ring take the colour of the mode that runs.
	var themed: bool = DriveModeTheme.is_themed(_last_pt)
	var accent: Color = DriveModeTheme.accent(_last_pt, UiTheme.faded(&"text_on_scene", 0.69))
	var arc_from: float = _clock_rad(GaugeLogic.clock_deg_for_rpm(0.0, max_rpm))
	var arc_to: float = _clock_rad(GaugeLogic.clock_deg_for_rpm(max_rpm, max_rpm))
	var stroke: float = maxf(1.6, scale * 1.6 * 1.1)
	canvas.draw_arc(center + Vector2(0, 1), radius, arc_from, arc_to, 96, shadow, stroke + 3.0, true)
	canvas.draw_arc(center, radius, arc_from, arc_to, 96, accent if themed else UiTheme.faded(&"text_on_scene", 0.69), stroke, true)

	var redline_start_deg: float = GaugeLogic.redline_start_clock_deg(limiter_rpm, max_rpm)
	var redline_start_rad: float = _clock_rad(redline_start_deg)
	var redline_end_rad: float = _clock_rad(GaugeLogic.redline_end_clock_deg(max_rpm))
	if redline_end_rad > redline_start_rad + 0.001:
		canvas.draw_arc(center, radius, redline_start_rad, redline_end_rad, 32, red, maxf(3.0, scale * 3.1 * 1.1), true)

	for major_rpm in GaugeLogic.major_tick_rpms(max_rpm):
		var deg: float = GaugeLogic.clock_deg_for_rpm(major_rpm, max_rpm)
		var tone: Color = red if limiter_rpm > 0.0 and major_rpm >= limiter_rpm else white
		canvas.draw_line(_polar(center, radius * 0.89, deg) + Vector2(0, 1), _polar(center, radius, deg) + Vector2(0, 1), shadow, scale * 2.0 + 2.0, true)
		canvas.draw_line(_polar(center, radius * 0.89, deg), _polar(center, radius, deg), tone, maxf(1.8, scale * 1.8 * 1.1), true)
		var label := str(int(round(major_rpm / 1000.0)))
		var text_size: Vector2 = font.get_string_size(label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size_tick)
		_shadow_text(canvas, font, _polar(center, radius * 0.74, deg) - Vector2(text_size.x * 0.5, -text_size.y * 0.35), label, font_size_tick, tone)

	if idle_rpm > 0.0:
		canvas.draw_circle(_polar(center, radius * 0.83, GaugeLogic.clock_deg_for_rpm(idle_rpm, max_rpm)), scale * 2.5, UiTheme.faded(&"text_on_scene", 0.69))
	if HybridDial.is_hybrid(_gauge_info):
		_draw_inner_scale(canvas, center, radius, scale, font)

func _draw_body() -> void:
	if not _visible_content():
		return

	var limiter_rpm: float = _gauge_info.get("limiter_rpm", 0.0)
	var gear_count: int = int(_gauge_info.get("gear_count", 0))
	var max_rpm: float = GaugeLogic.max_rpm_for_limiter(limiter_rpm)

	var m := _metrics()
	var vp_size: Vector2 = m["vp"]
	var scale: float = m["scale"]
	var radius: float = m["radius"]
	var margin: float = m["margin"]
	var center: Vector2 = m["center"]

	var font: Font = get_theme_default_font()
	var gear_font_scale: float = 1.0 if gear_count < 10 else 0.75
	var font_size_gear: int = int(round(40.0 * scale * gear_font_scale))
	var font_size_lamp: int = int(round(13.0 * scale))
	var font_size_speed: int = int(round(30.0 * scale))
	var font_size_speed_unit: int = int(round(16.0 * scale))

	var themed: bool = DriveModeTheme.is_themed(_last_pt)
	var accent: Color = DriveModeTheme.accent(_last_pt, UiTheme.role(&"gauge_tick_minor"))

	var needle_deg: float = GaugeLogic.clock_deg_for_rpm(_display_rpm, max_rpm)
	var in_redline: bool = limiter_rpm > 0.0 and _display_rpm >= limiter_rpm
	var needle_color: Color = UiTheme.role(&"gauge_needle_redline") if in_redline else UiTheme.role(&"gauge_needle")
	draw_line(_polar(center, radius * 0.34, needle_deg) + Vector2(0, 1), _polar(center, radius * 0.96, needle_deg) + Vector2(0, 1), UiTheme.role(&"hud_shadow"), scale * 2.0 + 2.0, true)
	draw_line(_polar(center, radius * 0.34, needle_deg), _polar(center, radius * 0.96, needle_deg), needle_color, maxf(2.0, scale * 2.0 * 1.1), true)
	if HybridDial.is_hybrid(_gauge_info):
		# Secondary needle: the traction motor on the inner scale (shorter, own colour).
		var motor_max: float = float(_gauge_info.get("motor_dial_max_rpm", 0.0))
		var motor_deg: float = GaugeLogic.clock_deg_for_rpm(_display_motor_rpm, motor_max)
		draw_line(_polar(center, radius * 0.34, motor_deg), _polar(center, radius * 0.60, motor_deg), UiTheme.role(&"gauge_motor"), scale * 2.5, true)

	var gear_radius: float = radius * 0.30
	var engine_state: String = String(_last_pt.get("engine_state", "off"))
	var grind_active: bool = bool(_last_pt.get("grind_active", false))
	var blink_on: bool = fmod(Time.get_ticks_msec() / 1000.0, 0.3) < 0.15
	var gear_text_color: Color = UiTheme.role(&"text")
	if grind_active and blink_on:
		gear_text_color = UiTheme.role(&"gauge_flash")
	elif engine_state == "stalled" or engine_state == "off":
		gear_text_color = UiTheme.role(&"surface_inset_alert")
	# Over the needle's hub, as before the dial split.
	draw_arc(center, gear_radius, 0.0, TAU, 48, accent if themed else UiTheme.faded(&"text_on_scene", 0.69), maxf(1.4, scale * (2.5 if themed else 1.4)), true)
	var gear_text: String = GaugeLogic.gear_label(int(_last_pt.get("gear", 0)))
	if int(_last_pt.get("transmission_kind", 0)) != 0 or bool(_last_pt.get("hybrid_fitted", false)):
		# Automatic / dual-clutch / hybrid: P R N D S M<n> and the running gear after D/S (rg::selector_display decides:
		# a hybrid shows its gear only while the combustion engine is coupled).
		gear_text = str(RgDriverActions.state("transmission", _last_pt, {})["label"])
	_shadow_centered(self, font, center, gear_text, font_size_gear, gear_text_color)

	var fitted_assists: PackedStringArray = _gauge_info.get("fitted_assists", PackedStringArray())
	for i in range(SYSTEM_LAMP_NAMES.size()):
		var lamp_name: String = SYSTEM_LAMP_NAMES[i]
		if lamp_name == "LC":
			# Launch control (assists I4): fitted/state comes from the snapshot, not from the vehicle file; the ABS lamp has no
			# source (no ABS exists) and stays unlit.
			_draw_launch_lamp(font, _polar(center, gear_radius * 1.7, SYSTEM_LAMP_SLOTS_CLOCK_DEG[i]), int(_last_pt.get("launch_lamp", 0)), 6.0 * scale, font_size_lamp)
			continue
		var state: int = GaugeLogic.lamp_state(fitted_assists.has(lamp_name), lamp_name == "TC" and bool(_last_pt.get("assist_traction_control", false)), lamp_name == "TC" and bool(_last_pt.get("traction_control_intervening", false)))
		if state == GaugeLogic.LampState.HIDDEN:
			continue
		_draw_lamp(font, _polar(center, gear_radius * 1.7, SYSTEM_LAMP_SLOTS_CLOCK_DEG[i]), lamp_name, state, 6.0 * scale, font_size_lamp)

	var extra_lamps: Array = _existing_assist_lamp_states()
	var row_y: float = center.y + radius * 1.28
	var row_spacing: float = 62.0 * scale
	var row_start_x: float = center.x - row_spacing * (extra_lamps.size() - 1) * 0.5
	for i in range(extra_lamps.size()):
		var entry: Dictionary = extra_lamps[i]
		_draw_lamp(font, Vector2(row_start_x + i * row_spacing, row_y), entry["name"], entry["state"], 6.0 * scale, font_size_lamp)

	# Drive mode name, bottom right under the dial (right edge of the dial, one line below the lamp row).
	if themed:
		var mode_text: String = DriveModeTheme.label(_last_pt)
		var mode_size: int = int(round(24.0 * scale))
		var mode_w: float = font.get_string_size(mode_text, HORIZONTAL_ALIGNMENT_LEFT, -1, mode_size).x
		draw_string(font, Vector2(center.x + radius * 1.0 - mode_w, row_y + 44.0 * scale), mode_text, HORIZONTAL_ALIGNMENT_LEFT, -1, mode_size, accent)

	var speed_kmh: float = float(_last_pt.get("speedo_kmh", 0.0))
	# The speed is a small figure under the gear (FARM-8: the needle is the engine, the gear is large, km/h small); the GPS speed
	# stays a muted line under it, the limit sign and the readouts below keep the place left of the dial.
	var speed_pos := Vector2(center.x - radius * 1.55, center.y)
	var speed_size: int = int(round(radius * 0.18))
	var speed_text := "%d" % int(round(speed_kmh))
	var speed_w: float = font.get_string_size(speed_text, HORIZONTAL_ALIGNMENT_LEFT, -1, speed_size).x
	var unit_w: float = font.get_string_size("km/h", HORIZONTAL_ALIGNMENT_LEFT, -1, int(round(radius * 0.10))).x
	var speed_x: float = center.x - (speed_w + unit_w + 4.0 * scale) * 0.5
	_shadow_text(self, font, Vector2(speed_x, center.y + radius * 0.58), speed_text, speed_size, UiTheme.role(&"text_on_scene"))
	_shadow_text(self, font, Vector2(speed_x + speed_w + 4.0 * scale, center.y + radius * 0.58), "km/h", int(round(radius * 0.10)), UiTheme.faded(&"text_on_scene", 0.8))
	_shadow_centered(self, font, Vector2(center.x, center.y + radius * 0.74), "GPS %d" % int(round(_gps_kmh)), int(round(radius * 0.09)), UiTheme.faded(&"text_on_scene", 0.62))

	var limit_pos := speed_pos + Vector2(0, font_size_speed * 1.7)
	var limit_radius: float = 24.0 * scale
	draw_circle(limit_pos, limit_radius, UiTheme.role(&"sign_face"))
	draw_arc(limit_pos, limit_radius, 0, TAU, 48, UiTheme.role(&"gauge_redline"), 4.0 * scale, true)
	var limit_text: String = "--"
	if _speed_limit.get("kind", "unknown") == "numeric":
		limit_text = "%d" % int(round(float(_speed_limit.get("kph", 0.0))))
	elif _speed_limit.get("kind", "unknown") == "unrestricted":
		limit_text = "///"
	_draw_centered_text(font, limit_pos, limit_text, int(round(19.0 * scale)), UiTheme.role(&"sign_ink"))
	if _speed_limit.get("conditional", false):
		_draw_centered_text(font, limit_pos + Vector2(limit_radius * 1.5, 0), "?", font_size_speed_unit, UiTheme.role(&"text"))

	# N2O (cars with a kit only): a short word + bottle bar, left of the dial above the speed limit sign.
	NitrousBadge.draw(self, font, center.x - radius * 1.55, center.y - radius * 0.42, _nitrous, int(round(14.0 * scale)), Vector2(110.0 * scale, 6.0 * scale), Time.get_ticks_msec() / 1000.0, &"gauge_lamp_off", &"cluster_track", true)
	# Left of the lamp row, under the speed readout; nothing for a car without a thermal model.
	ThermalReadout.draw_bar(self, font, Vector2(center.x - radius * 1.55, center.y + radius * 1.28), scale, _thermal, blink_on)

	if (int(_last_pt.get("transmission_kind",0)) == 4 or bool(_last_pt.get("hybrid_fitted",false))):
		var ready_text := "READY" if bool(_last_pt.get("electric_ready",false)) else "OFF"
		var ev_text := "%s / %+.0f kW" % [ready_text,float(_last_pt.get("electric_power_kw",0))]
		_draw_centered_text(font,Vector2(center.x-radius*0.6,center.y+radius*1.28),ev_text,int(round(20.0*scale)),accent)
	# Traction battery (rg::battery_hud): SoC in percent plus a small bar under the speed limit sign, amber/red below the configured thresholds.
	HybridDial.draw_battery(self, font, center.x - radius * 1.55, center.y + radius * 1.05, _last_pt, int(round(14.0 * scale)), Vector2(110.0 * scale, 6.0 * scale))
	if bool(_last_pt.get("regen_fitted", false)):
		var regen_on: bool = bool(_last_pt.get("regen_active", false))
		_draw_centered_text(font, Vector2(center.x-radius*.6, center.y+radius*1.58), str(_last_pt.get("regen_label", "")), int(round(13.0*scale)), UiTheme.role(&"gauge_fill") if regen_on else accent)
	if bool(_last_pt.get("fuel_cell_fitted", false)) or bool(_last_pt.get("hybrid_fitted", false)):
		var energy_text := ""
		if bool(_last_pt.get("fuel_cell_fitted", false)):
			energy_text = "H2 %.1f kg / FC %.0f kW" % [float(_last_pt.get("fuel_cell_hydrogen_kg",0)),float(_last_pt.get("fuel_cell_power_kw",0))]
		if bool(_last_pt.get("hybrid_fitted", false)):
			energy_text += " / ICE " + str(_last_pt.get("combustion_state", "Off"))
			if bool(_last_pt.get("hybrid_charging", false)):
				energy_text += " / target %.0f%%" % (100.0*float(_last_pt.get("hybrid_charge_target_soc",.8)))
		_draw_centered_text(font, Vector2(center.x-radius*.6, center.y+radius*1.43), energy_text, int(round(13.0*scale)), accent)
	_draw_pedals(font, vp_size, center, radius, margin, scale)

	var warning: String = ""
	if engine_state == "stalled":
		warning = "ENGINE STALLED - hold Start / K to restart"
	elif engine_state == "off":
		warning = "DRIVE OFF - press K" if (int(_last_pt.get("transmission_kind",0)) == 4 or bool(_last_pt.get("hybrid_fitted",false))) else "IGNITION OFF - hold I"
	elif grind_active:
		warning = "GRIND!"
	var slow_blink_on: bool = fmod(Time.get_ticks_msec() / 1000.0, 1.0) < 0.7
	if warning != "" and (engine_state == "off" or (slow_blink_on if engine_state == "stalled" else blink_on)):
		var banner_pos := Vector2(center.x - radius * 0.5, center.y - radius * 1.35)
		_draw_centered_text(font, banner_pos, warning, int(round(24.0 * scale)), UiTheme.role(&"gauge_needle_redline"))

# Clutch, brake and accelerator as three vertical bars (pedal order, left to right) in the strip between the dial and
# the right screen edge. The bars show the driver's input; the clutch bar's faint fill behind it is how far the
# clutch is actually open (1 - engagement), so an automatic clutch opening without the pedal shows there too.
func _draw_pedals(font: Font, vp_size: Vector2, center: Vector2, radius: float, margin: float, scale: float) -> void:
	if _pedals.is_empty():
		return
	var bar_w: float = 9.0 * scale
	var gap: float = 6.0 * scale
	var height: float = radius * 1.1
	var strip_left: float = vp_size.x - margin
	# Nudged right of the strip's centre and below the dial's centre line (owner request).
	var x0: float = strip_left + (margin - (3.0 * bar_w + 2.0 * gap)) * 0.5 + 8.0 * scale
	var top: float = center.y - height * 0.5 + radius * 0.35
	var font_size: int = int(round(12.0 * scale))
	var auto_open: float = clampf(1.0 - float(_last_pt.get("clutch_engagement", 1.0)), 0.0, 1.0)
	var bars := [
		["C", float(_pedals.get("clutch", 0.0)), UiTheme.role(&"pedal_clutch"), auto_open],
		["B", float(_pedals.get("brake", 0.0)), UiTheme.role(&"pedal_brake"), 0.0],
		["A", float(_pedals.get("throttle", 0.0)), UiTheme.role(&"pedal_throttle"), 0.0],
	]
	for i in range(bars.size()):
		var x: float = x0 + i * (bar_w + gap)
		var frame := Rect2(x, top, bar_w, height)
		draw_rect(frame, UiTheme.faded(&"gauge_track", 0.5), true)
		var ghost: float = float(bars[i][3])
		if ghost > 0.0:
			draw_rect(Rect2(x, top + height * (1.0 - ghost), bar_w, height * ghost), UiTheme.faded(&"pedal_clutch", UiTheme.token(&"state.auto_pedal_fraction")), true)
		var v: float = clampf(float(bars[i][1]), 0.0, 1.0)
		if v > 0.0:
			draw_rect(Rect2(x, top + height * (1.0 - v), bar_w, height * v), bars[i][2], true)
		draw_rect(frame, UiTheme.role(&"gauge_tick_minor"), false, max(1.0, scale))
		_draw_centered_text(font, Vector2(x + bar_w * 0.5, top + height + font_size * 0.9), bars[i][0], font_size, UiTheme.role(&"gauge_tick_minor"))

# The hybrid's inner scale (owner sketch out/owner_hybrid_tach_sketch.png): the traction motor in x1000 rpm on the same sweep as
# the outer ICE dial, small numbers and ticks inside the ICE numbers. Maximum and spacing come from core (rg::tach_scales).
func _draw_inner_scale(canvas: CanvasItem, center: Vector2, radius: float, scale: float, font: Font) -> void:
	var max_rpm: float = float(_gauge_info.get("motor_dial_max_rpm", 0.0))
	var tick_rpm: float = float(_gauge_info.get("motor_dial_tick_rpm", 0.0))
	var font_size: int = int(round(11.0 * scale))
	for rpm: float in HybridDial.inner_ticks(max_rpm, tick_rpm):
		var deg: float = GaugeLogic.clock_deg_for_rpm(rpm, max_rpm)
		canvas.draw_line(_polar(center, radius * 0.60, deg), _polar(center, radius * 0.64, deg), UiTheme.role(&"gauge_motor"), scale * 1.5, true)
		var label := str(int(round(rpm / 1000.0)))
		var text_size: Vector2 = font.get_string_size(label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
		canvas.draw_string(font, _polar(center, radius * 0.52, deg) - Vector2(text_size.x * 0.5, -text_size.y * 0.35), label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, UiTheme.role(&"gauge_motor"))
