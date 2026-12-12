extends CanvasLayer
# game/scripts/hud.gd — debug/diagnostic text HUD (drawing only), adapted from
# physics_sim's adapters/godot/demo/scripts/hud.gd (read-only reference).
# Gear/rpm/speed/assist lamps live in the round gauge (tach_gauge.gd), same
# split as the reference. It reads state through RgSimulation's getters
# (get_mode_state - rg_core's mode framework - and get_streaming_status) and
# the camera director; it decides nothing. A future world-space XR HUD
# replaces this CanvasLayer and reads the same getters.
#
# Expects child Labels "Readout" (top-left text) and "Streaming" (the big
# centred "STREAMING TERRAIN... (n)" line while the terrain gate holds the
# clock), created by main.gd.
#
# tools/smoke_test.ps1 greps the two print() lines below ("sim thread
# running, first observed tick count" and "measured sim tick rate over last
# window") - keep their wording.

# Key help removed (owner 2026-10-06): bindings live in Settings -> Controls (R5b).

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const DriveModeTheme := preload("res://scripts/drive_mode_theme.gd")
const DriverState := preload("res://scripts/driver_state.gd")

@export var simulation_path: NodePath
@export var input_map_path: NodePath
@export var director_path: NodePath
@export var body_visuals_path: NodePath
@export var vehicle_name: String = ""

var _simulation: Node
var _input_map: Node
var _director: Node
var _body_visuals: Node
var _label: Label
var _streaming_label: Label
var _prompt_label: Label
var _message_text: String = ""
var _message_until_ms: int = 0
var _message_color: Color = UiTheme.role(&"text_on_scene")

# Rolling one-second measurement window for the sim's own tick rate,
# independent of Godot's render fps - same technique as the reference file.
var _window_start_s: float = 0.0
var _window_start_ticks: int = 0
var _last_measured_hz: float = 0.0
var _printed_first_tick: bool = false

var _frame_time_sum_us: int = 0
var _frame_time_max_us: int = 0
var _frame_time_count: int = 0
var _last_avg_frame_time_us: float = 0.0
var _last_max_frame_time_us: int = 0

func _ready() -> void:
	_simulation = get_node_or_null(simulation_path)
	_input_map = get_node_or_null(input_map_path)
	_director = get_node_or_null(director_path)
	_body_visuals = get_node_or_null(body_visuals_path)
	_label = get_node("Readout")
	_streaming_label = get_node_or_null("Streaming")
	# Bottom-centre prompt line (on-foot get-in prompt and short refusals).
	_prompt_label = Label.new()
	_prompt_label.name = "Prompt"
	_prompt_label.set_anchors_preset(Control.PRESET_CENTER_BOTTOM)
	_prompt_label.grow_horizontal = Control.GROW_DIRECTION_BOTH
	_prompt_label.grow_vertical = Control.GROW_DIRECTION_BEGIN
	_prompt_label.position.y = -90
	_prompt_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_prompt_label.add_theme_font_size_override("font_size", 26)
	UiTheme.bind_font(_prompt_label, &"text_outline", [&"font_outline_color"])
	_prompt_label.add_theme_constant_override("outline_size", 6)
	_prompt_label.visible = false
	add_child(_prompt_label)
	_window_start_s = Time.get_ticks_msec() / 1000.0
	visibility_changed.connect(_on_visibility_changed)

# The line labels exist only while the HUD is shown: a hidden HUD (menus, after a world unload) leaves the node count
# as it was before the drive (shell_flow_test / garage_test compare it).
func _on_visibility_changed() -> void:
	if visible:
		return
	for line in _line_labels:
		line.queue_free()
	_line_labels.clear()
	_text_updated_s = -1.0

# "ECO / NORMAL / SPORT / RACING / ELECTRIC" for the bits of the modes a car offers.
func _offered_drive_modes(bits: int) -> String:
	var names := PackedStringArray()
	for code in range(5):
		if (bits >> code) & 1 != 0:
			names.append(str(RgAssists.drive_mode_name(code)))
	return " / ".join(names)

func _bar(value01: float, width: int = 20) -> String:
	var v: float = clampf(value01, 0.0, 1.0)
	var filled: int = int(round(v * width))
	return "[" + "#".repeat(filled) + "-".repeat(width - filled) + "]"

# A short message on the prompt line (e.g. a refused get-out), for `seconds`, in `color` (the drive-mode theme colour
# for a drive-mode change, white otherwise).
func show_message(text: String, seconds: float = 3.0, color: Color = UiTheme.role(&"text_on_scene")) -> void:
	_message_text = text
	_message_color = color
	_message_until_ms = Time.get_ticks_msec() + int(seconds * 1000.0)

# The prompt line: a pending message wins, else the on-foot get-in prompt.
func _update_prompt(mode: Dictionary) -> void:
	if _prompt_label == null:
		return
	var text := ""
	var color := UiTheme.role(&"text_on_scene")
	if Time.get_ticks_msec() < _message_until_ms:
		text = _message_text
		color = _message_color
	elif str(mode.get("mode", "")) == "on_foot":
		var ws: Dictionary = _simulation.get_walker_state()
		if ws.is_empty():
			text = "Getting out..."
		elif bool(ws.get("can_enter", false)):
			text = "G / X: get into the car"
		else:
			text = "On foot - car %.0f m away (get within 1.5 m of it to get in)" % maxf(float(ws.get("enter_distance_m", 0.0)), 0.0)
	_prompt_label.text = text
	_prompt_label.add_theme_color_override("font_color", color)
	_prompt_label.visible = text != ""

# A world switch builds a new Session whose tick count restarts at 0.
func reset_tick_window() -> void:
	_window_start_s = Time.get_ticks_msec() / 1000.0
	_window_start_ticks = 0

# One Label per read-out line (perf, 2026-10-15): setting a Label's text re-shapes all of its text, so one ~30-line
# label re-shaped every line 20 times a second although most lines did not change. Each line now has its own child
# Label of "Readout", placed at the line pitch the single label used, and its text is only set when it changed.
var debug_text := false # owner 2026-12-11: the top-left read-out is off by default, Numpad 5 toggles it (main.gd)
var _line_labels: Array[Label] = []
var _line_pitch := 0.0
var _line_colour: Variant = null # the drive-mode tint, or null = the theme's colour

func _set_lines(lines: PackedStringArray) -> void:
	if _line_pitch == 0.0:
		_line_pitch = _label.get_theme_font("font").get_height(_label.get_theme_font_size("font_size")) + _label.get_theme_constant("line_spacing")
	while _line_labels.size() < lines.size():
		var line := Label.new()
		line.position = Vector2(0.0, _line_labels.size() * _line_pitch)
		line.mouse_filter = Control.MOUSE_FILTER_IGNORE
		line.add_theme_font_size_override("font_size", _label.get_theme_font_size("font_size"))
		UiTheme.bind_font(line, &"text_outline", [&"font_outline_color"])
		line.add_theme_constant_override("outline_size", _label.get_theme_constant("outline_size"))
		if _line_colour != null:
			line.add_theme_color_override("font_color", _line_colour)
		_label.add_child(line)
		_line_labels.append(line)
	for i in range(_line_labels.size()):
		var text: String = lines[i] if i < lines.size() else ""
		if _line_labels[i].text != text:
			_line_labels[i].text = text

func _set_line_colour(colour: Variant) -> void:
	if colour == _line_colour:
		return
	_line_colour = colour
	for line in _line_labels:
		if colour == null:
			line.remove_theme_color_override("font_color")
		else:
			line.add_theme_color_override("font_color", colour)

const FrameProbe := preload("res://scripts/frame_probe.gd")
const HUD_TEXT_PERIOD_S := 0.05
var _text_updated_s := -1.0

func _process(_delta: float) -> void:
	var probe_t0 := Time.get_ticks_usec()
	_process_body(_delta)
	FrameProbe.add("hud", Time.get_ticks_usec() - probe_t0)
func _process_body(_delta: float) -> void:
	if _simulation == null:
		return

	var now_s := Time.get_ticks_msec() / 1000.0
	var ticks: int = _simulation.get_step_count()

	if not _printed_first_tick and ticks > 0:
		_printed_first_tick = true
		print("rg_godot HUD: sim thread running, first observed tick count: %d (target rate %.1f Hz)" % [ticks, _simulation.get_tick_rate_hz()])

	var frame_time_us: int = _simulation.consume_adapter_frame_time_us()
	_frame_time_sum_us += frame_time_us
	_frame_time_max_us = max(_frame_time_max_us, frame_time_us)
	_frame_time_count += 1

	if now_s - _window_start_s >= 1.0:
		_last_measured_hz = float(ticks - _window_start_ticks) / (now_s - _window_start_s)
		_window_start_s = now_s
		_window_start_ticks = ticks
		_last_avg_frame_time_us = float(_frame_time_sum_us) / max(_frame_time_count, 1)
		_last_max_frame_time_us = _frame_time_max_us
		_frame_time_sum_us = 0
		_frame_time_max_us = 0
		_frame_time_count = 0
		var rd: Dictionary = _simulation.get_render_diagnostics() # nominal-clock pose sampling counters (cumulative)
		print("rg_godot HUD: measured sim tick rate over last window: %.2f Hz (target %.1f Hz), fps=%.1f, adapter_ms avg=%.3f max=%.3f, render sampled=%d late=%d early=%d stepped=%d" % [
			_last_measured_hz, _simulation.get_tick_rate_hz(), Engine.get_frames_per_second(),
			_last_avg_frame_time_us / 1000.0, _last_max_frame_time_us / 1000.0,
			rd.get("frames_sampled", 0), rd.get("frames_late", 0), rd.get("frames_early", 0), rd.get("frames_stepped", 0)])

	# The debug read-out is ~30 lines of changing numbers: setting Label.text re-shapes all of it, and the mode / streaming
	# / powertrain dictionaries below are copied from native each time. 20 Hz is plenty for text (render stutter, 2026-10-14).
	if now_s - _text_updated_s < HUD_TEXT_PERIOD_S or not visible:
		return
	_text_updated_s = now_s

	var mode: Dictionary = _simulation.get_mode_state()
	var ss: Dictionary = _simulation.get_streaming_status()
	var terrain_mode: bool = bool(ss.get("terrain_mode", false))

	if _streaming_label != null:
		var frozen: bool = terrain_mode and bool(ss.get("frozen", false))
		_streaming_label.visible = frozen
		if frozen:
			_streaming_label.text = "STREAMING TERRAIN... (%d)" % int(ss.get("missing_required", 0))

	_update_prompt(mode)

	_label.visible = debug_text
	if not debug_text:
		return
	var lines := PackedStringArray()
	lines.append("racing_game R9 - mode: %s   world: %s (%s)   car: %s" % [
		mode.get("mode", "?"), mode.get("world_kind", "?"), mode.get("world_phase", "?"), mode.get("vehicle_control", "?")])
	if str(mode.get("mode", "")) == "on_foot":
		var foot: Dictionary = _simulation.get_walker_state()
		if not foot.is_empty():
			lines.append("on foot: speed %.1f m/s  %s%s  car %.1f m away" % [
				Vector2(foot["velocity"].x, foot["velocity"].z).length(),
				"grounded" if bool(foot.get("grounded", false)) else "airborne",
				"  (no ground loaded: holding)" if bool(foot.get("hold", false)) else "",
				float(foot.get("enter_distance_m", 0.0))])
	if str(mode.get("mode", "")) == "fpv_drone":
		var fpv: Dictionary = _simulation.get_fpv_state()
		if not fpv.is_empty():
			lines.append("FPV drone: speed %.1f m/s  height %.1f m  rotor load %.0f%%%s   (WASD move, E/Space up, Q/Ctrl down, arrows yaw/pitch)" % [
				float(fpv.get("speed", 0.0)), float(fpv.get("height_agl_m", 0.0)), 100.0 * float(fpv.get("activity", 0.0)),
				"  (no ground loaded: holding height)" if bool(fpv.get("hold", false)) else ""])
	if str(mode.get("mode", "")) == "drone_follow":
		lines.append("drone target: %s   (N / D-pad right: next target, wheel / PgUp / PgDn: zoom)" % mode.get("drone_target_label", "own car"))
	lines.append(_simulation.get_build_info())
	lines.append("sim tick rate: target %.1f Hz  measured %.2f Hz" % [_simulation.get_tick_rate_hz(), _last_measured_hz])
	lines.append("godot fps: %.1f    adapter main-thread: avg %.3f ms  max %.3f ms" % [
		Engine.get_frames_per_second(), _last_avg_frame_time_us / 1000.0, _last_max_frame_time_us / 1000.0])
	lines.append("sim time: %.2f s   ticks: %d   speed: %.1f km/h" % [
		_simulation.get_sim_time(), ticks, _simulation.get_body_speed_mps("chassis") * 3.6])
	if _body_visuals != null and not bool(_body_visuals.vehicle_model_ok()):
		lines.append("WARNING: car_sedan.glb failed to load - showing placeholder box (see console)")
	if terrain_mode:
		var chunks: int = 0
		var rebases: int = 0
		if _director != null:
			rebases = int(_director.rebase_count)
			if _director.terrain_view != null:
				chunks = int(_director.terrain_view.get_chunk_count())
		lines.append("terrain: L0 %d  missing %d  inflight %d  failed %d  tiles %d  starved %d | freezes %d  frozen ticks %d | falls %d  misses %d | resets %d | chunks %d  rebases %d" % [
			int(ss.get("resident_l0", 0)), int(ss.get("missing_required", 0)), int(ss.get("inflight", 0)),
			int(ss.get("failed", 0)), int(ss.get("resident_tiles", 0)), int(ss.get("starved_tiles", 0)),
			int(ss.get("freeze_count", 0)), int(ss.get("frozen_attempts", 0)), int(ss.get("falls", 0)),
			int(ss.get("fill_misses", 0)), int(ss.get("relocations", 0)), chunks, rebases])
		# G2.5a-grip R-c: per-cell OSM road grip vs. one uniform terrain_surface.
		if bool(ss.get("road_surfaces", false)):
			lines.append("grip: roads (osm_ok=%d osm_fail=%d)" % [int(ss.get("osm_ok", 0)), int(ss.get("osm_fail", 0))])
		else:
			lines.append("grip: uniform %s" % _simulation.get_terrain_surface_name())
	lines.append("")

	if vehicle_name != "" and _simulation.get_vehicle_names().has(vehicle_name):
		if _input_map != null and bool(mode.get("driving_inputs_live", false)):
			# Read back the value actually sent to the sim THIS frame
			# (RgSimulation.get_control, main.gd's own set_control channel
			# names) rather than input_map.gd's raw device reading: while
			# main.scripted_controls drives the car (drive_smoke.gd/
			# drive_tour.gd), main.gd._forward_driving sends the scripted
			# values instead of input_map's, and input_map's own getters would
			# then read 0/stale here even though a different value is being
			# driven into the sim - see carvis brief 2026-09-27's steering
			# proof shot fix.
			var steer: float = _simulation.get_control("steer")
			var throttle: float = _simulation.get_control("throttle")
			var brake: float = _simulation.get_control("brake")
			var handbrake: float = _simulation.get_control("handbrake")
			var clutch: float = _simulation.get_control("clutch")
			lines.append("steer     %+.2f %s" % [steer, _bar((steer + 1.0) * 0.5)])
			lines.append("throttle  %5.2f %s" % [throttle, _bar(throttle)])
			lines.append("brake     %5.2f %s" % [brake, _bar(brake)])
			# The clutch channel is the driver's pedal only; the auto-clutch opens the clutch without touching it, so
			# the effective engagement (min of pedal curve and auto-clutch, from the powertrain snapshot) is shown too.
			var hud_pt: Dictionary = _simulation.get_vehicle_powertrain(vehicle_name)
			var engagement: float = float(hud_pt.get("clutch_engagement", 1.0))
			var auto_tag: String = " (auto)" if bool(hud_pt.get("assist_auto_clutch", false)) and 1.0 - engagement > clutch + 0.01 else ""
			lines.append("clutch    %5.2f %s  engaged %4.2f%s" % [clutch, _bar(clutch), engagement, auto_tag])
			lines.append("handbrake %5.2f   ignition %s  auto-shift %s" % [
				handbrake,
				"on" if _input_map.get_ignition() else "off", "on" if _input_map.get_auto_shift() else "off"])
		else:
			lines.append("car unattended: brakes held, clutch pressed")
		lines.append("")
		var aero: Dictionary = _simulation.get_aero_state()
		if bool(aero.get("enabled",false)):
			lines.append("aero: air %.0f km/h | drag %.0f N | downforce %.0f N | front %s | wing %+.1f deg | fan %.1f kW" % [float(aero.airspeed_m_s)*3.6,float(aero.drag_n),float(aero.downforce_n),("%.0f%%" % (float(aero.front_balance)*100.0)) if absf(float(aero.downforce_n)) >= 50.0 else "-",float(aero.wing_pitch_offset_deg),float(aero.fan_power_w)/1000.0])
		# Driver assists (physics_sim assist unit): the traction-control mode that runs (F4 cycles the offered modes) and
		# the rear-wing automation (H toggles it); a line only appears for a car that has the part.
		var assist_pt: Dictionary = _simulation.get_vehicle_powertrain(vehicle_name)
		var controls: Dictionary = DriverState.read(_simulation,assist_pt)
		if bool(controls["tc"]["fitted"]) or bool(controls["aero"]["fitted"]):
			var assist_line := ""
			if bool(controls["tc"]["fitted"]):
				assist_line += "traction control %s%s (F4)" % [str(controls["tc"]["label"]), " - intervening" if bool(controls["tc"]["blink"]) else ""]
			if bool(controls["aero"]["fitted"]):
				if assist_line != "":
					assist_line += "   "
				assist_line += "aero automation %s (H)" % (("on, wing target %+.0f deg" % float(controls["aero"]["aero_target_deg"])) if bool(controls["aero"]["value"]) else "off")
			lines.append(assist_line)
		# Stability aids (physics_sim assist unit ABS / ESC) and the electronic parking brake, each only on a car that has it.
		var safety := PackedStringArray()
		if bool(controls["abs"]["fitted"]):
			safety.append(str(controls["abs"]["label"]))
		if bool(controls["esc"]["fitted"]):
			safety.append(str(controls["esc"]["label"]))
		if bool(controls["epb"]["fitted"]):
			safety.append(str(controls["epb"]["label"]) if str(controls["epb"]["label"]) != "" else "EPB released")
		if bool(controls["check_engine"]["active"]):
			safety.append(str(controls["check_engine"]["label"])) # amber lamp: the damage changes what the physics does
		if not safety.is_empty():
			lines.append("   ".join(safety))
		# Headlamp switch (O cycles auto / on / off): "AUTO", "AUTO LIGHTS", "LIGHTS", "MAIN BEAM" or off.
		var lamp_label := str(controls["lights"]["label"])
		lines.append("headlamps %s (O: auto / on / off)" % (lamp_label if lamp_label != "" else "OFF"))
		# Drive mode (assists I7, M cycles the offered modes): the mode that runs, in its theme colour; launch control
		# state when the car has one. The whole readout takes a light tint of the mode colour.
		var themed_readout := false
		if bool(controls["dm"]["fitted"]):
			var dm_bits := int(assist_pt.get("drive_modes_available_bits", 0))
			lines.append("drive mode %s (M%s)   offered: %s" % [str(controls["dm"]["label"]), ", U: electric" if (dm_bits >> 4) & 1 != 0 else "", _offered_drive_modes(dm_bits)])
			_set_line_colour(DriveModeTheme.accent_state(controls["dm"], UiTheme.role(&"text_on_scene")).lerp(UiTheme.role(&"text_on_scene"), UiTheme.token(&"state.readout_tint")))
			themed_readout = true
		if not themed_readout:
			_set_line_colour(null)
		# One-pedal B (EV, or a hybrid in Eco / Electric mode): shift up from D selects it. Numbers come from physics_sim (snapshot).
		if bool(assist_pt.get("b_mode_available", false)):
			if bool(assist_pt.get("b_mode_active", false)):
				lines.append("B one-pedal: regen up to %.0f kW, drive up to %.0f kW, coasts at pedal %.0f%%%s" % [float(assist_pt.get("b_regen_capacity_kw", 0.0)), float(assist_pt.get("b_drive_capacity_kw", 0.0)), 100.0 * float(assist_pt.get("b_zero_power_pedal", 0.0)), "   (hold)" if float(assist_pt.get("b_hold_level", 0.0)) > 0.0 else ""])
			else:
				lines.append("B one-pedal available (shift up from D)")
		if bool(controls["lc"]["fitted"]):
			lines.append("launch control: %s" % str(controls["lc"]["label"]))
		# Nitrous (physics_sim N2O): only a car with a kit (car_sedan_gen_n2o, car_hyper_n2o) has this line.
		var n2o: Dictionary = _simulation.get_vehicle_nitrous(vehicle_name)
		if bool(n2o.get("present", false)):
			var n2o_state: String = str(n2o.get("state", "off"))
			var n2o_line := "nitrous %s (N key / pad Y: arm)   bottle %.2f/%.2f kg  %.0f bar   N2O %.0f g/s  kit fuel %.0f g/s" % [
				n2o_state, float(n2o.get("bottle_kg", 0.0)), float(n2o.get("capacity_kg", 0.0)), float(n2o.get("bottle_bar", 0.0)),
				float(n2o.get("flow_g_s", 0.0)), float(n2o.get("kit_fuel_g_s", 0.0))]
			if bool(n2o.get("spraying", false)):
				n2o_line += "   charge %.0f K  lambda %.2f  retard %.1f deg" % [
					float(n2o.get("charge_temperature_k", 0.0)), float(n2o.get("lambda_combined", 0.0)), float(n2o.get("retard_deg", 0.0))]
			if str(n2o.get("cut_reason", "")) != "":
				n2o_line += "   safety cut: %s" % str(n2o.get("cut_reason", ""))
			lines.append(n2o_line)
		# Damage model (rg/damage.h): one warning line while a part is worn ("DAMAGE: Radiator 62 % ... - repair: pause menu or garage",
		# "ENGINE SEIZED (Crank bearings) - ..."); none while difficulty.mechanical_damage is off.
		if _simulation.has_method("get_damage_state"):
			var damage: Dictionary = _simulation.get_damage_state()
			var damage_line := str(damage.get("warning", ""))
			if damage_line != "":
				lines.append(damage_line)
		var truck: Dictionary = _simulation.get_npc_truck_state()
		lines.append("T: truck ahead | Shift+T: remove | %s | %.0f km/h" % [str(truck.get("message", "")), float(truck.get("speed_kph", 0))])
		if bool(truck.get("active", false)):
			lines.append("Draft: body dynamic pressure %.0f%% of undisturbed airflow" % (float(aero.get("wake_factor", 1.0)) * 100.0))
		# Towing (rg/trailer.h): the keys, what the trailer is doing and the advice lines the ratings produce.
		if _simulation.has_method("get_trailer_state"):
			var trailer: Dictionary = _simulation.get_trailer_state()
			if bool(trailer.get("enabled", false)):
				lines.append_array(_trailer_lines(trailer))
		var wheel_count: int = _simulation.get_vehicle_wheel_count(vehicle_name)
		lines.append("wheel  load(N)  slip_ratio  slip_angle(deg)  surface")
		for i in range(wheel_count):
			var wname: String = _simulation.get_wheel_name(vehicle_name, i)
			var load_n: float = _simulation.get_wheel_load_n(vehicle_name, i)
			var slip_ratio: float = _simulation.get_wheel_slip_ratio(vehicle_name, i)
			var slip_angle_deg: float = rad_to_deg(_simulation.get_wheel_slip_angle(vehicle_name, i))
			var surface: String = _simulation.get_wheel_surface_name(vehicle_name, i)
			if surface == "":
				surface = "?"
			lines.append("%-5s  %7.0f     %+.3f          %+6.2f          %s" % [wname, load_n, slip_ratio, slip_angle_deg, surface])
	else:
		lines.append("(no vehicle spawned)")

	_set_lines(lines)

# The towing lines of the debug readout (get_trailer_state). Plain text from rg_core's numbers: the hook-up verdict,
# the coupled loads and the configured advice sentences (data/trailers/trailers.json).
func _trailer_lines(t: Dictionary) -> PackedStringArray:
	var out := PackedStringArray()
	var keys := "F6: hook up / unhook | F7: trailer (Shift: remove)"
	if not bool(t.get("present", false)):
		out.append("%s | no trailer | %s" % [keys, str(t.get("message", ""))])
		return out
	var state := str(t.get("state", "none"))
	if state == "coupled":
		out.append("%s | COUPLED %s (%s, %.0f kg)" % [keys, str(t.get("kind", "")), str(t.get("load", "")), float(t.get("mass_kg", 0.0))])
		out.append("hitch %.1f kN of %.1f kN | tongue %.0f N | trailer brake %.0f %% | articulation yaw %+.1f pitch %+.1f roll %+.1f deg | socket error %.1f mm" % [
			float(t.get("hitch_force_n", 0.0)) * 0.001, float(t.get("break_force_n", 0.0)) * 0.001, float(t.get("tongue_load_n", 0.0)),
			float(t.get("tow_brake", 0.0)) * 100.0, float(t.get("yaw_deg", 0.0)), float(t.get("pitch_deg", 0.0)), float(t.get("roll_deg", 0.0)),
			float(t.get("socket_error_m", 0.0)) * 1000.0])
	else:
		out.append("%s | standing trailer %s (%s) | hook-up: %.1f m, %s" % [keys, str(t.get("kind", "")), str(t.get("load", "")),
			float(t.get("hookup_distance_m", 0.0)), str(t.get("hookup_verdict", ""))])
	for finding in t.get("findings", []):
		out.append("TOWING: %s" % str(finding))
	var message := str(t.get("message", ""))
	if message != "":
		out.append("trailer: %s" % message)
	return out
