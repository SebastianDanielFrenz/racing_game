extends CanvasLayer
# game/scripts/telemetry_overlay.gd - the optional telemetry overlay (RACE-12 / RACE-13 / RACE-14: General, Tyres, Suspension; Engine),
# a see-through full-screen layout (about 5 % margins, light tint) in the spirit of a racing-game telemetry screen.
# It only DRAWS: every number comes from RgSimulation.get_telemetry (rg/telemetry_model.h, filled from the published tick),
# and a key the dictionary does not have means the car or the physics does not provide it, so the row is not shown.
# Off by default; while off the layer is hidden and set_process(false): no model fill, no UI update.
# main.gd owns the switch (key, pad button, setting) and the persisted tab; this script keeps no state of its own beyond them.

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const UiWordTabs := preload("res://scripts/ui/ui_word_tabs.gd")

signal tab_changed(tab: int)

const REFRESH_S := 0.05
const MPS_TO_KMH := 3.6
const MARGIN := 0.05            # share of the screen left free on every side
const TINT_ALPHA := 0.45        # x the scrim role's alpha (about 0.3 overall): road and car stay clearly visible
const G_FULL := 1.5             # the outer ring of the g circle, in g (presentation)
const TEMP_COLD_C := 40.0       # presentation colour range of the temperature strip: cold (info) ... hot (danger)
const TEMP_HOT_C := 110.0
const TREAD_LEGAL_MM := 1.6     # the tread bar is the usable tread: new (full, green) ... legal minimum (empty, red)
const TREAD_NEW_MM := 8.0       # presentation colour range of the tread strip: full (good) ... worn (danger)
const CELL_W := 92.0
const RATE_WINDOW_S := 0.1      # the losses' power is the energy change over this much sim time (owner: no visible smoothing)
const ENGINE_REFRESH_S := REFRESH_S   # the Engine tab updates like the other tabs (20 Hz)
const LOSS_GROUPS := [["fuel", "Fuel"], ["engine", "Engine"], ["driveline", "Driveline"], ["tyres", "Tyres"], ["brakes", "Brakes"], ["electric", "Electric"], ["output", "Output"]]
const SPLIT_ROLES := [&"danger", &"warning", &"info", &"text_on_scene", &"gauge_fill"] # presentation colours of the split bar

# The three-cell strip: a flat colour per zone (inner / middle / outer, or one cell), set by the overlay.
class Zones extends Control:
	var colours := PackedColorArray(): set = _set_colours
	func _init() -> void:
		custom_minimum_size = Vector2(60.0, 9.0)
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _set_colours(value: PackedColorArray) -> void:
		colours = value
		queue_redraw()
	func _draw() -> void:
		var n := colours.size()
		if n == 0:
			return
		var gap := 3.0
		var w := (size.x - gap * float(n - 1)) / float(n)
		for i in range(n):
			draw_rect(Rect2(Vector2(float(i) * (w + gap), 0.0), Vector2(w, size.y)), colours[i])

# A stacked bar: segments of the given fractions (summing to <= 1) in the given colours, the rest left as the track.
class StackBar extends Control:
	const SbTheme := preload("res://scripts/ui/ui_theme.gd")
	var fractions := PackedFloat32Array(): set = _set_fractions
	var roles: Array = []
	func _init(minimum_width: float = 200.0) -> void:
		custom_minimum_size = Vector2(minimum_width, 14.0)
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _ready() -> void:
		SbTheme.follow(self)
	func _set_fractions(value: PackedFloat32Array) -> void:
		fractions = value
		queue_redraw()
	func _draw() -> void:
		draw_rect(Rect2(Vector2.ZERO, size), SbTheme.role(&"gauge_track"))
		var x := 0.0
		for i in range(fractions.size()):
			var w := size.x * clampf(fractions[i], 0.0, 1.0)
			if w > 0.0 and x < size.x:
				draw_rect(Rect2(Vector2(x, 0.0), Vector2(minf(w, size.x - x), size.y)), SbTheme.role(roles[i % roles.size()]))
			x += w

# The g circle: a dot at the car-frame acceleration (screen right = car right, up = forward acceleration).
class GCircle extends Control:
	const GTheme := preload("res://scripts/ui/ui_theme.gd")
	var lat_g := 0.0
	var long_g := 0.0
	var full_g := 1.5
	func _init(diameter: float = 96.0) -> void:
		custom_minimum_size = Vector2(diameter, diameter)
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _ready() -> void:
		GTheme.follow(self)
	func set_g(lateral: float, longitudinal: float) -> void:
		if not (is_equal_approx(lateral, lat_g) and is_equal_approx(longitudinal, long_g)):
			lat_g = lateral
			long_g = longitudinal
			queue_redraw()
	func _draw() -> void:
		var c := size * 0.5
		var r := minf(size.x, size.y) * 0.5 - 3.0
		var track: Color = GTheme.role(&"text_on_scene")
		track.a = 0.55
		var faint := track
		faint.a = 0.3
		draw_arc(c, r, 0.0, TAU, 48, track, 2.0, true)
		draw_arc(c, r * 0.5, 0.0, TAU, 32, faint, 1.0, true)
		draw_line(c - Vector2(r, 0.0), c + Vector2(r, 0.0), faint, 1.0)
		draw_line(c - Vector2(0.0, r), c + Vector2(0.0, r), faint, 1.0)
		var offset := Vector2(-lat_g, -long_g) / full_g * r
		if offset.length() > r:
			offset = offset.normalized() * r
		draw_circle(c + offset, 5.0, GTheme.role(&"gauge_fill"))

class Bar extends Control:
	const BarTheme := preload("res://scripts/ui/ui_theme.gd")
	var fraction := 0.0: set = _set_fraction
	var fill_role: StringName = &"gauge_fill"
	func _init(minimum_width: float = 64.0) -> void:
		custom_minimum_size = Vector2(minimum_width, BarTheme.token(&"space.s"))
		size_flags_vertical = Control.SIZE_SHRINK_CENTER
		mouse_filter = Control.MOUSE_FILTER_IGNORE
	func _ready() -> void:
		BarTheme.follow(self)
	func _set_fraction(value: float) -> void:
		if not is_equal_approx(value, fraction):
			fraction = value
			queue_redraw()
	func _draw() -> void:
		draw_rect(Rect2(Vector2.ZERO, size), BarTheme.role(&"gauge_track"))
		var width := size.x * clampf(fraction, 0.0, 1.0)
		if width > 0.0:
			draw_rect(Rect2(Vector2.ZERO, Vector2(width, size.y)), health_color(fraction) if fill_role == &"health" else BarTheme.role(fill_role))
	# Part health 1 -> 0: green -> yellow -> red, interpolated from the exact value (the theme's good/warning/danger roles).
	static func health_color(h: float) -> Color:
		h = clampf(h, 0.0, 1.0)
		if h >= 0.5:
			return BarTheme.role(&"warning").lerp(BarTheme.role(&"good"), (h - 0.5) * 2.0)
		return BarTheme.role(&"danger").lerp(BarTheme.role(&"warning"), h * 2.0)

var simulation: Node
var vehicle_name := ""
var enabled := false: set = _set_enabled         # the player's switch
var screen_visible := true: set = _set_screen    # false on menus, loading
var tab := 0

var _tint: ColorRect
var _root: MarginContainer
var _tabs: UiWordTabs
var _body: Control
var _scroll: ScrollContainer # only for screens lower than the layout needs (below 720p logical)
var _signature := ""
var _cells: Dictionary = {}  # key -> {"label": Label, "bar": Bar or null, "role": StringName}
var _zone_nodes: Dictionary = {} # key -> Zones
var _gcircle: GCircle
var _accum := REFRESH_S
var _samples: Array = []     # Engine tab: [{t, e: {ledger id: joules}}], the last RATE_WINDOW_S of sim time
var _stack: StackBar

func _ready() -> void:
	layer = 25 # above the HUD, minimap and dials
	_tint = ColorRect.new()
	_tint.mouse_filter = Control.MOUSE_FILTER_IGNORE
	UiTheme.bind(_tint, &"color", &"surface_scrim")
	_tint.modulate.a = TINT_ALPHA
	_tint.visible = false # FARM-8: no box behind the numbers, they stand on the world with the HUD shadow
	add_child(_tint)
	_root = MarginContainer.new()
	_root.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(_root)
	var page := VBoxContainer.new()
	page.mouse_filter = Control.MOUSE_FILTER_IGNORE
	page.add_theme_constant_override(&"separation", 0)
	_root.add_child(page)
	var top := CenterContainer.new() # tab bar across the top centre
	top.mouse_filter = Control.MOUSE_FILTER_IGNORE
	page.add_child(top)
	_tabs = UiWordTabs.new()
	_tabs.mouse_filter = Control.MOUSE_FILTER_IGNORE
	top.add_child(_tabs)
	var names: PackedStringArray = simulation.get_telemetry_tab_names() if simulation != null else PackedStringArray(["General", "Tyres", "Suspension", "Engine"])
	for i in range(names.size()):
		var button := _tabs.add_tab(StringName("tab%d" % i), null, names[i])
		button.mouse_filter = Control.MOUSE_FILTER_IGNORE
		button.focus_mode = Control.FOCUS_NONE
	_tabs.select(StringName("tab%d" % tab))
	_scroll = ScrollContainer.new()
	_scroll.mouse_filter = Control.MOUSE_FILTER_PASS
	_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	_scroll.vertical_scroll_mode = ScrollContainer.SCROLL_MODE_AUTO
	_scroll.size_flags_vertical = Control.SIZE_EXPAND_FILL
	page.add_child(_scroll)
	_body = VBoxContainer.new()
	_body.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_body.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_body.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_scroll.add_child(_body)
	get_viewport().size_changed.connect(_fit)
	_fit()
	_apply_active()

# About 5 % margin on every side, tint behind it.
func _fit() -> void:
	var size := get_viewport().get_visible_rect().size
	var mx := roundf(size.x * MARGIN)
	var my := roundf(size.y * MARGIN)
	_tint.position = Vector2(mx, my)
	_tint.size = size - Vector2(mx, my) * 2.0
	_root.position = _tint.position
	_root.size = _tint.size
	for side in ["left", "right", "top", "bottom"]:
		_root.add_theme_constant_override("margin_" + side, int(UiTheme.token(&"space.xs")))

func _set_enabled(value: bool) -> void:
	enabled = value
	_apply_active()

func _set_screen(value: bool) -> void:
	screen_visible = value
	_apply_active()

func _apply_active() -> void:
	var on := enabled and screen_visible
	visible = on
	set_process(on)
	_hide_debug_text(on)
	if on:
		_accum = REFRESH_S # refresh at once
		_signature = ""

# The old top-left debug text would sit under the overlay: hidden while the overlay is open.
func _hide_debug_text(on: bool) -> void:
	var readout := get_node_or_null("../Hud/Readout")
	if readout is CanvasItem:
		readout.visible = not on

# The tab follows the persisted value; the tab strip shows it.
func set_tab(index: int) -> void:
	if simulation != null:
		index = int(simulation.step_telemetry_tab(index, 0))
	if index == tab and _tabs != null and _tabs.selected == StringName("tab%d" % index):
		return
	tab = index
	if _tabs != null:
		_tabs.select(StringName("tab%d" % tab))
	_signature = ""
	_accum = REFRESH_S

func step_tab(delta: int) -> void:
	set_tab(int(simulation.step_telemetry_tab(tab, delta)))
	tab_changed.emit(tab)

func _process(delta: float) -> void:
	_accum += delta
	if _accum < (ENGINE_REFRESH_S if tab == 3 else REFRESH_S):
		return
	_accum = 0.0
	refresh()

func refresh() -> void:
	if simulation == null:
		return
	_hide_debug_text(true)
	var d: Dictionary = simulation.get_telemetry(vehicle_name)
	if not bool(d.get("valid", false)):
		_clear()
		return
	match tab:
		0:
			_show_general(d)
		1:
			_show_wheels(d, true)
		3:
			_show_engine(d)
		_:
			_show_wheels(d, false)

# ---- formatting (no physics: units and labels) ------------------------------------------------------------------------

func _kmh(mps: float) -> String:
	return _n(mps * MPS_TO_KMH, 0, " km/h")

# One number, rounded to `decimals`, never "-0" (rg::telemetry_format_number, unit-tested); `plus` shows a sign.
func _n(v, decimals: int, suffix: String, plus := false) -> String:
	var text: String = simulation.format_number(float(v), decimals, plus) if simulation != null else String.num(float(v), decimals)
	return text + suffix

func _pct(unit: float) -> String:
	return _n((unit * 100.0), 0, " %")

static func _gear_text(gear: int) -> String:
	if gear < 0:
		return "R"
	return "N" if gear == 0 else str(gear)

func _steer_text(value: float) -> String:
	# The steer channel is ISO 8855: positive = left.
	if absf(value) < 0.005:
		return "0 %"
	return "%s %s" % ["L" if value > 0.0 else "R", _n(absf(value) * 100.0, 0, " %")]

# ---- General ----------------------------------------------------------------------------------------------------------

func _show_general(d: Dictionary) -> void:
	var left: Array = []
	var right: Array = []
	var strip: Array = []
	left.append(_sec("Speed"))
	if d.has("speedo_mps"): left.append(_row("speedo", "Speedo", _kmh(d["speedo_mps"]), -1.0, &"", &"text_on_scene", true))
	if d.has("gps_mps"): left.append(_row("gps", "GPS", _kmh(d["gps_mps"])))
	if d.has("airspeed_mps"): left.append(_row("air", "Air", _kmh(d["airspeed_mps"])))
	if d.has("accel_long_g"): left.append(_row("g_long", "Long. accel", _n(d["accel_long_g"], 2, " g", true)))
	if d.has("accel_lat_g"): left.append(_row("g_lat", "Lat. accel", _n(d["accel_lat_g"], 2, " g", true)))
	var raw: Dictionary = d["raw"]
	left.append(_sec("Inputs"))
	left.append(_row("in_throttle", "Throttle pedal", _pct(raw["throttle"]), raw["throttle"], &"pedal_throttle"))
	if d.has("throttle_command"): left.append(_row("throttle_command", "Throttle command", _pct(d["throttle_command"]), d["throttle_command"], &"pedal_throttle"))
	if d.has("engine_load"): left.append(_row("engine_load", "Charge fired", _pct(d["engine_load"]), d["engine_load"], &"pedal_throttle"))
	left.append(_row("in_brake", "Brake pedal", _pct(raw["brake"]), raw["brake"], &"pedal_brake"))
	left.append(_row("in_clutch", "Clutch pedal", _pct(raw["clutch"]), raw["clutch"], &"pedal_clutch"))
	if d.has("clutch_engaged"): left.append(_row("clutch_engaged", "Clutch engaged", _pct(d["clutch_engaged"]), d["clutch_engaged"], &"pedal_clutch"))
	left.append(_row("in_handbrake", "Handbrake", _pct(raw["handbrake"]), raw["handbrake"], &"gauge_fill"))
	left.append(_row("in_steer", "Steering", _steer_text(raw["steer"])))
	for a: Dictionary in d["assists"]:
		var state := int(a["state"])
		var word := "off" if state <= 1 else ("on" if state == 2 else "active")
		var role: StringName = &"text_on_scene" if state <= 1 else (&"good_text" if state == 2 else &"warning_text")
		strip.append(_row("assist_" + str(a["id"]), str(a["label"]), word, -1.0, &"", role))
	right.append(_sec("Powertrain"))
	if d.has("rpm"): right.append(_row("rpm", "Engine", _n(d["rpm"], 0, " rpm")))
	if d.has("gear"): right.append(_row("gear", "Gear", _gear_text(int(d["gear"]))))
	if d.has("crank_power_w"): right.append(_row("power", "Crank power", _n((float(d["crank_power_w"]) / 1000.0), 0, " kW")))
	if d.has("crank_power_instant_w"): right.append(_row("power_instant", "Crank power (instant)", _n((float(d["crank_power_instant_w"]) / 1000.0), 0, " kW")))
	if d.has("crank_torque_nm"): right.append(_row("crank_torque", "Crank torque", _n(d["crank_torque_nm"], 0, " Nm")))
	if d.has("boost_bar"): right.append(_row("boost", "Boost", _n(d["boost_bar"], 2, " bar")))
	if d.has("fuel_flow_g_s"): right.append(_row("fuel_flow", "Fuel flow", _n(d["fuel_flow_g_s"], 1, " g/s")))
	if d.has("fuel_kg"): right.append(_row("fuel_kg", "Fuel", _n(d["fuel_kg"], 1, " kg")))
	if d.has("motor_rpm"): right.append(_row("motor_rpm", "Motor", _n(d["motor_rpm"], 0, " rpm")))
	if d.has("motor_torque_nm"): right.append(_row("motor_torque", "Motor torque", _n(d["motor_torque_nm"], 0, " Nm")))
	if d.has("electric_power_w"): right.append(_row("electric_power", "Electric power", _n((float(d["electric_power_w"]) / 1000.0), 0, " kW")))
	if d.has("battery_soc"): right.append(_row("battery", "Battery", _pct(d["battery_soc"]), d["battery_soc"], &"gauge_fill"))
	if d.has("drive_mode"): right.append(_row("drive_mode", "Drive mode", str(d["drive_mode"])))
	if d.has("coolant_c"): right.append(_row("coolant", "Coolant", _n(d["coolant_c"], 0, " C")))
	if d.has("oil_c"): right.append(_row("oil", "Oil", _n(d["oil_c"], 0, " C")))
	var with_g := d.has("accel_lat_g") and d.has("accel_long_g")
	var sig := "g%s" % ("1" if with_g else "0")
	for col: Array in [left, right, strip]:
		for item: Dictionary in col:
			sig += "|" + str(item["key"])
	if sig != _signature:
		_free_body()
		_signature = sig
		_build_general(left, right, strip, with_g)
	for col: Array in [left, right, strip]:
		for item: Dictionary in col:
			if not item.has("section"):
				_put(str(item["key"]), str(item["text"]), item["role"], float(item["bar"]))
	if with_g and _gcircle != null:
		_gcircle.set_g(float(d["accel_lat_g"]), float(d["accel_long_g"]))

func _build_general(left: Array, right: Array, strip: Array, with_g: bool) -> void:
	var cols := HBoxContainer.new()
	cols.mouse_filter = Control.MOUSE_FILTER_IGNORE
	cols.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_body.add_child(cols)
	cols.add_child(_column(left))
	var gap := Control.new()
	gap.mouse_filter = Control.MOUSE_FILTER_IGNORE
	gap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cols.add_child(gap)
	var rbox := _column(right)
	if with_g:
		rbox.add_child(_text("Acceleration", &"type.lead", false))
		_gcircle = GCircle.new(UiTheme.token(&"space.xxl") * 3.0)
		_gcircle.full_g = G_FULL
		rbox.add_child(_gcircle)
	cols.add_child(rbox)
	if not strip.is_empty(): # assists in a strip along the bottom
		var flow := HFlowContainer.new()
		flow.mouse_filter = Control.MOUSE_FILTER_IGNORE
		flow.add_theme_constant_override(&"h_separation", int(UiTheme.token(&"space.xl")))
		flow.add_child(_text("Assists", &"type.small", true))
		for item: Dictionary in strip:
			var pair := HBoxContainer.new()
			pair.mouse_filter = Control.MOUSE_FILTER_IGNORE
			pair.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.xs")))
			pair.add_child(_text(str(item["label"]), &"type.small", true))
			var value := _text("", &"type.small")
			pair.add_child(value)
			_cells[item["key"]] = {"label": value, "bar": null, "role": &"text_on_scene"}
			flow.add_child(pair)
		_body.add_child(flow)

func _column(items: Array) -> VBoxContainer:
	var box := VBoxContainer.new()
	box.mouse_filter = Control.MOUSE_FILTER_IGNORE
	box.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.hair")))
	for item: Dictionary in items:
		if item.has("section"):
			box.add_child(_text(str(item["section"]), &"type.lead", false))
			continue
		var line := HBoxContainer.new()
		line.mouse_filter = Control.MOUSE_FILTER_IGNORE
		line.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.s")))
		var name_label := _text(str(item["label"]), &"type.small", true)
		name_label.custom_minimum_size.x = UiTheme.token(&"space.xxl") * 3.9
		line.add_child(name_label)
		var bar: Bar = null
		if float(item["bar"]) >= 0.0:
			bar = Bar.new(UiTheme.token(&"space.xxl") * 1.5)
			bar.fill_role = item["bar_role"] if item["bar_role"] != &"" else &"gauge_fill"
			line.add_child(bar)
		var value_label := _text("", &"type.display" if item.get("big", false) else &"type.small")
		value_label.custom_minimum_size.x = UiTheme.token(&"space.xxl") * 2.5
		value_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
		line.add_child(value_label)
		box.add_child(line)
		_cells[item["key"]] = {"label": value_label, "bar": bar, "role": &"text_on_scene"}
	return box

# ---- Engine -----------------------------------------------------------------------------------------------------------
# Three columns: where the energy goes (power over the last second and energy since the car was created, per ledger line,
# grouped), the fuel-to-wheel split (stacked bar of the fuel energy), and temperatures / wear. Every number is the physics'
# own (RgSimulation.get_telemetry "engine"; wear from get_damage_state and the wheels); a line the car has no model for is
# not shown, and a missing model is named "none fitted". The only arithmetic here is the rate = energy change / sim time.

func _energy_text(j: float) -> String:
	var a := absf(j)
	if a >= 1.0e9: return _n(j / 1.0e9, 2, " GJ")
	if a >= 1.0e6: return _n(j / 1.0e6, 1, " MJ")
	if a >= 1.0e3: return _n(j / 1.0e3, 1, " kJ")
	return _n(j, 0, " J")

func _record_energy(g: Dictionary) -> Dictionary:
	var t := float(g["sim_time_s"])
	var e := {}
	for row: Dictionary in g["ledger"]:
		e[str(row["id"])] = float(row["energy_j"])
	if not _samples.is_empty() and t < float(_samples[-1]["t"]):
		_samples.clear() # the world was reset
	_samples.append({"t": t, "e": e})
	while _samples.size() > 2 and t - float(_samples[1]["t"]) >= RATE_WINDOW_S:
		_samples.pop_front()
	return e

# kW of one ledger line over the window; NAN until two samples exist.
func _rate_kw(id: String) -> float:
	if _samples.size() < 2:
		return NAN
	var a: Dictionary = _samples[0]
	var b: Dictionary = _samples[-1]
	var dt := float(b["t"]) - float(a["t"])
	if dt < 0.05 or not a["e"].has(id) or not b["e"].has(id):
		return NAN
	return (float(b["e"][id]) - float(a["e"][id])) / dt / 1000.0

func _kw_text(kw: float) -> String:
	return "-" if is_nan(kw) else _n(kw, 1, " kW")

func _show_engine(d: Dictionary) -> void:
	if not d.has("engine"):
		_samples.clear()
		_clear()
		return
	var g: Dictionary = d["engine"]
	var energy := _record_energy(g)
	var losses: Array = []
	for grp: Array in LOSS_GROUPS:
		var first := true
		for row: Dictionary in g["ledger"]:
			if str(row["group"]) != grp[0]:
				continue
			if first:
				losses.append(_sec(str(grp[1])))
				first = false
			var id := str(row["id"])
			losses.append(_row("l_" + id, str(row["label"]), "%s   %s" % [_kw_text(_rate_kw(id)), _energy_text(float(row["energy_j"]))]))
	if g.has("drag_power_w"):
		losses.append(_sec("Aero"))
		losses.append(_row("l_drag", "Drag", _n(float(g["drag_power_w"]) / 1000.0, 1, " kW")))
	# fuel to wheel: shares of the fuel energy burnt since spawn
	var split: Array = []
	var fuel_in: float = float(energy.get("fuel_in", 0.0))
	var mid: Array = []
	if energy.has("fuel_in"): # a fuel model is fitted: the rows exist before the engine has burnt anything
		var shares: Array = [
			["Heat", float(energy.get("heat", 0.0))],
			["Pump+frict", float(energy.get("pumping", 0.0)) + float(energy.get("friction", 0.0))],
			["Driveline", float(energy.get("clutch", 0.0)) + float(energy.get("gearbox", 0.0)) + float(energy.get("diff", 0.0)) + float(energy.get("converter", 0.0)) + float(energy.get("pto", 0.0)) + float(energy.get("shaft", 0.0)) + float(energy.get("solver", 0.0))],
			["Tyre slip", float(energy.get("tyre", 0.0))],
			["Brakes", float(energy.get("brake", 0.0))],
		]
		mid.append(_sec("Fuel to wheel"))
		var fr := PackedFloat32Array()
		var denom := maxf(fuel_in, 1.0) # nothing burnt yet: every share reads 0 %
		for sh: Array in shares:
			fr.append(maxf(0.0, float(sh[1]) / denom))
			mid.append(_row("s_" + str(sh[0]), str(sh[0]), _pct(float(sh[1]) / denom), clampf(float(sh[1]) / denom, 0.0, 1.0)))
		var wheel := float(energy.get("wheel_out", 0.0)) / denom
		fr.append(maxf(0.0, wheel))
		mid.append(_row("s_wheel", "Wheel work", _pct(wheel), clampf(wheel, 0.0, 1.0)))
		split = [fr]
	var temps: Array = _engine_temps(d, g)
	var damage: Array = _engine_damage(d, g)
	var sig := "e"
	for col: Array in [losses, mid, temps, damage]:
		for item: Dictionary in col:
			sig += "|" + str(item["key"])
	if sig != _signature:
		_free_body()
		_signature = sig
		_build_engine(losses, mid, temps, damage)
	for col: Array in [losses, mid, temps, damage]:
		for item: Dictionary in col:
			if not item.has("section"):
				_put(str(item["key"]), str(item["text"]), item["role"], float(item["bar"]))
	if not split.is_empty() and _stack != null:
		_stack.fractions = split[0]

func _engine_temps(d: Dictionary, g: Dictionary) -> Array:
	var r: Array = []
	r.append(_sec("Temperature"))
	var any := false
	for f: Array in [["coolant_c", "Coolant", d], ["metal_c", "Metal", g], ["oil_c", "Oil", d], ["charge_c", "Intake charge", g], ["exhaust_port_c", "Exhaust port", g], ["turbine_inlet_c", "Turbine in", g], ["exhaust_wall_c", "Exhaust wall", g]]:
		var src: Dictionary = f[2]
		if src.has(f[0]):
			any = true
			r.append(_row("t_" + str(f[0]), str(f[1]), _n(src[f[0]], 0, " C")))
	if g.has("thermostat_opening"): r.append(_row("t_thermostat", "Thermostat", _pct(g["thermostat_opening"]), g["thermostat_opening"], &"gauge_fill"))
	if g.has("fan_on"): r.append(_row("t_fan", "Fan", ("on %s" % _n(float(g.get("fan_power_w", 0.0)) / 1000.0, 1, " kW")) if float(g["fan_on"]) >= 0.5 else "off"))
	if g.has("radiator_heat_w"): r.append(_row("t_radiator", "Radiator heat", _n(float(g["radiator_heat_w"]) / 1000.0, 1, " kW")))
	if g.has("wall_heat_w"): r.append(_row("t_wall", "Wall heat", _n(float(g["wall_heat_w"]) / 1000.0, 1, " kW")))
	if g.has("friction_heat_w"): r.append(_row("t_friction", "Friction heat", _n(float(g["friction_heat_w"]) / 1000.0, 1, " kW")))
	if not any:
		r.append(_row("t_none", "Thermal model", "none fitted"))
	return r

func _engine_damage(d: Dictionary, g: Dictionary) -> Array:
	var r: Array = []
	r.append(_sec("Part health"))
	if g.has("wear_friction_scale"):
		r.append(_row("d_friction", "Engine friction", "x" + _n(g["wear_friction_scale"], 2, "")))
	var dmg: Dictionary = simulation.get_damage_state() if simulation.has_method("get_damage_state") else {}
	if bool(dmg.get("present", false)):
		for p: Dictionary in dmg["parts"]:
			var health := float(p["health"])
			r.append(_row("d_" + str(p["id"]), str(p["label"]), "SEIZED" if bool(p["seized"]) else _pct(health), health, &"health"))
	else:
		r.append(_row("d_none", "Part wear", "none fitted"))
	var wheels: Array = d["wheels"]
	var treads := 0
	for i in range(wheels.size()):
		var w: Dictionary = wheels[i]
		if w.has("tread_mm"):
			treads += 1
			r.append(_row("d_tread%d" % i, "Tread " + str(w["name"]), _n(w["tread_mm"], 2, " mm"), clampf((float(w["tread_mm"]) - TREAD_LEGAL_MM) / (TREAD_NEW_MM - TREAD_LEGAL_MM), 0.0, 1.0), &"health"))
	if treads == 0:
		r.append(_row("d_tread_none", "Tyre wear", "none fitted"))
	return r

# Four blocks in the screen corners like the Tyres tab (the centre stays free for the car): losses top-left, temperatures
# top-right, fuel-to-wheel bottom-left, damage bottom-right.
func _build_engine(losses: Array, mid: Array, temps: Array, damage: Array) -> void:
	var rows: Array = [[losses, temps], [mid, damage]]
	for r in range(2):
		if r == 1:
			var gap := Control.new() # the free middle: the car
			gap.mouse_filter = Control.MOUSE_FILTER_IGNORE
			gap.size_flags_vertical = Control.SIZE_EXPAND_FILL
			_body.add_child(gap)
		var row := HBoxContainer.new()
		row.mouse_filter = Control.MOUSE_FILTER_IGNORE
		_body.add_child(row)
		var left: Array = rows[r][0]
		var right: Array = rows[r][1]
		var lbox := _column(left)
		if r == 1 and not left.is_empty():
			_stack = StackBar.new(UiTheme.token(&"space.xxl") * 5.0)
			_stack.roles = SPLIT_ROLES
			lbox.add_child(_stack)
		row.add_child(lbox)
		var spacer := Control.new()
		spacer.mouse_filter = Control.MOUSE_FILTER_IGNORE
		spacer.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		row.add_child(spacer)
		row.add_child(_column(right))

# ---- Tyres and Suspension ---------------------------------------------------------------------------------------------
# One block per wheel in the screen corners (FL top-left, FR top-right, RL bottom-left, RR bottom-right); the centre stays
# free for the car. Labels small, values large; zone temperatures and treads as a coloured strip with the numbers under it.

const TYRE_STATS := [
	["rim_speed_mps", "Wheel speed"], ["slip_ratio", "Slip ratio"], ["slip_angle_deg", "Slip angle"],
	["load_n", "Load"], ["grip_factor", "Grip"], ["brake_torque_nm", "Brake"],
	["pressure_kpa", "Pressure"], ["bulk_c", "Carcass"], ["slip_speed_mps", "Slip speed"],
]
const SUSPENSION_STATS := [
	["travel_m", "Travel"], ["travel_share", "Range used"], ["steer_angle_deg", "Steer angle"],
	["load_n", "Load"], ["full_bump", "Full bump"],
]
const TREAD_FIELDS := ["tread_inner_mm", "tread_middle_mm", "tread_outer_mm"]
const TEMP_FIELDS := ["surface_inner_c", "surface_middle_c", "surface_outer_c"]

func _fmt(field: String, v) -> String:
	match field:
		"rim_speed_mps", "ground_speed_mps": return _kmh(v)
		"slip_ratio": return _n((float(v) * 100.0), 1, " %")
		"slip_angle_deg": return _n(v, 1, " deg")
		"load_n", "brake_torque_nm": return _n(v, 0, " N" if field == "load_n" else " Nm")
		"grip_factor": return _n(v, 2, "")
		"pressure_kpa", "cold_pressure_kpa": return _n(v, 0, " kPa")
		"bulk_c", "surface_c": return _n(v, 0, " C")
		"slip_speed_mps": return _n(v, 2, " m/s")
		"travel_m": return _n((float(v) * 1000.0), 0, " mm")
		"travel_share": return _pct(v)
		"steer_angle_deg": return _n(v, 1, " deg", true)
		"full_bump": return "yes" if bool(v) else "-"
		"burst": return "yes" if float(v) >= 0.5 else "no"
		"surface": return str(v)
	return _n(v, 2, "")

func _show_wheels(d: Dictionary, tyres: bool) -> void:
	var wheels: Array = d["wheels"]
	if wheels.is_empty():
		_clear()
		return
	var puts: Array = []
	var sig := "w%d" % (1 if tyres else 0)
	for i in range(wheels.size()):
		var w: Dictionary = wheels[i]
		sig += "|%d:%s" % [i, str(w["name"])]
		for pair: Array in (TYRE_STATS if tyres else SUSPENSION_STATS):
			if w.has(pair[0]):
				sig += "," + str(pair[0])
				var bar := float(w[pair[0]]) if pair[0] == "travel_share" else -1.0
				puts.append({"key": "w%d/%s" % [i, pair[0]], "text": _fmt(pair[0], w[pair[0]]), "bar": bar})
		if tyres:
			sig += _tyre_extras(i, w, puts)
	if sig != _signature:
		_free_body()
		_signature = sig
		_build_wheels(wheels, tyres)
	for p: Dictionary in puts:
		if p.has("zone"):
			var z: Zones = _zone_nodes.get(p["zone"])
			if z != null:
				z.colours = p["colours"]
		else:
			_put(str(p["key"]), str(p["text"]), &"text_on_scene", float(p.get("bar", -1.0)))

# The tread / temperature strips and the small note lines of one tyre; returns the signature part.
func _tyre_extras(i: int, w: Dictionary, puts: Array) -> String:
	var sig := ""
	var pre := "w%d/" % i
	for strip: Array in [["tread", TREAD_FIELDS, "tread_mm", " mm", 2], ["temp", TEMP_FIELDS, "surface_c", " C", 0]]:
		var fields: Array = strip[1]
		var zoned: bool = w.has(fields[0]) and w.has(fields[1]) and w.has(fields[2])
		var used: Array = fields if zoned else ([strip[2]] if w.has(strip[2]) else [])
		if used.is_empty():
			continue
		sig += ",%s%d" % [strip[0], used.size()]
		var colours := PackedColorArray()
		for k in range(used.size()):
			var v := float(w[used[k]])
			colours.append(_wear_colour(v) if strip[0] == "tread" else _heat_colour(v))
			puts.append({"key": "%s%s/%d" % [pre, strip[0], k], "text": _n(v, int(strip[4]), ""), "bar": -1.0})
		puts.append({"zone": pre + str(strip[0]), "colours": colours})
		if strip[0] == "tread":
			var cap := "Tread mm"
			if zoned and w.has("tread_mean_mm"):
				cap = "Tread  worst %s  mean %s" % [_n(w["tread_mm"], 2, ""), _n(w["tread_mean_mm"], 2, "")] if w.has("tread_mm") else cap
			puts.append({"key": pre + "tread/cap", "text": cap, "bar": -1.0})
	var a := PackedStringArray()
	for f: Array in [["surface", "Surface"], ["ground_speed_mps", "Ground"], ["burst", "Burst"]]:
		if w.has(f[0]): a.append("%s %s" % [f[1], _fmt(f[0], w[f[0]])])
	var b := PackedStringArray()
	for f: Array in [["wear_rate_real_mm_h", "real"], ["wear_rate_applied_mm_h", "applied"], ["wear_rate_visual_mm_h", "visual"]]:
		if w.has(f[0]): b.append("%s %s" % [f[1], _n(w[f[0]], 3, "")])
	var c := PackedStringArray()
	if w.has("wear_multiplier"): c.append("wear x" + _n(w["wear_multiplier"], 1, ""))
	if w.has("live_multiplier"): c.append("live x" + _n(w["live_multiplier"], 2, ""))
	if w.has("visual_scale"): c.append("visual " + _n(w["visual_scale"], 2, ""))
	if w.has("cold_pressure_kpa"): c.append("cold " + _fmt("cold_pressure_kpa", w["cold_pressure_kpa"]))
	for line: Array in [["a", a, "   "], ["b", b, "   "], ["c", c, "   "]]:
		var parts: PackedStringArray = line[1]
		if parts.is_empty():
			continue
		sig += ",n" + str(line[0])
		var text: String = str(line[2]).join(parts)
		if line[0] == "b":
			text = "Wear mm/h   " + text
		puts.append({"key": pre + "note" + str(line[0]), "text": text, "bar": -1.0})
	return sig

func _build_wheels(wheels: Array, tyres: bool) -> void:
	var order: Array = []
	var named := {}
	for i in range(wheels.size()):
		named[str(wheels[i]["name"])] = i
	if named.has("FL") and named.has("FR") and named.has("RL") and named.has("RR") and wheels.size() == 4:
		order = [named["FL"], named["FR"], named["RL"], named["RR"]]
	else:
		for i in range(wheels.size()):
			order.append(i)
	var half := int(ceil(float(order.size()) / 2.0))
	var rows := [order.slice(0, half), order.slice(half)]
	for r in range(2):
		if r == 1:
			var gap := Control.new() # the free middle: the car
			gap.mouse_filter = Control.MOUSE_FILTER_IGNORE
			gap.size_flags_vertical = Control.SIZE_EXPAND_FILL
			_body.add_child(gap)
		var row := HBoxContainer.new()
		row.mouse_filter = Control.MOUSE_FILTER_IGNORE
		_body.add_child(row)
		var list: Array = rows[r]
		for k in range(list.size()):
			if k > 0:
				var spacer := Control.new()
				spacer.mouse_filter = Control.MOUSE_FILTER_IGNORE
				spacer.size_flags_horizontal = Control.SIZE_EXPAND_FILL
				row.add_child(spacer)
			row.add_child(_wheel_block(int(list[k]), wheels[int(list[k])], tyres))
		if list.size() == 1 and r == 0:
			pass

func _wheel_block(i: int, w: Dictionary, tyres: bool) -> Control:
	var block := VBoxContainer.new()
	block.mouse_filter = Control.MOUSE_FILTER_IGNORE
	block.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.xs")))
	var grid := GridContainer.new()
	grid.columns = 4
	grid.mouse_filter = Control.MOUSE_FILTER_IGNORE
	grid.add_theme_constant_override(&"h_separation", int(UiTheme.token(&"space.s")))
	grid.add_theme_constant_override(&"v_separation", int(UiTheme.token(&"space.xs")))
	block.add_child(grid)
	var title := _text(str(w["name"]), &"type.title", false) # the wheel's name fills the first cell
	title.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	grid.add_child(title)
	for pair: Array in (TYRE_STATS if tyres else SUSPENSION_STATS):
		if w.has(pair[0]):
			grid.add_child(_stat("w%d/%s" % [i, pair[0]], str(pair[1]), pair[0] == "travel_share"))
	if not tyres:
		return block
	block.add_theme_constant_override(&"separation", 1)
	var strips := HBoxContainer.new()
	strips.mouse_filter = Control.MOUSE_FILTER_IGNORE
	strips.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.l")))
	block.add_child(strips)
	for kind: String in ["tread", "temp"]:
		var key := "w%d/%s" % [i, kind]
		var n := 0
		while _wants_cell(w, kind, n):
			n += 1
		if n == 0:
			continue
		var col := VBoxContainer.new()
		col.mouse_filter = Control.MOUSE_FILTER_IGNORE
		col.add_theme_constant_override(&"separation", 1)
		col.custom_minimum_size.x = CELL_W * 1.9
		var caption := _text("Tread mm" if kind == "tread" else "Tread temp C", &"type.caption", true)
		_cells[key + "/cap"] = {"label": caption, "bar": null, "role": &"text_on_scene"}
		col.add_child(caption)
		var zones := Zones.new()
		_zone_nodes[key] = zones
		col.add_child(zones)
		var numbers := HBoxContainer.new()
		numbers.mouse_filter = Control.MOUSE_FILTER_IGNORE
		for k in range(n):
			var number := _text("", &"type.small")
			number.size_flags_horizontal = Control.SIZE_EXPAND_FILL
			number.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
			numbers.add_child(number)
			_cells["%s/%d" % [key, k]] = {"label": number, "bar": null, "role": &"text_on_scene"}
		col.add_child(numbers)
		strips.add_child(col)
	for note in ["a", "b", "c"]:
		var key := "w%d/note%s" % [i, note]
		if _note_wanted(w, note):
			var line := _text("", &"type.caption", true)
			_cells[key] = {"label": line, "bar": null, "role": &"text_on_scene"}
			block.add_child(line)
	return block

func _wants_cell(w: Dictionary, kind: String, n: int) -> bool:
	var fields: Array = TREAD_FIELDS if kind == "tread" else TEMP_FIELDS
	var single := "tread_mm" if kind == "tread" else "surface_c"
	var zoned: bool = w.has(fields[0]) and w.has(fields[1]) and w.has(fields[2])
	if zoned:
		return n < 3
	return n < 1 and w.has(single)

func _note_wanted(w: Dictionary, note: String) -> bool:
	var fields: Array = {"a": ["surface", "ground_speed_mps", "burst"], "b": ["wear_rate_real_mm_h", "wear_rate_applied_mm_h", "wear_rate_visual_mm_h"], "c": ["wear_multiplier", "live_multiplier", "visual_scale", "cold_pressure_kpa"]}[note]
	for f: String in fields:
		if w.has(f):
			return true
	return false

# One stat: a small caption over a large value (and a bar for a share).
func _stat(key: String, caption: String, with_bar: bool) -> Control:
	var box := VBoxContainer.new()
	box.mouse_filter = Control.MOUSE_FILTER_IGNORE
	box.add_theme_constant_override(&"separation", 0)
	box.custom_minimum_size.x = CELL_W
	box.add_child(_text(caption, &"type.caption", true))
	var value := _text("", &"type.body")
	box.add_child(value)
	var bar: Bar = null
	if with_bar:
		bar = Bar.new(CELL_W - 12.0)
		box.add_child(bar)
	_cells[key] = {"label": value, "bar": bar, "role": &"text_on_scene"}
	return box

# presentation colours: the fill roles, blended (no physics here)
static func _ramp(stops: Array, t: float) -> Color:
	t = clampf(t, 0.0, 1.0) * float(stops.size() - 1)
	var lo := int(floor(t))
	var hi := mini(lo + 1, stops.size() - 1)
	return UiTheme.role(stops[lo]).lerp(UiTheme.role(stops[hi]), t - float(lo))

static func _heat_colour(celsius: float) -> Color:
	return _ramp([&"info", &"good", &"warning", &"danger"], (celsius - TEMP_COLD_C) / (TEMP_HOT_C - TEMP_COLD_C))

static func _wear_colour(tread_mm: float) -> Color:
	return _ramp([&"good", &"warning", &"danger"], 1.0 - tread_mm / TREAD_NEW_MM)

# ---- layout -----------------------------------------------------------------------------------------------------------

static func _sec(title: String) -> Dictionary:
	return {"section": title, "key": "sec/" + title}

static func _row(key: String, label: String, text: String, bar := -1.0, bar_role: StringName = &"", text_role: StringName = &"text_on_scene", big := false) -> Dictionary:
	return {"key": key, "label": label, "text": text, "bar": bar, "bar_role": bar_role, "role": text_role, "big": big}

func _clear() -> void:
	if _signature != "empty":
		_free_body()
		_signature = "empty"

func _free_body() -> void:
	for child in _body.get_children():
		_body.remove_child(child)
		child.queue_free()
	_cells.clear()
	_zone_nodes.clear()
	_gcircle = null
	_stack = null

# Text over the scene: the on-scene role with its outline; `muted` dims it, `role` picks a colour role.
func _text(text: String, size_token: StringName, muted := false, role: StringName = &"text_on_scene") -> Label:
	var l := Label.new()
	l.text = text
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	l.add_theme_font_size_override(&"font_size", int(UiTheme.token(size_token)))
	UiTheme.bind_font(l, role)
	UiTheme.bind_font(l, &"hud_shadow", [&"font_outline_color"])
	l.add_theme_constant_override(&"outline_size", 4)
	if muted:
		l.modulate.a = 0.75
	return l

func _put(key: String, text: String, role: StringName = &"text_on_scene", bar := -1.0) -> void:
	var cell: Variant = _cells.get(key)
	if cell == null:
		return
	var label: Label = cell["label"]
	if label.text != text:
		label.text = text
	if cell["role"] != role:
		cell["role"] = role
		UiTheme.bind_font(label, role)
	if cell["bar"] != null and bar >= 0.0:
		cell["bar"].fraction = bar
