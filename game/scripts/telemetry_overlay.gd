extends CanvasLayer
# game/scripts/telemetry_overlay.gd - the optional telemetry panel (RACE-12 / RACE-13, P1: General, Tyres, Suspension).
# It only DRAWS: every number comes from RgSimulation.get_telemetry (rg/telemetry_model.h, filled from the published tick),
# and a key the dictionary does not have means the car or the physics does not provide it, so the row is not shown.
# Off by default; while off the layer is hidden and set_process(false): no model fill, no UI update.
# main.gd owns the switch (key, pad button, setting) and the persisted tab; this script keeps no state of its own beyond them.

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const UiPanel := preload("res://scripts/ui/ui_panel.gd")
const UiTabStrip := preload("res://scripts/ui/ui_tab_strip.gd")

signal tab_changed(tab: int)

const REFRESH_S := 0.05
const MPS_TO_KMH := 3.6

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
			draw_rect(Rect2(Vector2.ZERO, Vector2(width, size.y)), BarTheme.role(fill_role))

var simulation: Node
var vehicle_name := ""
var enabled := false: set = _set_enabled         # the player's switch
var screen_visible := true: set = _set_screen    # false on menus, loading
var tab := 0

var _panel: PanelContainer
var _tabs: UiTabStrip
var _body: Control
var _scroll: ScrollContainer # the body scrolls when a tab is taller than the screen allows (mouse wheel over the panel)
var _signature := ""
var _cells: Dictionary = {}  # key -> {"label": Label, "bar": Bar or null}
var _accum := REFRESH_S

func _ready() -> void:
	layer = 25 # above the HUD, minimap and dials
	_panel = UiPanel.new(&"surface_panel_solid", &"accent")
	_panel.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_panel.set_anchors_preset(Control.PRESET_TOP_RIGHT)
	_panel.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	_panel.offset_right = -16.0
	_panel.offset_top = 96.0 # under the weather widget
	add_child(_panel)
	var column := VBoxContainer.new()
	column.mouse_filter = Control.MOUSE_FILTER_IGNORE
	column.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.s")))
	_panel.add_child(column)
	_tabs = UiTabStrip.new()
	_tabs.mouse_filter = Control.MOUSE_FILTER_IGNORE
	column.add_child(_tabs)
	var names: PackedStringArray = simulation.get_telemetry_tab_names() if simulation != null else PackedStringArray(["General", "Tyres", "Suspension"])
	for i in range(names.size()):
		var button := _tabs.add_tab(StringName("tab%d" % i), null, names[i])
		button.mouse_filter = Control.MOUSE_FILTER_IGNORE
		button.focus_mode = Control.FOCUS_NONE
		button.add_theme_font_size_override(&"font_size", int(UiTheme.token(&"type.small")))
	_tabs.select(StringName("tab%d" % tab))
	_scroll = ScrollContainer.new()
	_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	_scroll.vertical_scroll_mode = ScrollContainer.SCROLL_MODE_AUTO
	column.add_child(_scroll)
	_body = VBoxContainer.new()
	_body.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_body.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_scroll.add_child(_body)
	_apply_active()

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
	if on:
		_accum = REFRESH_S # refresh at once
		_signature = ""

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
	if _accum < REFRESH_S:
		return
	_accum = 0.0
	refresh()

func refresh() -> void:
	if simulation == null:
		return
	var d: Dictionary = simulation.get_telemetry(vehicle_name)
	if not bool(d.get("valid", false)):
		_clear()
		return
	match tab:
		0:
			_show_general(d)
		1:
			_show_wheels(d, true)
		_:
			_show_wheels(d, false)
	_fit_height()

# The panel never grows past the screen: the body's height is capped to what is left under the panel's top edge and tab
# strip, and the body scrolls inside it (so a tab with more rows later - three-zone temperatures - cannot clip).
func _fit_height() -> void:
	var avail := get_viewport().get_visible_rect().size.y - _panel.offset_top - _tabs.size.y - UiTheme.token(&"space.xl") * 3.0
	var wanted := _body.get_combined_minimum_size().y
	_scroll.custom_minimum_size.y = maxf(minf(wanted, avail), 0.0)
	_scroll.custom_minimum_size.x = _body.get_combined_minimum_size().x + (UiTheme.token(&"space.l") if wanted > avail else 0.0)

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
	left.append(_sec("Speed"))
	if d.has("speedo_mps"): left.append(_row("speedo", "Speedo", _kmh(d["speedo_mps"])))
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
	var assists: Array = d["assists"]
	if not assists.is_empty():
		right.append(_sec("Assists"))
		for a: Dictionary in assists:
			var state := int(a["state"])
			var word := "off" if state <= 1 else ("on" if state == 2 else "active")
			var role: StringName = &"text_muted" if state <= 1 else (&"good_text" if state == 2 else &"warning_text")
			right.append(_row("assist_" + str(a["id"]), str(a["label"]), word, -1.0, &"", role))
	right.append(_sec("Powertrain"))
	if d.has("rpm"): right.append(_row("rpm", "Engine", _n(d["rpm"], 0, " rpm")))
	if d.has("gear"): right.append(_row("gear", "Gear", _gear_text(int(d["gear"]))))
	if d.has("crank_power_w"): right.append(_row("power", "Crank power", _n((float(d["crank_power_w"]) / 1000.0), 0, " kW")))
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
	_apply_columns([left, right])

# ---- Tyres and Suspension ---------------------------------------------------------------------------------------------

func _show_wheels(d: Dictionary, tyres: bool) -> void:
	var wheels: Array = d["wheels"]
	if wheels.is_empty():
		_clear()
		return
	var rows: Array = []
	var head: Array = [{"key": "head/0", "text": ""}]
	for i in range(wheels.size()):
		head.append({"key": "head/%d" % (i + 1), "text": str(wheels[i]["name"]), "role": &"accent_text"})
	rows.append(head)
	if tyres:
		_wheel_row(rows, wheels, "rim_speed_mps", "Wheel speed", func(v): return _kmh(v))
		_wheel_row(rows, wheels, "ground_speed_mps", "Ground speed", func(v): return _kmh(v))
		_wheel_row(rows, wheels, "slip_ratio", "Slip ratio", func(v): return _n((float(v) * 100.0), 1, " %"))
		_wheel_row(rows, wheels, "slip_angle_deg", "Slip angle", func(v): return _n(v, 1, " deg"))
		_wheel_row(rows, wheels, "load_n", "Load", func(v): return _n(v, 0, " N"))
		_wheel_row(rows, wheels, "grip_factor", "Grip factor", func(v): return _n(v, 2, ""))
		_wheel_row(rows, wheels, "brake_torque_nm", "Brake torque", func(v): return _n(v, 0, " Nm"))
		_wheel_row(rows, wheels, "surface", "Surface", func(v): return str(v))
		# Tyre wear (RACE-14): the rows only exist while a wheel has a wear model.
		_wheel_row(rows, wheels, "tread_mm", "Tread", func(v): return _n(v, 2, " mm"))
		# Tread zones: only for a wheel that reports three (inner / middle / outer, relative to the car).
		_wheel_row(rows, wheels, "tread_mean_mm", "Tread mean", func(v): return _n(v, 2, " mm"))
		_wheel_row(rows, wheels, "tread_inner_mm", "Tread inner", func(v): return _n(v, 2, " mm"))
		_wheel_row(rows, wheels, "tread_middle_mm", "Tread middle", func(v): return _n(v, 2, " mm"))
		_wheel_row(rows, wheels, "tread_outer_mm", "Tread outer", func(v): return _n(v, 2, " mm"))
		_wheel_row(rows, wheels, "wear_rate_real_mm_h", "Wear real", func(v): return _n(v, 3, " mm/h"))
		_wheel_row(rows, wheels, "wear_rate_applied_mm_h", "Wear applied", func(v): return _n(v, 3, " mm/h"))
		_wheel_row(rows, wheels, "wear_rate_visual_mm_h", "Wear visual", func(v): return _n(v, 3, " mm/h"))
		_wheel_row(rows, wheels, "wear_multiplier", "Wear x", func(v): return "x" + _n(v, 1, ""))
		_wheel_row(rows, wheels, "live_multiplier", "Live x", func(v): return "x" + _n(v, 2, ""))
		_wheel_row(rows, wheels, "visual_scale", "Visual scale", func(v): return _n(v, 2, ""))
		_wheel_row(rows, wheels, "slip_speed_mps", "Slip speed", func(v): return _n(v, 2, " m/s"))
		_wheel_row(rows, wheels, "burst", "Burst", func(v): return "yes" if float(v) >= 0.5 else "no")
		_wheel_row(rows, wheels, "surface_c", "Tread temp", func(v): return _n(v, 0, " C"))
		_wheel_row(rows, wheels, "surface_inner_c", "Temp inner", func(v): return _n(v, 0, " C"))
		_wheel_row(rows, wheels, "surface_middle_c", "Temp middle", func(v): return _n(v, 0, " C"))
		_wheel_row(rows, wheels, "surface_outer_c", "Temp outer", func(v): return _n(v, 0, " C"))
		_wheel_row(rows, wheels, "bulk_c", "Carcass temp", func(v): return _n(v, 0, " C"))
		_wheel_row(rows, wheels, "pressure_kpa", "Pressure hot", func(v): return _n(v, 0, " kPa"))
		_wheel_row(rows, wheels, "cold_pressure_kpa", "Pressure cold", func(v): return _n(v, 0, " kPa"))
	else:
		_wheel_row(rows, wheels, "travel_m", "Travel", func(v): return _n((float(v) * 1000.0), 0, " mm"))
		_wheel_row(rows, wheels, "travel_share", "Range used", func(v): return _pct(v), true)
		_wheel_row(rows, wheels, "full_bump", "Full bump", func(v): return "yes" if bool(v) else "-")
		_wheel_row(rows, wheels, "steer_angle_deg", "Steer angle", func(v): return _n(v, 1, " deg", true))
		_wheel_row(rows, wheels, "load_n", "Load", func(v): return _n(v, 0, " N"))
	_apply_grid(rows, wheels.size() + 1)

func _wheel_row(rows: Array, wheels: Array, field: String, label: String, fmt: Callable, bar := false) -> void:
	var any := false
	for w: Dictionary in wheels:
		if w.has(field):
			any = true
	if not any:
		return # no wheel has it: the row is not shown
	var row: Array = [{"key": "%s/0" % field, "text": label, "role": &"text_muted"}]
	for i in range(wheels.size()):
		var w: Dictionary = wheels[i]
		var cell := {"key": "%s/%d" % [field, i + 1], "text": "-"}
		if w.has(field):
			cell["text"] = fmt.call(w[field])
			if bar:
				cell["bar"] = float(w[field])
		row.append(cell)
	rows.append(row)

# ---- layout -----------------------------------------------------------------------------------------------------------

static func _sec(title: String) -> Dictionary:
	return {"section": title, "key": "sec/" + title}

static func _row(key: String, label: String, text: String, bar := -1.0, bar_role: StringName = &"", text_role: StringName = &"text") -> Dictionary:
	return {"key": key, "label": label, "text": text, "bar": bar, "bar_role": bar_role, "role": text_role}

func _clear() -> void:
	if _signature != "empty":
		_free_body()
		_signature = "empty"

func _free_body() -> void:
	for child in _body.get_children():
		_body.remove_child(child)
		child.queue_free()
	_cells.clear()

func _label(text: String, role: StringName) -> Label:
	var l := Label.new()
	l.text = text
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	l.add_theme_font_size_override(&"font_size", int(UiTheme.token(&"type.small")))
	UiTheme.text(l, role)
	return l

func _apply_columns(columns: Array) -> void:
	var sig := "g"
	for col: Array in columns:
		for item: Dictionary in col:
			sig += "|" + str(item["key"])
	if sig != _signature:
		_free_body()
		_signature = sig
		var holder := HBoxContainer.new()
		holder.mouse_filter = Control.MOUSE_FILTER_IGNORE
		holder.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.xl")))
		_body.add_child(holder)
		for col: Array in columns:
			var box := VBoxContainer.new()
			box.mouse_filter = Control.MOUSE_FILTER_IGNORE
			box.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.hair")))
			holder.add_child(box)
			for item: Dictionary in col:
				if item.has("section"):
					var title := _label(str(item["section"]), &"accent_text")
					box.add_child(title)
					continue
				var line := HBoxContainer.new()
				line.mouse_filter = Control.MOUSE_FILTER_IGNORE
				line.add_theme_constant_override(&"separation", int(UiTheme.token(&"space.s")))
				var name_label := _label(str(item["label"]), &"text_muted")
				name_label.custom_minimum_size.x = UiTheme.token(&"space.xxl") * 3.0
				line.add_child(name_label)
				var bar: Bar = null
				if float(item["bar"]) >= 0.0:
					bar = Bar.new(UiTheme.token(&"space.xxl") * 1.5)
					bar.fill_role = item["bar_role"] if item["bar_role"] != &"" else &"gauge_fill"
					line.add_child(bar)
				var value_label := _label("", &"text")
				value_label.custom_minimum_size.x = UiTheme.token(&"space.xxl") * 2.5
				value_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
				line.add_child(value_label)
				box.add_child(line)
				_cells[item["key"]] = {"label": value_label, "bar": bar}
	for col: Array in columns:
		for item: Dictionary in col:
			if item.has("section"):
				continue
			var cell: Dictionary = _cells[item["key"]]
			var label: Label = cell["label"]
			label.text = str(item["text"])
			if label.theme_type_variation != StringName("Label_%s" % item["role"]):
				UiTheme.text(label, item["role"])
			if cell["bar"] != null:
				cell["bar"].fraction = float(item["bar"])

func _apply_grid(rows: Array, column_count: int) -> void:
	var sig := "t%d" % column_count
	for row: Array in rows:
		for cell: Dictionary in row:
			sig += "|" + str(cell["key"])
	if sig != _signature:
		_free_body()
		_signature = sig
		var grid := GridContainer.new()
		grid.columns = column_count
		grid.mouse_filter = Control.MOUSE_FILTER_IGNORE
		grid.add_theme_constant_override(&"h_separation", int(UiTheme.token(&"space.l")))
		grid.add_theme_constant_override(&"v_separation", int(UiTheme.token(&"space.xs")))
		_body.add_child(grid)
		for row: Array in rows:
			for i in range(row.size()):
				var cell: Dictionary = row[i]
				var holder := VBoxContainer.new()
				holder.mouse_filter = Control.MOUSE_FILTER_IGNORE
				holder.add_theme_constant_override(&"separation", 1)
				holder.size_flags_horizontal = Control.SIZE_EXPAND_FILL
				var label := _label("", &"text")
				label.horizontal_alignment = HORIZONTAL_ALIGNMENT_LEFT if i == 0 else HORIZONTAL_ALIGNMENT_RIGHT
				if i == 0:
					label.custom_minimum_size.x = UiTheme.token(&"space.xxl") * 2.5
				else:
					label.custom_minimum_size.x = UiTheme.token(&"space.xxl") * 2.0
				holder.add_child(label)
				var bar: Bar = null
				if cell.has("bar"):
					bar = Bar.new(UiTheme.token(&"space.xxl") * 1.5)
					holder.add_child(bar)
				grid.add_child(holder)
				_cells[cell["key"]] = {"label": label, "bar": bar}
	for row: Array in rows:
		for cell: Dictionary in row:
			var c: Dictionary = _cells[cell["key"]]
			var label: Label = c["label"]
			label.text = str(cell["text"])
			var role: StringName = cell.get("role", &"text")
			if label.theme_type_variation != StringName("Label_%s" % role):
				UiTheme.text(label, role)
			if c["bar"] != null and cell.has("bar"):
				c["bar"].fraction = float(cell["bar"])
