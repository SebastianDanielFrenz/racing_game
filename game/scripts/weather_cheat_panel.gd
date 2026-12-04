extends PanelContainer
# Weather cheat panel (opened from the weather menu): explicit rain, temperature, view distance, wind, cloud,
# humidity, lightning and a one-time snow depth, plus ONE "Normal weather" button that returns the weather and the road
# to what they would have been without the cheat. All values go to RgSimulation (apply_weather_cheat /
# set_snow_depth_cm / normal_weather); the core validates them and decides (rg/weather_cheat.h). Greyed out, with the
# reason, when a world server decides the weather or there is no physics weather.
# FARM-8 look: a dark menu panel, thin white words, the focus is a white pill (buttons) or a white ring (values); a pad reaches
# everything (stick = focus, A = press, B = close, LB / RB = the weather type) and the hint row follows the last device.

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const UiHintGlyph := preload("res://scripts/ui/ui_hint_glyph.gd")
const WIDTH := 300.0
const TEXT_PX := 15.0
const HEAD_PX := 20.0
const FIELDS := [
	["rain_mm_h", "Rain mm/h", 0.0, 500.0, 0.5, 0.0],
	["air_temp_c", "Temp C", -60.0, 55.0, 0.5, 15.0],
	["visibility_m", "View m (0 auto)", 0.0, 100000.0, 10.0, 0.0],
	["wind_m_s", "Wind m/s", 0.0, 60.0, 0.5, 0.0],
	["wind_dir_deg", "Wind from deg", 0.0, 360.0, 5.0, 0.0],
	["gust_factor", "Gust x", 1.0, 3.0, 0.05, 1.3],
	["cloud_pct", "Cloud %", 0.0, 100.0, 5.0, 50.0],
	["rh_pct", "Humidity %", 0.0, 100.0, 5.0, 60.0],
	["lightning_per_min", "Bolts/min", 0.0, 30.0, 1.0, 0.0],
]
const TYPES := ["auto", "rain", "snow", "sleet", "hail"]

var simulation: Node
var sky_getter: Callable   # returns the RgSky (or null)

var _spins := {}
var _type_index := 0
var _type_button: Button
var _snow: SpinBox
var _status: Label
var _buttons: Array[Button] = []
var _scroll: ScrollContainer
var _hints: HBoxContainer
var _pad_last := false

func _ready() -> void:
	name = "WeatherCheatPanel"
	var box := UiTheme.style(&"surface_panel")
	box.set_corner_radius_all(22)
	box.set_content_margin_all(16)
	add_theme_stylebox_override("panel", box)
	var outer := VBoxContainer.new()
	outer.add_theme_constant_override("separation", 8)
	add_child(outer)
	outer.add_child(_heading("Weather cheat"))
	_scroll = ScrollContainer.new()
	_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	_scroll.size_flags_vertical = Control.SIZE_EXPAND_FILL
	outer.add_child(_scroll)
	var col := VBoxContainer.new()
	col.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	col.add_theme_constant_override("separation", 4)
	_scroll.add_child(col)
	col.add_child(_row("Type", _make_type_button()))
	for f in FIELDS:
		var spin := _make_spin(f[2], f[3], f[4], f[5])
		col.add_child(_row(f[1], spin))
		_spins[f[0]] = spin
	_snow = _make_spin(0.0, 300.0, 1.0, 5.0)
	col.add_child(_row("Snow cm", _snow))
	var buttons := HBoxContainer.new()
	buttons.add_theme_constant_override("separation", 8)
	buttons.add_child(_button("Apply", _on_apply))
	buttons.add_child(_button("Set snow", _on_snow))
	buttons.add_child(_button("Normal weather", _on_normal))
	outer.add_child(buttons)
	_status = Label.new()
	_status.autowrap_mode = TextServer.AUTOWRAP_WORD
	UiTheme.text(_status, &"text_muted")
	outer.add_child(_status)
	_hints = HBoxContainer.new()
	_hints.add_theme_constant_override("separation", 16)
	outer.add_child(_hints)
	_rebuild_hints()
	_refresh_enabled()
	fit_to_viewport()

func _input(event: InputEvent) -> void:
	var pad := event is InputEventJoypadButton or (event is InputEventJoypadMotion and absf(event.axis_value) > 0.5)
	if (event is InputEventKey or event is InputEventMouseButton) and _pad_last:
		_pad_last = false
		_rebuild_hints()
	elif pad and not _pad_last:
		_pad_last = true
		_rebuild_hints()
	if not visible:
		return
	if event is InputEventJoypadButton and event.pressed:
		if event.button_index == JOY_BUTTON_B:
			visible = false
			get_viewport().set_input_as_handled()
		elif event.button_index == JOY_BUTTON_LEFT_SHOULDER:
			_cycle_type(-1)
		elif event.button_index == JOY_BUTTON_RIGHT_SHOULDER:
			_cycle_type(1)

func _rebuild_hints() -> void:
	for c in _hints.get_children():
		c.queue_free()
	if _pad_last:
		_hints.add_child(UiHintGlyph.item(["A"], "Apply", true))
		_hints.add_child(UiHintGlyph.item(["B"], "Close", true))
		_hints.add_child(UiHintGlyph.item(["LB", "RB"], "Type"))
	else:
		_hints.add_child(UiHintGlyph.item(["Enter"], "Apply"))
		_hints.add_child(UiHintGlyph.item(["Esc"], "Close"))

func _cycle_type(step: int) -> void:
	_type_index = posmod(_type_index + step, TYPES.size())
	_type_button.text = str(TYPES[_type_index]).capitalize()

func _make_type_button() -> Button:
	_type_button = _pill(str(TYPES[0]).capitalize())
	_type_button.pressed.connect(_cycle_type.bind(1))
	return _type_button

func _row(text: String, control: Control) -> HBoxContainer:
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 12)
	var label := Label.new()
	label.text = text
	label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	row.add_child(label)
	control.custom_minimum_size.x = 120
	row.add_child(control)
	return row

# A value: no box, a thin underline-free field; the focus is a white ring.
func _make_spin(lo: float, hi: float, step: float, value: float) -> SpinBox:
	var spin := SpinBox.new()
	spin.min_value = lo
	spin.max_value = hi
	spin.step = step
	spin.value = value
	spin.alignment = HORIZONTAL_ALIGNMENT_RIGHT
	spin.focus_mode = Control.FOCUS_ALL
	var edit := spin.get_line_edit()
	var flat := StyleBoxFlat.new()
	flat.draw_center = false
	flat.set_content_margin_all(4)
	edit.add_theme_stylebox_override(&"normal", flat)
	edit.add_theme_stylebox_override(&"read_only", flat)
	var ring := StyleBoxFlat.new()
	ring.draw_center = false
	ring.border_color = UiTheme.role(&"focus_ring")
	ring.set_border_width_all(2)
	ring.set_corner_radius_all(12)
	ring.set_content_margin_all(4)
	edit.add_theme_stylebox_override(&"focus", ring)
	return spin

func _heading(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.add_theme_font_size_override("font_size", int(HEAD_PX))
	UiTheme.text(label, &"text")
	return label

# A pill: no fill, a white pill under the focus (surface_focus, text_on_accent).
func _pill(text: String) -> Button:
	var b := Button.new()
	b.text = text
	b.focus_mode = Control.FOCUS_ALL
	var normal := StyleBoxFlat.new()
	normal.draw_center = false
	normal.border_color = UiTheme.faded(&"text", 0.35)
	normal.set_border_width_all(1)
	normal.set_corner_radius_all(28)
	normal.content_margin_left = 16
	normal.content_margin_right = 16
	normal.content_margin_top = 4
	normal.content_margin_bottom = 4
	var focus := normal.duplicate() as StyleBoxFlat
	focus.draw_center = true
	focus.bg_color = UiTheme.role(&"surface_focus")
	focus.set_border_width_all(0)
	for item in [&"normal", &"hover", &"pressed", &"disabled"]:
		b.add_theme_stylebox_override(item, normal)
	b.add_theme_stylebox_override(&"focus", focus)
	b.add_theme_stylebox_override(&"hover_pressed", focus)
	b.add_theme_color_override(&"font_focus_color", UiTheme.role(&"text_on_accent"))
	b.add_theme_color_override(&"font_hover_pressed_color", UiTheme.role(&"text_on_accent"))
	return b

func _button(text: String, handler: Callable) -> Button:
	var b := _pill(text)
	b.pressed.connect(handler)
	_buttons.append(b)
	return b

# Why the cheats cannot be used right now, "" when they can.
func blocked_reason() -> String:
	if simulation == null or not simulation.has_method("apply_weather_cheat"):
		return "No simulation"
	var w: Dictionary = simulation.get_weather_state()
	if not bool(w.get("installed", false)):
		return "No physics weather"
	var sky = sky_getter.call() if sky_getter.is_valid() else null
	if sky != null and sky.has_method("is_server_authoritative") and sky.is_server_authoritative():
		return "World server decides"
	return ""

func _refresh_enabled() -> void:
	var why := blocked_reason()
	for b in _buttons:
		b.disabled = why != ""
		b.tooltip_text = why
	if why != "":
		_status.text = why

# Opens with the weather as it is now (unless a cheat is already holding its own values).
func open() -> void:
	visible = true
	_refresh_enabled()
	if simulation == null or not simulation.has_method("get_weather_state"):
		return
	var w: Dictionary = simulation.get_weather_state()
	if bool(w.get("cheat_active", false)):
		return
	_spins["rain_mm_h"].value = float(w.get("precip_mm_h", 0.0))
	_spins["air_temp_c"].value = float(w.get("air_temp_c", 15.0))
	_spins["cloud_pct"].value = float(w.get("cloud_cover", 0.5)) * 100.0
	_spins["rh_pct"].value = float(w.get("rh", 0.6)) * 100.0

func values() -> Dictionary:
	var d := {"type": TYPES[_type_index]}
	for key in _spins:
		d[key] = _spins[key].value
	return d

func _on_apply() -> void:
	_report(simulation.apply_weather_cheat(values()), "Applied")

func _on_snow() -> void:
	_report(simulation.set_snow_depth_cm(_snow.value), "Snow set")

func _on_normal() -> void:
	_report(simulation.normal_weather(), "Normal weather")

func _report(error: String, ok: String) -> void:
	_status.text = error if error != "" else ok

# Called when the panel is shown: keeps it inside a 720p logical window.
func fit_to_viewport() -> void:
	var size := get_viewport().get_visible_rect().size
	var k := UiTheme.screen_scale(size.y)
	var t := Theme.new()
	t.default_font_size = int(round(TEXT_PX * k))
	theme = t
	custom_minimum_size = Vector2(WIDTH * k, 0)
	_scroll.custom_minimum_size = Vector2(0, clampf(size.y - 390.0 * k, 100.0, 420.0 * k))

# Test hooks.
func press_apply() -> void:
	_on_apply()

func press_snow() -> void:
	_on_snow()

func press_normal() -> void:
	_on_normal()

func status_text() -> String:
	return _status.text

func set_value(key: String, v: float) -> void:
	_spins[key].value = v
