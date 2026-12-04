extends PanelContainer
# Weather cheat panel (opened from the weather menu): explicit rain, temperature, view distance, wind, cloud,
# humidity, lightning and a one-time snow depth, plus ONE "Normal weather" button that returns the weather and the road
# to what they would have been without the cheat. All values go to RgSimulation (apply_weather_cheat /
# set_snow_depth_cm / normal_weather); the core validates them and decides (rg/weather_cheat.h). Greyed out, with the
# reason, when a world server decides the weather or there is no physics weather.

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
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
var _type: OptionButton
var _snow: SpinBox
var _status: Label
var _buttons: Array[Button] = []
var _scroll: ScrollContainer

func _ready() -> void:
	name = "WeatherCheatPanel"
	var box := UiTheme.style(&"surface_widget")
	box.set_corner_radius_all(6)
	add_theme_stylebox_override("panel", box)
	custom_minimum_size = Vector2(250, 0)
	_scroll = ScrollContainer.new()
	_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	add_child(_scroll)
	var col := VBoxContainer.new()
	col.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	col.add_theme_constant_override("separation", 3)
	_scroll.add_child(col)
	col.add_child(_heading("Weather cheat"))
	var grid := GridContainer.new()
	grid.columns = 2
	grid.add_theme_constant_override("h_separation", 6)
	grid.add_theme_constant_override("v_separation", 2)
	col.add_child(grid)
	var type_label := Label.new()
	type_label.text = "Type"
	grid.add_child(type_label)
	_type = OptionButton.new()
	for t in TYPES:
		_type.add_item(str(t).capitalize())
	_type.focus_mode = Control.FOCUS_NONE
	grid.add_child(_type)
	for f in FIELDS:
		var label := Label.new()
		label.text = f[1]
		grid.add_child(label)
		var spin := SpinBox.new()
		spin.min_value = f[2]
		spin.max_value = f[3]
		spin.step = f[4]
		spin.value = f[5]
		spin.custom_minimum_size = Vector2(96, 0)
		grid.add_child(spin)
		_spins[f[0]] = spin
	var apply := _button("Apply", _on_apply)
	col.add_child(apply)
	var snow_row := HBoxContainer.new()
	var snow_label := Label.new()
	snow_label.text = "Snow cm"
	snow_row.add_child(snow_label)
	_snow = SpinBox.new()
	_snow.min_value = 0.0
	_snow.max_value = 300.0
	_snow.step = 1.0
	_snow.value = 5.0
	snow_row.add_child(_snow)
	snow_row.add_child(_button("Set snow", _on_snow))
	col.add_child(snow_row)
	col.add_child(_button("Normal weather", _on_normal))
	_status = Label.new()
	_status.add_theme_font_size_override("font_size", 11)
	_status.autowrap_mode = TextServer.AUTOWRAP_WORD
	_status.custom_minimum_size = Vector2(230, 0)
	UiTheme.text(_status, &"text_muted")
	col.add_child(_status)
	_refresh_enabled()

func _heading(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.add_theme_font_size_override("font_size", 13)
	UiTheme.text(label, &"accent_text")
	return label

func _button(text: String, handler: Callable) -> Button:
	var b := Button.new()
	b.text = text
	b.focus_mode = Control.FOCUS_NONE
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
	var d := {"type": TYPES[_type.selected]}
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
	var h := get_viewport().get_visible_rect().size.y
	_scroll.custom_minimum_size = Vector2(0, clampf(h - 110.0, 120.0, 460.0))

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
