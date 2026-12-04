extends CanvasLayer
# Top-left weather/time block (FARM-8, no box): icon for the current condition, time, date,
# air temperature at the car. Click it for the time/weather menu. Which icon,
# which menu items and which are greyed out (with the reason) come from
# rg::TimeWeather through RgSky (sky_controller.gd's `sky`); this script only
# draws and forwards. Temperature: the air at the car (RgSimulation
# get_weather_state().air_temp_c / get_aero_state().temperature_k: with the
# physics weather installed both are the climate.json temperature from date,
# time and location, lifted to the car's altitude), else RgSky's own
# air_temp_c (no world loaded).

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const UiIcons := preload("res://scripts/ui/ui_icons.gd")
# FARM-8 look: no box, thin white type with the HUD shadow straight on the world, top-left. Sizes are layout units of the
# 720p design (UiTheme.screen_scale makes them real); the numbers are the handover's clock block.
const MARGIN_X := 28.0
const MARGIN_Y := 20.0
const TIME_PX := 44.0
const TEMP_PX := 17.0
const INFO_PX := 14.0
const ICON_PX := 21.0
const MENU_TOP := 150.0
var sky_controller: Node
var simulation: Node

var _panel: VBoxContainer
var _icon: TextureRect
var _icon_name: StringName = &""
var _time_label: Label
var _temp_label: Label
var _info_label: Label
var _server_label: Label
var _menu: PanelContainer
var _menu_box: VBoxContainer
var _cheat: PanelContainer
var _slider: HSlider
var _slider_guard := false
var _accum := 1.0
var _k := 0.0
var _table: Dictionary = {}

func _ready() -> void:
	layer = 15
	_table = _load_table()
	_panel = VBoxContainer.new()
	_panel.name = "WeatherPanel"
	_panel.add_theme_constant_override("separation", 0)
	_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	_panel.tooltip_text = "Time and weather (click)"
	_panel.gui_input.connect(_on_panel_input)
	add_child(_panel)
	_time_label = _label(_panel, &"text_on_scene")
	var line := HBoxContainer.new()
	line.add_theme_constant_override("separation", 8)
	line.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_panel.add_child(line)
	_icon = UiIcons.rect(&"w_clear_d", ICON_PX)
	_icon.modulate = UiTheme.role(&"text_on_scene")
	line.add_child(_icon)
	_temp_label = _label(line, &"text_on_scene")
	_info_label = _label(_panel, &"text_on_scene")
	_info_label.modulate = UiTheme.faded(&"text_on_scene", 0.85)
	_server_label = _label(_panel, &"text_on_scene")

	_menu = PanelContainer.new()
	_menu.name = "WeatherMenu"
	_menu.add_theme_stylebox_override("panel", _style())
	_menu.custom_minimum_size = Vector2(300, 0)
	_menu.visible = false
	add_child(_menu)
	_menu_box = VBoxContainer.new()
	_menu.add_child(_menu_box)
	# Weather cheat panel: opened from the menu, sits right of it.
	_cheat = PanelContainer.new()
	_cheat.set_script(load("res://scripts/weather_cheat_panel.gd"))
	_cheat.simulation = simulation
	_cheat.sky_getter = _sky
	_cheat.visible = false
	add_child(_cheat)
	_layout()

# Thin white text with the HUD shadow, no box (farm_hud.gd `_label`).
func _label(parent: Node, role: StringName) -> Label:
	var l := Label.new()
	UiTheme.text(l, role)
	l.add_theme_color_override(&"font_shadow_color", UiTheme.role(&"hud_shadow"))
	l.add_theme_constant_override(&"shadow_offset_x", 0)
	l.add_theme_constant_override(&"shadow_offset_y", 1)
	l.add_theme_constant_override(&"shadow_outline_size", 3)
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	parent.add_child(l)
	return l

func _load_table() -> Dictionary:
	var path := ProjectSettings.globalize_path("res://").path_join("../data/ui/weather_icons.json").simplify_path()
	if not FileAccess.file_exists(path):
		return {}
	var parsed = JSON.parse_string(FileAccess.get_file_as_string(path))
	return parsed if parsed is Dictionary else {}

# Which w_* icon: the sky preset id first (finer states), else the sky's icon name; night variants for clear / partly cloudy.
func weather_svg(icon: String, preset := "") -> StringName:
	var night := icon == "moon" or icon == "moon_cloud"
	if preset != "":
		if night and (_table.get("night", {}) as Dictionary).has(preset):
			return StringName(String((_table["night"] as Dictionary)[preset]))
		if (_table.get("presets", {}) as Dictionary).has(preset):
			return StringName(String((_table["presets"] as Dictionary)[preset]))
	var icons: Dictionary = _table.get("icons", {})
	return StringName(String(icons[icon])) if icons.has(icon) else &"w_clear_d"

# Sizes in real pixels from the 720p layout units; redone when the viewport changes.
func _layout() -> void:
	var size := get_viewport().get_visible_rect().size
	var k := UiTheme.screen_scale(size.y)
	if is_equal_approx(k, _k):
		return
	_k = k
	_panel.position = Vector2(MARGIN_X, MARGIN_Y) * k
	_time_label.add_theme_font_size_override(&"font_size", int(round(TIME_PX * k)))
	_temp_label.add_theme_font_size_override(&"font_size", int(round(TEMP_PX * k)))
	_info_label.add_theme_font_size_override(&"font_size", int(round(INFO_PX * k)))
	_server_label.add_theme_font_size_override(&"font_size", int(round(INFO_PX * k)))
	_icon.custom_minimum_size = Vector2(ICON_PX, ICON_PX) * k
	_icon.size = _icon.custom_minimum_size
	_icon_name = &""
	_menu.position = Vector2(MARGIN_X, MENU_TOP) * k
	var menu_theme := Theme.new()
	menu_theme.default_font_size = int(round(15.0 * k))
	_menu.theme = menu_theme
	_place_cheat()

# Kept for navigation_hud.gd: the weather block is top-left now, so nothing has to make room for the minimap.
func set_right_margin(_margin: float) -> void:
	pass

func _style() -> StyleBoxFlat:
	var box := UiTheme.style(&"surface_widget")
	box.set_corner_radius_all(6)
	box.content_margin_left = 10
	box.content_margin_right = 10
	box.content_margin_top = 6
	box.content_margin_bottom = 6
	return box

func _sky():
	return sky_controller.sky if sky_controller != null else null

func _process(delta: float) -> void:
	_accum += delta
	if _accum < 0.25:
		return
	_accum = 0.0
	var sky = _sky()
	if sky == null:
		_panel.visible = false
		return
	_panel.visible = true
	var s: Dictionary = sky.get_state()
	_server_label.visible = bool(s.get("server_authoritative", false))
	var status := str(s.get("server_status", ""))
	_server_label.text = "World server" if status == "connected" else "World server: connecting" if status == "connecting" else "World server: disconnected"
	_server_label.tooltip_text = status
	_layout()
	var wanted := weather_svg(str(s["icon"]), str(s.get("weather_id", "")))
	if wanted != _icon_name:
		_icon_name = wanted
		_icon.texture = UiIcons.texture(wanted, ICON_PX * _k)
	var temperature := "-- °C"
	var aero: Dictionary = simulation.get_aero_state() if simulation != null and simulation.has_method("get_aero_state") else {}
	if aero.has("temperature_k"):
		temperature = sky.format_temperature_c(float(aero["temperature_k"]))
	elif s.has("air_temp_c") and not is_nan(float(s["air_temp_c"])):
		temperature = sky.format_temperature_c(float(s["air_temp_c"]) + 273.15)
	_time_label.text = str(s["clock_text"])
	_temp_label.text = temperature
	var road := _road_text()
	var weather_label := str(s["weather_label"])
	if simulation != null and simulation.has_method("get_weather_state"):
		var physics: Dictionary = simulation.get_weather_state()
		# A cheat has no sky.json weather id: the label follows the rain and cloud the physics really has.
		if bool(physics.get("cheat_active", false)) and str(physics.get("label", "")) != "":
			weather_label = str(physics["label"])
	_info_label.text = "%s  %s" % [weather_label, s["date_text"]] + ("\n" + road if road != "" else "")
	if _menu.visible and not _slider_guard and _slider != null:
		_slider_guard = true
		_slider.value = float(s["local_time_h"])
		_slider_guard = false

# The ground under the car from the physics weather (wheel 0's surface): dry / damp / wet (film) / snow (depth).
func _road_text() -> String:
	if simulation == null or not simulation.has_method("get_weather_state"):
		return ""
	var w: Dictionary = simulation.get_weather_state()
	if not bool(w.get("installed", false)) or str(w.get("wheel_surface", "")) == "":
		return ""
	var surface := str(w["wheel_surface"]).replace("_", " ")
	var depth := float(w.get("wheel_snow_depth_mm", 0.0))
	if int(w.get("wheel_condition", 0)) == 3 or depth >= 0.5:
		return "%s: snow %s" % [surface, ("%.1f cm" % (depth / 10.0)) if depth >= 10.0 else ("%d mm" % roundi(depth))]
	var water := float(w.get("wheel_water_mm", 0.0))
	match int(w.get("wheel_condition", 0)):
		1: return "%s: damp" % surface
		2: return "%s: wet (%.1f mm water)" % [surface, water]
	return "%s: dry" % surface

func _on_panel_input(event: InputEvent) -> void:
	if event is InputEventMouseButton and event.pressed and event.button_index == MOUSE_BUTTON_LEFT:
		toggle_menu()
		get_viewport().set_input_as_handled()

func toggle_menu() -> void:
	_menu.visible = not _menu.visible
	_cheat.visible = _cheat.visible and _menu.visible
	if _menu.visible:
		_rebuild_menu()

func toggle_cheats() -> void:
	if _cheat.visible:
		_cheat.visible = false
		return
	_cheat.simulation = simulation
	_cheat.fit_to_viewport()
	_place_cheat()
	_cheat.open()

func cheat_panel() -> PanelContainer:
	return _cheat

func _rebuild_menu() -> void:
	for child in _menu_box.get_children():
		child.queue_free()
	var sky = _sky()
	if sky == null:
		return
	var s: Dictionary = sky.get_state()
	var time_head := _heading("Time of day  %s" % _hhmm(float(s["local_time_h"])))
	_menu_box.add_child(time_head)
	_slider = HSlider.new()
	_slider.editable = not bool(s.get("server_authoritative", false))
	_slider.min_value = 0.0
	_slider.max_value = 24.0
	_slider.step = 0.25
	_slider.value = float(s["local_time_h"])
	_slider.custom_minimum_size = Vector2(260, 20)
	_slider.value_changed.connect(_on_slider)
	_slider.value_changed.connect(func(v: float) -> void: time_head.text = "Time of day  %s" % _hhmm(v))
	_menu_box.add_child(_slider)
	var authoritative := bool(s.get("server_authoritative", false))
	var menu: Array = sky.get_menu()
	_add_rate_slider(menu, authoritative)
	_add_temp_slider(s, authoritative)
	var groups := {"weather": null}
	for item in menu:
		var group: String = item["group"]
		if not groups.has(group):
			continue
		if groups[group] == null:
			_menu_box.add_child(_heading("Weather"))
			var flow := HFlowContainer.new()
			_menu_box.add_child(flow)
			groups[group] = flow
		var button := Button.new()
		button.text = item["label"]
		button.toggle_mode = true
		button.button_pressed = item["selected"]
		button.disabled = not item["enabled"]
		button.tooltip_text = item["reason"]
		button.focus_mode = Control.FOCUS_NONE
		button.pressed.connect(_choose.bind(String(item["id"])))
		groups[group].add_child(button)
	var cheats := Button.new()
	cheats.text = "Cheats"
	cheats.focus_mode = Control.FOCUS_NONE
	cheats.pressed.connect(toggle_cheats)
	_menu_box.add_child(cheats)
	var note := Label.new()
	note.text = "Greyed out: " + _first_reason(sky.get_menu())
	note.autowrap_mode = TextServer.AUTOWRAP_WORD
	note.custom_minimum_size = Vector2(260, 0)
	note.add_theme_font_size_override("font_size", 11)
	UiTheme.text(note, &"text_muted")
	note.visible = note.text != "Greyed out: "
	_menu_box.add_child(note)

# Time speed: one slider stop per menu rate ("rate:<i>"), the label shows the chosen one.
func _add_rate_slider(menu: Array, authoritative: bool) -> void:
	var rates: Array = []
	var current := 0
	for item in menu:
		if item["group"] == "rate":
			if item["selected"]:
				current = rates.size()
			rates.append(item)
	if rates.is_empty():
		return
	var head := _heading("Time speed  %s" % rates[current]["label"])
	_menu_box.add_child(head)
	var slider := HSlider.new()
	slider.min_value = 0
	slider.max_value = rates.size() - 1
	slider.step = 1
	slider.tick_count = rates.size()
	slider.ticks_on_borders = true
	slider.value = current
	slider.editable = not authoritative
	slider.custom_minimum_size = Vector2(260, 20)
	slider.value_changed.connect(func(v: float) -> void:
		var item: Dictionary = rates[int(v)]
		head.text = "Time speed  %s" % item["label"]
		_choose_keep(String(item["id"])))
	_menu_box.add_child(slider)

# Temperature: "Climate" check box, else a slider in whole degrees.
func _add_temp_slider(s: Dictionary, authoritative: bool) -> void:
	if not bool(s.get("physics_weather", false)):
		return
	var fixed_c := float(s.get("temp_override_c", NAN))
	var climate := is_nan(fixed_c)
	var shown := roundf(float(s.get("air_temp_c", 15.0))) if climate else fixed_c
	if is_nan(shown):
		shown = 15.0
	var head := _heading("Temperature  %s" % ("Climate" if climate else "%d °C" % int(shown)))
	_menu_box.add_child(head)
	var row := HBoxContainer.new()
	var box := CheckBox.new()
	box.text = "Climate"
	box.button_pressed = climate
	box.disabled = authoritative
	box.focus_mode = Control.FOCUS_NONE
	var slider := HSlider.new()
	slider.min_value = -30.0
	slider.max_value = 40.0
	slider.step = 1.0
	slider.value = shown
	slider.editable = not authoritative and not climate
	slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	slider.custom_minimum_size = Vector2(170, 20)
	box.toggled.connect(func(on: bool) -> void:
		slider.editable = not on
		_set_temp(NAN if on else slider.value)
		head.text = "Temperature  %s" % ("Climate" if on else "%d °C" % int(slider.value)))
	slider.value_changed.connect(func(v: float) -> void:
		if box.button_pressed:
			return
		head.text = "Temperature  %d °C" % int(v)
		_set_temp(v))
	row.add_child(box)
	row.add_child(slider)
	_menu_box.add_child(row)

func _hhmm(h: float) -> String:
	var m := int(roundf(fposmod(h, 24.0) * 60.0)) % 1440
	return "%02d:%02d" % [floori(m / 60.0), m % 60]

func _set_temp(c: float) -> void:
	var sky = _sky()
	if sky == null:
		return
	sky.set_temperature_override_c(c)
	sky_controller.apply_now()
	_accum = 1.0

# Like _choose, but keeps the menu (a rebuild would drop the slider being dragged).
func _choose_keep(id: String) -> void:
	var sky = _sky()
	if sky == null or not sky.choose(id):
		return
	sky_controller.apply_now()
	_accum = 1.0

func _first_reason(items: Array) -> String:
	for item in items:
		if not item["enabled"] and item["reason"] != "":
			return item["reason"]
	return ""

func _heading(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.add_theme_font_size_override("font_size", 13)
	UiTheme.text(label, &"accent_text")
	return label

func _on_slider(value: float) -> void:
	if _slider_guard or _sky() == null:
		return
	_sky().set_local_time_h(value)
	sky_controller.apply_now()

func _choose(id: String) -> void:
	var sky = _sky()
	if sky == null or not sky.choose(id):
		return
	sky_controller.apply_now()
	_accum = 1.0
	_rebuild_menu.call_deferred()

# Test hook: the ids the open menu shows, with enabled/selected.
func menu_items() -> Array:
	return _sky().get_menu() if _sky() != null else []

# The cheat panel stands right of the menu, whatever width the menu has at this scale.
func _place_cheat() -> void:
	_cheat.position = Vector2(MARGIN_X * _k + _menu.get_combined_minimum_size().x + 16.0 * _k, MENU_TOP * _k)
