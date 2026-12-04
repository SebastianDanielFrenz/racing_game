extends CanvasLayer
# Top-right weather/time widget: icon for the current condition, time, date,
# air temperature at the car. Click it for the time/weather menu. Which icon,
# which menu items and which are greyed out (with the reason) come from
# rg::TimeWeather through RgSky (sky_controller.gd's `sky`); this script only
# draws and forwards. Temperature: the air at the car (RgSimulation
# get_weather_state().air_temp_c / get_aero_state().temperature_k: with the
# physics weather installed both are the climate.json temperature from date,
# time and location, lifted to the car's altitude), else RgSky's own
# air_temp_c (no world loaded).

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const RIGHT_MARGIN := 16.0
var sky_controller: Node
var simulation: Node

var _panel: PanelContainer
var _icon: Control
var _time_label: Label
var _info_label: Label
var _server_label: Label
var _menu: PanelContainer
var _menu_box: VBoxContainer
var _cheat: PanelContainer
var _slider: HSlider
var _slider_guard := false
var _accum := 1.0

func _ready() -> void:
	layer = 15
	_panel = PanelContainer.new()
	_panel.name = "WeatherPanel"
	_panel.add_theme_stylebox_override("panel", _style())
	_top_right(_panel, 12)
	_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	_panel.tooltip_text = "Time and weather (click)"
	_panel.gui_input.connect(_on_panel_input)
	add_child(_panel)
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 8)
	row.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_panel.add_child(row)
	_icon = Control.new()
	_icon.set_script(load("res://scripts/weather_icon.gd"))
	_icon.custom_minimum_size = Vector2(44, 44)
	_icon.mouse_filter = Control.MOUSE_FILTER_IGNORE
	row.add_child(_icon)
	var texts := VBoxContainer.new()
	texts.mouse_filter = Control.MOUSE_FILTER_IGNORE
	texts.add_theme_constant_override("separation", 0)
	row.add_child(texts)
	_time_label = Label.new()
	_time_label.add_theme_font_size_override("font_size", 20)
	_time_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	texts.add_child(_time_label)
	_info_label = Label.new()
	_info_label.add_theme_font_size_override("font_size", 12)
	UiTheme.text(_info_label, &"text_muted")
	_info_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	texts.add_child(_info_label)
	_server_label = Label.new()
	_server_label.add_theme_font_size_override("font_size", 12)
	texts.add_child(_server_label)

	_menu = PanelContainer.new()
	_menu.name = "WeatherMenu"
	_menu.add_theme_stylebox_override("panel", _style())
	_top_right(_menu, 76)
	_menu.custom_minimum_size = Vector2(300, 0)
	_menu.visible = false
	add_child(_menu)
	_menu_box = VBoxContainer.new()
	_menu.add_child(_menu_box)
	# Weather cheat panel: opened from the menu, sits left of it.
	_cheat = PanelContainer.new()
	_cheat.set_script(load("res://scripts/weather_cheat_panel.gd"))
	_cheat.simulation = simulation
	_cheat.sky_getter = _sky
	_top_right(_cheat, 76)
	_cheat.offset_left = -(RIGHT_MARGIN + 316.0)
	_cheat.offset_right = _cheat.offset_left
	_cheat.visible = false
	add_child(_cheat)

# Anchored to the top-right corner, growing left and down with its content.
func _top_right(control: Control, top: float) -> void:
	control.anchor_left = 1.0
	control.anchor_right = 1.0
	control.offset_left = -RIGHT_MARGIN
	control.offset_right = -RIGHT_MARGIN
	control.offset_top = top
	control.offset_bottom = top
	control.grow_horizontal = Control.GROW_DIRECTION_BEGIN

# navigation_hud.gd makes room for the minimap in the same corner.
func set_right_margin(margin: float) -> void:
	for control: Control in [_panel, _menu]:
		control.offset_left = -margin
		control.offset_right = -margin
	_cheat.offset_left = -(margin + 316.0)
	_cheat.offset_right = _cheat.offset_left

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
	_icon.icon = s["icon"]
	var temperature := "-- °C"
	var aero: Dictionary = simulation.get_aero_state() if simulation != null and simulation.has_method("get_aero_state") else {}
	if aero.has("temperature_k"):
		temperature = sky.format_temperature_c(float(aero["temperature_k"]))
	elif s.has("air_temp_c") and not is_nan(float(s["air_temp_c"])):
		temperature = sky.format_temperature_c(float(s["air_temp_c"]) + 273.15)
	_time_label.text = "%s   %s" % [s["clock_text"], temperature]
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
	_menu_box.add_child(_heading("Time of day"))
	_slider = HSlider.new()
	_slider.editable = not bool(s.get("server_authoritative", false))
	_slider.min_value = 0.0
	_slider.max_value = 24.0
	_slider.step = 0.25
	_slider.value = float(s["local_time_h"])
	_slider.custom_minimum_size = Vector2(260, 20)
	_slider.value_changed.connect(_on_slider)
	_menu_box.add_child(_slider)
	var groups := {"time": null, "rate": null, "temp": null, "weather": null}
	for item in sky.get_menu():
		var group: String = item["group"]
		if not groups.has(group):
			continue
		if groups[group] == null:
			if group == "rate":
				_menu_box.add_child(_heading("Time speed (also road drying, snow melt)"))
			elif group == "temp":
				_menu_box.add_child(_heading("Temperature"))
			elif group == "weather":
				_menu_box.add_child(_heading("Weather"))
			var flow := HFlowContainer.new()
			_menu_box.add_child(flow)
			groups[group] = flow
		var button := Button.new()
		button.text = item["label"]
		button.toggle_mode = group != "time"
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
