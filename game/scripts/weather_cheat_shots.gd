extends Node
# game/scripts/weather_cheat_shots.gd - `--weather-cheat-shots <dir>` (needs a real window; run it off screen): opens the
# weather menu and the cheat panel in the running game, applies a cheat (rain, 150 m view, snow depth), saves
# weather_cheat_panel_<w>x<h>.png and fog_<w>x<h>.png, then presses "Normal weather" and checks the weather came back.
# Prints RG_WEATHER_CHEAT lines (PASS / FAIL).

const TIMEOUT_S := 240.0
var main: Node
var out_dir: String = ""
var _failed := false

func _ready() -> void:
	_run.call_deferred()

func _frames(n: int) -> void:
	for _i in range(n):
		await get_tree().process_frame

func _wait_sim(simulation: Node, seconds: float) -> void:
	var until: float = float(simulation.get_sim_time()) + seconds
	while float(simulation.get_sim_time()) < until:
		await _frames(4)

func _check(ok: bool, what: String) -> void:
	print("RG_WEATHER_CHEAT %s %s" % ["PASS" if ok else "FAIL", what])
	if not ok:
		_failed = true

func _shot(name: String) -> void:
	await _frames(8)
	await RenderingServer.frame_post_draw
	var size := get_viewport().get_visible_rect().size
	var path := out_dir.path_join("%s_%dx%d.png" % [name, int(size.x), int(size.y)])
	print("RG_WEATHER_CHEAT SHOT %s err=%d" % [path, get_viewport().get_texture().get_image().save_png(path)])

func _run() -> void:
	var guard := get_tree().create_timer(TIMEOUT_S)
	guard.timeout.connect(func():
		print("RG_WEATHER_CHEAT FAIL timeout")
		get_tree().quit(1))
	DirAccess.make_dir_recursive_absolute(out_dir)
	var simulation: Node = main.get_simulation()
	while not (simulation.is_running() and simulation.get_step_count() > 240):
		await _frames(2)
	var widget: CanvasLayer = main._weather_widget
	widget.toggle_menu()
	widget.toggle_cheats()
	var panel: PanelContainer = widget.cheat_panel()
	await _frames(4)
	_check(panel.visible, "cheat panel visible")
	_check(panel.blocked_reason() == "", "panel not blocked (" + panel.blocked_reason() + ")")
	var before: Dictionary = simulation.get_weather_state()
	panel.set_value("rain_mm_h", 12.0)
	panel.set_value("visibility_m", 150.0)
	panel.set_value("air_temp_c", 6.0)
	panel.set_value("rh_pct", 95.0)
	panel.set_value("wind_m_s", 8.0)
	panel.press_apply()
	panel.press_snow()
	await _wait_sim(simulation, 3.0)
	await _frames(20)
	var during: Dictionary = simulation.get_weather_state()
	_check(bool(during.get("cheat_active", false)), "cheat active")
	_check(absf(float(during.get("visibility_m", 0.0)) - 150.0) < 1.0, "visibility 150 m (%s)" % str(during.get("visibility_m")))
	_check(float(during.get("precip_mm_h", 0.0)) > 5.0, "rain applied (%s mm/h)" % str(during.get("precip_mm_h")))
	_check(str(during.get("label", "")) == "Heavy rain", "label follows the rain (%s)" % str(during.get("label")))
	var env: Environment = main._sky.environment
	_check(env.fog_enabled and absf(env.fog_density - 3.912 / 150.0) < 1e-3, "fog density 3.912 / V (%s)" % str(env.fog_density))
	await _shot("weather_cheat_panel")
	panel.press_normal()
	await _wait_sim(simulation, 3.0)
	await _frames(20)
	var after: Dictionary = simulation.get_weather_state()
	_check(not bool(after.get("cheat_active", true)), "cheat released")
	_check(float(after.get("visibility_m", 0.0)) > 1000.0, "visibility back (%s)" % str(after.get("visibility_m")))
	_check(float(after.get("precip_mm_h", 99.0)) < 5.0 or float(before.get("precip_mm_h", 0.0)) >= 5.0, "rain gone")
	print("RG_WEATHER_CHEAT done failed=%s" % str(_failed))
	get_tree().quit(1 if _failed else 0)
