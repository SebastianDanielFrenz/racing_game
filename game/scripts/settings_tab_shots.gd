extends Node
# `--settings-tab-shots <dir>` (needs a real window; run with --shell-user-dir <isolated dir> --resolution 1280x720):
# opens the settings screen from the main menu and saves one PNG per tab: settings_<tab>.png.
var main: Node
var out_dir: String = ""

func _ready() -> void:
	_run.call_deferred()

func _frames(n: int) -> void:
	for _i in range(n):
		await get_tree().process_frame

func _seconds(s: float) -> void:
	var deadline := Time.get_ticks_msec() + int(s * 1000.0)
	while Time.get_ticks_msec() < deadline:
		await get_tree().process_frame

func _run() -> void:
	var guard := get_tree().create_timer(60.0)
	guard.timeout.connect(func():
		print("RG_SETTINGS_SHOT FAIL timeout")
		get_tree().quit(1))
	DirAccess.make_dir_recursive_absolute(out_dir)
	await _seconds(3.0)
	var ui: CanvasLayer = main.get_shell_ui()
	var open: Button = ui.get_button("settings")
	if open == null:
		print("RG_SETTINGS_SHOT FAIL no settings button (has %s)" % ", ".join(ui.button_ids()))
		get_tree().quit(1)
		return
	open.pressed.emit()
	await _seconds(0.6)
	await RenderingServer.frame_post_draw
	get_viewport().get_texture().get_image().save_png(out_dir.path_join("settings_open.png"))
	var ids: Array = []
	for id in ui.button_ids():
		if str(id).begins_with("tab_"):
			ids.append(str(id))
	print("RG_SETTINGS_SHOT tabs=%s" % ", ".join(ids))
	for id in ids:
		ui.get_button(id).pressed.emit()
		await _frames(4)
		await RenderingServer.frame_post_draw
		var path := out_dir.path_join("settings_%s.png" % id.substr(4))
		print("RG_SETTINGS_SHOT %s err=%d" % [path, get_viewport().get_texture().get_image().save_png(path)])
	# LB / RB step the tab
	var before: String = str(ui._settings_tab)
	ui.settings_step_tab(1)
	print("RG_SETTINGS_SHOT step %s -> %s" % [before, ui._settings_tab])
	get_tree().quit(0)
