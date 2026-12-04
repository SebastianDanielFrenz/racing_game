extends Node
# game/scripts/telemetry_shots.gd - `--telemetry-shots <dir>` (needs a real window; run it off screen): switches the telemetry
# overlay on in the running game and saves one PNG per tab: telemetry_<tab>_<width>x<height>.png. Prints RG_TELEMETRY_SHOT lines.

const TIMEOUT_S := 300.0

var main: Node
var out_dir: String = ""

func _ready() -> void:
	_run.call_deferred()

func _frames(n: int) -> void:
	for _i in range(n):
		await get_tree().process_frame

func _run() -> void:
	var guard := get_tree().create_timer(TIMEOUT_S)
	guard.timeout.connect(func():
		print("RG_TELEMETRY_SHOT FAIL timeout")
		get_tree().quit(1))
	DirAccess.make_dir_recursive_absolute(out_dir)
	var simulation: Node = main.get_simulation()
	while not (simulation.is_running() and simulation.get_step_count() > 240):
		await _frames(2)
	# Drive a little first (throttle with a gentle bend, auto-shift) so the values are not all zero.
	main.scripted_controls = {"throttle": 0.6, "steer": 0.1, "brake": 0.0, "handbrake": 0.0, "clutch": 0.0, "ignition": 1.0, "assist.auto_shift": 1.0}
	var drive_until: float = float(simulation.get_sim_time()) + 6.0
	while float(simulation.get_sim_time()) < drive_until:
		await _frames(4)
	var overlay: CanvasLayer = main.get_telemetry()
	overlay.enabled = true
	var names: PackedStringArray = simulation.get_telemetry_tab_names()
	var size := get_viewport().get_visible_rect().size
	for i in range(names.size()):
		overlay.set_tab(i)
		await _frames(8)
		await RenderingServer.frame_post_draw
		var path := out_dir.path_join("telemetry_%s_%dx%d.png" % [str(names[i]).to_lower(), int(size.x), int(size.y)])
		var err := get_viewport().get_texture().get_image().save_png(path)
		print("RG_TELEMETRY_SHOT %s err=%d rows=%s" % [path, err, str(simulation.get_telemetry(main.VEHICLE_NAME).get("wheels", []).size())])
	main.scripted_controls = {}
	print("RG_TELEMETRY_SHOT done")
	get_tree().quit(0)
