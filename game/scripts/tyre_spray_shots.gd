extends Node
# game/scripts/tyre_spray_shots.gd - `--tyre-spray-shots <dir>`: drives the car straight at a held speed on a forced water film /
# snow depth (RgSimulation.set_tyre_spray_override, shots only) and saves PNGs from behind (rear view) plus a side view, with
# RG_SPRAY lines (particle counts from the law, the node's CPU cost, frame time with the spray on and off).
# `--tyre-spray-shots-only a,b` runs a subset. Needs a real window; run it off screen (--position 30000,30000).
const TIMEOUT_S := 900.0
var main: Node
var out_dir := ""
var only: PackedStringArray = []

var _cam: Camera3D
var _mode := ""   # "rear" (6.5 m behind, 1.3 m up), "side" (7 m to the left), "" = the game's camera

# name, water film mm, snow depth mm, speed km/h, view
const CASES := [
	["wet05_50", 0.5, 0.0, 50.0, "rear"], ["wet05_150", 0.5, 0.0, 150.0, "rear"],
	["wet2_50", 2.0, 0.0, 50.0, "rear"], ["wet2_150", 2.0, 0.0, 150.0, "rear"], ["wet2_150_side", 2.0, 0.0, 150.0, "side"],
	["snow2_50", 0.0, 20.0, 50.0, "rear"], ["snow2_150", 0.0, 20.0, 150.0, "rear"],
	["snow20_50", 0.0, 200.0, 50.0, "rear"], ["snow20_150", 0.0, 200.0, 150.0, "rear"],
	["snow100_50", 0.0, 1000.0, 50.0, "rear"], ["snow100_150", 0.0, 1000.0, 150.0, "rear"], ["snow100_150_side", 0.0, 1000.0, 150.0, "side"],
	["dry_150", 0.0, 0.0, 150.0, "rear"],
]

func _ready() -> void:
	_run.call_deferred()

func _frames(n: int) -> void:
	for _i in range(n):
		await get_tree().process_frame

func _wait_sim(sim: Node, seconds: float) -> void:
	var until: float = float(sim.get_sim_time()) + seconds
	while float(sim.get_sim_time()) < until:
		await _frames(2)

func _want(n: String) -> bool:
	return only.is_empty() or n in only

func _g(v: Vector3) -> Vector3:
	return Vector3(-v.y, v.z, -v.x)

func _process(_d: float) -> void:
	if _mode == "":
		return
	var sim: Node = main.get_simulation()
	var m: Dictionary = sim.get_camera_motion_sample()
	var fwd := _g(m.get("forward", Vector3(1, 0, 0)))
	fwd.y = 0.0
	fwd = fwd.normalized()
	var left := _g(m.get("left", Vector3(0, 1, 0)))
	left.y = 0.0
	left = left.normalized()
	var pos: Vector3 = main.get_body_visuals().get_vehicle_visual().global_position
	if _cam == null:
		_cam = Camera3D.new()
		_cam.fov = 62.0
		add_child(_cam)
	if _mode == "rear":
		_cam.global_position = pos - fwd * 6.5 + Vector3.UP * 1.3
		_cam.look_at(pos - fwd * 1.5 + Vector3.UP * 0.5, Vector3.UP)
	else:
		_cam.global_position = pos + left * 7.5 + Vector3.UP * 1.2 - fwd * 2.0
		_cam.look_at(pos - fwd * 2.5 + Vector3.UP * 0.4, Vector3.UP)
	_cam.current = true

func _cam_off() -> void:
	_mode = ""
	var c: Camera3D = main._director.active_camera()
	if c != null:
		c.make_current()

func _controls(extra: Dictionary) -> void:
	var c := {"throttle": 0.0, "steer": 0.0, "brake": 0.0, "handbrake": 0.0, "clutch": 0.0, "ignition": 1.0,
		"assist.auto_shift": 1.0, "assist.auto_clutch": 1.0, "gear_request": -100.0, "assist.traction_control": 1.0, "assist.abs": 0.0, "assist.launch_control": 0.0}
	c.merge(extra, true)
	main.scripted_controls = c

func _reset_car(sim: Node) -> void:
	main.scripted_controls = {}
	sim.reset_vehicle_to_spawn()
	await _wait_sim(sim, 1.5)
	_controls({"brake": 1.0, "handbrake": 1.0})
	await _wait_sim(sim, 2.0)
	_controls({})
	await _wait_sim(sim, 0.5)

func _hold_speed(sim: Node, v_target: float, seconds: float) -> void:
	var t := 0.0
	while t < seconds:
		var v := float(sim.get_body_speed_mps("chassis"))
		var thr := clampf((v_target - v) * 0.35 + 0.12, 0.0, 1.0)
		var brk := clampf((v - v_target - 1.5) * 0.15, 0.0, 0.5)
		_controls({"throttle": thr, "brake": brk})
		await _wait_sim(sim, 0.1)
		t += 0.1

func _shot(n: String) -> void:
	await _frames(3)
	await RenderingServer.frame_post_draw
	var size := get_viewport().get_visible_rect().size
	var path := out_dir.path_join("%s_%dx%d.png" % [n, int(size.x), int(size.y)])
	print("RG_SPRAY SHOT %s err=%d" % [path, get_viewport().get_texture().get_image().save_png(path)])

func _case(c: Array) -> void:
	var sim: Node = main.get_simulation()
	var spray: Node = main._tyre_spray
	await _reset_car(sim)
	sim.set_tyre_spray_override(float(c[1]), float(c[2]))
	main._drive_view = "chase"
	_mode = String(c[4])
	var vt := float(c[3]) / 3.6
	await _hold_speed(sim, vt, 14.0 if vt > 30.0 else 8.0)
	await _hold_speed(sim, vt, 2.0)
	var d: Array = spray.last_dump
	var parts := PackedStringArray()
	for wi in range(d.size()):
		var ch: Array = d[wi]["channels"]
		parts.append("w%d%s[%s]" % [wi, "R" if d[wi]["rear"] else "F", " ".join(PackedStringArray([
			"water %.0f/s" % float(ch[0]["rate_per_s"]), "mist %.0f/s" % float(ch[1]["rate_per_s"]), "snow %.0f/s" % float(ch[2]["rate_per_s"]), "dust %.0f/s" % float(ch[3]["rate_per_s"])]))])
	print("RG_SPRAY %s v=%.1f %s" % [String(c[0]), float(sim.get_body_speed_mps("chassis")), " ".join(parts)])
	print("RG_SPRAY STATE %s" % spray.debug_state())
	await _shot(String(c[0]))
	_cam_off()
	sim.set_tyre_spray_override(-1.0, -1.0)

# Frame time with the spray off and on at a wet 150 km/h run (the same scene, the same camera).
func _cost() -> void:
	var sim: Node = main.get_simulation()
	var spray: Node = main._tyre_spray
	await _reset_car(sim)
	var cs := OS.get_environment("RG_COST_SNOW")
	if cs != "":
		sim.set_tyre_spray_override(0.0, float(cs))
	else:
		sim.set_tyre_spray_override(2.0, 0.0)
	main._drive_view = "chase"
	_mode = "rear"
	await _hold_speed(sim, 150.0 / 3.6, 14.0)
	for state in [false, true, false, true]:
		spray.enabled = state
		await _frames(30)
		var t0 := Time.get_ticks_usec()
		var n := 240
		for _i in range(n):
			await get_tree().process_frame
		var ms := float(Time.get_ticks_usec() - t0) / 1000.0 / float(n)
		print("RG_SPRAY COST spray=%s frame=%.2fms node_cpu=%.3fms" % [str(state), ms, float(spray.stats().get("avg_ms", 0.0))])
	spray.enabled = true
	_cam_off()
	sim.set_tyre_spray_override(-1.0, -1.0)

func _run() -> void:
	var guard := get_tree().create_timer(TIMEOUT_S)
	guard.timeout.connect(func():
		print("RG_SPRAY FAIL timeout")
		get_tree().quit(1))
	DirAccess.make_dir_recursive_absolute(out_dir)
	var sim: Node = main.get_simulation()
	while not (sim.is_running() and sim.get_step_count() > 240):
		await _frames(2)
	await _wait_sim(sim, 2.0)
	for child in main.get_children():
		if child is CanvasLayer:
			child.visible = false
	var spray: Node = main._tyre_spray
	print("RG_SPRAY ready=%s" % str(spray != null and spray.is_ready()))
	for c in CASES:
		if _want(String(c[0])):
			await _case(c)
	if _want("cost"):
		await _cost()
	print("RG_SPRAY DONE")
	get_tree().quit(0)
