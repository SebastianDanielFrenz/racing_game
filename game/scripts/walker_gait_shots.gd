extends SceneTree
# game/scripts/walker_gait_shots.gd - the on-foot player in the flat world: idle, walk, run, jump (needs a real
# renderer):
#   godot --path game --script res://scripts/walker_gait_shots.gd -- --flat --out-dir <dir>
# Gets out of the car, then scripts the walking input (main.scripted_walk: run = the Shift/gamepad run input) and
# jump requests, saving walker_<phase>.png and printing RG_WALKER_GAIT lines with the walker's real speed/height.
var main: Node
var sim: Node

func _arg(name: String) -> String:
	var a := OS.get_cmdline_user_args()
	var i := a.find(name)
	return a[i + 1] if i >= 0 and i + 1 < a.size() else ""

func _initialize() -> void:
	_run.call_deferred()

func _frames(n: int) -> void:
	for i in n:
		await process_frame

func _shot(phase: String) -> void:
	await _frames(3)
	var ws: Dictionary = sim.get_walker_state()
	var v: Vector3 = ws.get("velocity", Vector3.ZERO)
	print("RG_WALKER_GAIT %s speed=%.2f vz=%.2f feet_y=%.2f grounded=%s" % [phase, Vector2(v.x, v.z).length(), v.y, ws["position"].y, str(ws.get("grounded"))])
	var out := _arg("--out-dir")
	if out != "":
		root.get_viewport().get_texture().get_image().save_png(out.path_join("walker_%s.png" % phase))

func _run() -> void:
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while true:
		await process_frame
		if Time.get_ticks_msec() - began > 120000:
			push_error("RG_WALKER_GAIT timeout")
			quit(1)
			return
		if main.get("world_state") == "running":
			break
	sim = main._simulation
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 1.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0, "starter": 0.0}
	await _frames(60)
	print("RG_WALKER_GAIT get out -> %s" % sim.set_player_mode("on_foot"))
	var guard := 0
	while sim.get_walker_state().is_empty() and guard < 600:
		await process_frame
		guard += 1
	await _frames(90)
	var ws: Dictionary = sim.get_walker_state()
	if ws.is_empty():
		push_error("RG_WALKER_GAIT no walker")
		quit(1)
		return
	var away: Vector3 = ws["position"] - ws["car_position"]
	away.y = 0.0
	away = away.normalized()
	await _shot("idle")
	main.scripted_walk = {"move_right": 0.0, "move_forward": 1.0, "look": away, "run": false}
	await _frames(150)
	await _shot("walk")
	main.scripted_walk = {"move_right": 0.0, "move_forward": 1.0, "look": away, "run": true}
	await _frames(150)
	await _shot("run")
	# Jump while running, then stop and report the speed ramp-down.
	sim.request_walker_jump()
	await _frames(14)
	await _shot("jump_rising")
	await _frames(12)
	await _shot("jump_falling")
	await _frames(40)
	main.scripted_walk = {"move_right": 0.0, "move_forward": 0.0, "look": away, "run": false}
	await _frames(12)
	await _shot("stopping")
	quit(0)
