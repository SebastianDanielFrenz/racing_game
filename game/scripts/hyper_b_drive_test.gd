extends SceneTree
# game/scripts/hyper_b_drive_test.gd - scripted flat-world drive for a new car (written for Hyper B):
#   godot --path game --script res://scripts/hyper_b_drive_test.gd -- --flat --vehicle car_hyper_b --hb-out <dir>
# Full throttle on auto-shift for 11 s, hard braking to a stop (the active aero's airbrake request should raise the flap),
# then a steady left turn at part throttle. Prints RG_HB lines with the simulation's own numbers; two screenshots.
# Decides nothing: PASS means only "moved off, stopped again, turned, stayed upright".

const TIMEOUT_S := 200.0
var main: Node
var sim: Node
var out_dir := ""
var failures: Array[String] = []
var _started_ms := 0
var _cam: Camera3D

func _initialize() -> void:
	_run.call_deferred()

func _arg(name: String) -> String:
	var a := OS.get_cmdline_user_args()
	var i := a.find(name)
	return a[i + 1] if i >= 0 and i + 1 < a.size() else ""

func _check(ok: bool, what: String) -> void:
	print("RG_HB %s: %s" % ["ok" if ok else "FAIL", what])
	if not ok:
		failures.append(what)

func _speed() -> float:
	return float(sim.get_body_speed_mps("chassis"))

func _line(tag: String) -> void:
	var a: Dictionary = sim.get_aero_state()
	var pose: Dictionary = sim.get_chassis_session_pose()
	var p := "(%.1f, %.1f, %.2f) yaw %.0f" % [float(pose.get("x", 0.0)), float(pose.get("y", 0.0)), float(pose.get("z", 0.0)), float(pose.get("yaw_deg", 0.0))]
	var up: Vector3 = sim.get_body_transform("chassis").basis.z
	print("RG_HB %s t=%.1f v=%.1f km/h downforce=%.0f N drag=%.0f N front=%.2f flap=%.1f deg up_y=%.3f pos=%s" % [tag, float(sim.get_sim_time()),
		_speed() * 3.6, float(a.get("downforce_n", 0.0)), float(a.get("drag_n", 0.0)), float(a.get("front_balance", 0.0)),
		float(a.get("wing_pitch_offset_deg", 0.0)), up.y, p])

func _sim_wait(seconds: float) -> void:
	var t0 := float(sim.get_sim_time())
	while float(sim.get_sim_time()) - t0 < seconds:
		await process_frame
		if (Time.get_ticks_msec() - _started_ms) / 1000.0 > TIMEOUT_S:
			return

func _controls(throttle: float, brake: float, steer: float) -> void:
	main.scripted_controls = {"throttle": throttle, "brake": brake, "handbrake": 0.0, "steer": steer, "clutch": 0.0, "ignition": 1.0, "assist.auto_shift": 1.0}

func _shot(file_name: String, back: float, side: float, height: float) -> void:
	if out_dir == "":
		return
	if _cam == null:
		_cam = Camera3D.new()
		_cam.fov = 40.0
		_cam.far = 3000.0
		root.add_child(_cam)
	_cam.make_current()
	for _i in range(4):
		var car: Transform3D = sim.get_body_transform("chassis")
		_cam.global_position = car.origin - car.basis.x * back - car.basis.y * side + Vector3.UP * height
		_cam.look_at(car.origin - car.basis.x * (1.6 if back < 4.5 else 0.0) + Vector3.UP * 0.2, Vector3.UP)
		await process_frame
	root.get_viewport().get_texture().get_image().save_png(out_dir.path_join(file_name))
	print("RG_HB shot %s" % out_dir.path_join(file_name))

func _run() -> void:
	_started_ms = Time.get_ticks_msec()
	out_dir = _arg("--hb-out")
	if out_dir != "":
		DirAccess.make_dir_recursive_absolute(out_dir)
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while main.get("world_state") != "running":
		await process_frame
		if (Time.get_ticks_msec() - began) / 1000.0 > 150.0:
			push_error("RG_HB world did not start")
			quit(1)
			return
	sim = main.get_simulation()
	_controls(0.0, 1.0, 0.0)
	await _sim_wait(2.0)
	_line("rest")
	# 1. full throttle, auto-shift
	_controls(1.0, 0.0, 0.0)
	var v100 := -1.0
	var v200 := -1.0
	var t0 := float(sim.get_sim_time())
	for i in range(22):
		await _sim_wait(0.5)
		var t := float(sim.get_sim_time()) - t0
		if v100 < 0.0 and _speed() * 3.6 >= 100.0:
			v100 = t
		if v200 < 0.0 and _speed() * 3.6 >= 200.0:
			v200 = t
		if i % 2 == 1:
			_line("accel")
		if i == 13:
			await _shot("hb_at_speed.png", 5.5, 4.5, 1.6)
	var vmax := _speed() * 3.6
	print("RG_HB accel result: 0-100 within %.1f s, 0-200 within %.1f s (0.5 s steps), %.0f km/h after 11 s" % [v100, v200, vmax])
	_check(vmax > 150.0, "the car accelerates past 150 km/h in 11 s (%.0f)" % vmax)
	# 2. hard braking; the airbrake request should lift the flap
	_controls(0.0, 1.0, 0.0)
	var flap_max := 0.0
	var tb := float(sim.get_sim_time())
	var shot_done := false
	while _speed() > 0.5 and float(sim.get_sim_time()) - tb < 15.0:
		await process_frame
		flap_max = maxf(flap_max, float(sim.get_aero_state().get("wing_pitch_offset_deg", 0.0)))
		if not shot_done and float(sim.get_sim_time()) - tb > 1.2:
			shot_done = true
			_line("braking")
			await _shot("hb_braking_flap.png", 4.2, 1.6, 1.25)
	print("RG_HB braking result: stopped from %.0f km/h in %.1f s, flap peak %.1f deg" % [vmax, float(sim.get_sim_time()) - tb, flap_max])
	_check(_speed() <= 0.5, "the car stops")
	_check(flap_max > 20.0, "the flap rises under braking (peak %.1f deg)" % flap_max)
	# 3. steady left turn
	_controls(0.35, 0.0, 0.25)
	for i in range(8):
		await _sim_wait(1.0)
		_line("turn")
	var up: Vector3 = sim.get_body_transform("chassis").basis.z
	_check(up.y > 0.9, "the car is upright after the turn (up.y %.3f)" % up.y)
	_check(_speed() > 3.0, "the car moves in the turn (%.0f km/h)" % (_speed() * 3.6))
	main.scripted_controls = {}
	print("RG_HB %s failures=%d" % ["PASS" if failures.is_empty() else "FAIL", failures.size()])
	quit(0 if failures.is_empty() else 1)
