extends SceneTree
# Drives full throttle straight from a spawn into a tile without height data (NoData) and logs
# position/z/speed/wheel load/streaming status every 0.25 s of sim time. Env: RG_ET_X, RG_ET_Y, RG_ET_YAW, RG_ET_DIST (m).
var main: Node
var began := Time.get_ticks_msec()

func _initialize() -> void:
	_run.call_deferred()

func _fail(message: String) -> void:
	push_error("RG_EMPTY_TILE " + message)
	quit(1)

func _run() -> void:
	var x := float(OS.get_environment("RG_ET_X")) if OS.get_environment("RG_ET_X") != "" else -10398.3
	var y := float(OS.get_environment("RG_ET_Y")) if OS.get_environment("RG_ET_Y") != "" else 7850.2
	var yaw := float(OS.get_environment("RG_ET_YAW")) if OS.get_environment("RG_ET_YAW") != "" else -24.7
	var dist := float(OS.get_environment("RG_ET_DIST")) if OS.get_environment("RG_ET_DIST") != "" else 1100.0
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	while main.world_state != "running":
		if main.world_state == "failed" or Time.get_ticks_msec() - began > 300000:
			_fail("world failed to become ready")
			return
		await process_frame
	var sim: Node = main.get_simulation()
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 1.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0, "starter": 0.0, "assist.auto_shift": 1.0}
	# candidates: distances t (m) along the line from (x,y) backwards ("RG_ET_TS"); the first that has ground is used
	var ts: PackedStringArray = (OS.get_environment("RG_ET_TS") if OS.get_environment("RG_ET_TS") != "" else "0").split(",")
	var back := Vector2(-cos(deg_to_rad(yaw)), -sin(deg_to_rad(yaw)))
	var ok := false
	for ts_s in ts:
		var cx := x + back.x * float(ts_s)
		var cy := y + back.y * float(ts_s)
		var ss0: Dictionary = sim.get_streaming_status()
		var before: int = ss0.get("relocations", 0)
		var fails0: int = ss0.get("relocate_failures", 0)
		sim.relocate_vehicle(cx, cy, yaw)
		var mark := Time.get_ticks_msec()
		while true:
			var ss1: Dictionary = sim.get_streaming_status()
			if int(ss1.get("relocations", 0)) > before:
				ok = true
				break
			if int(ss1.get("relocate_failures", 0)) > fails0:
				print("RG_EMPTY_TILE candidate back=%s (%.1f, %.1f): no ground" % [ts_s, cx, cy])
				break
			if Time.get_ticks_msec() - mark > 90000:
				_fail("relocation timed out")
				return
			await process_frame
		if ok:
			x = cx
			y = cy
			print("RG_EMPTY_TILE candidate back=%s (%.1f, %.1f): relocated" % [ts_s, cx, cy])
			break
	if not ok:
		_fail("no candidate had ground")
		return
	var t0: float = sim.get_sim_time()
	var wall := Time.get_ticks_msec()
	var next_log := 0.0
	for _i in range(10):
		await process_frame
	var start := Vector3(x, y, 0.0)
	print("RG_EMPTY_TILE start x=%.1f y=%.1f z=%.2f yaw=%.1f" % [start.x, start.y, start.z, yaw])
	var min_z := 1e9
	var max_z := -1e9
	var done := false
	while not done:
		await process_frame
		var t: float = sim.get_sim_time() - t0
		main.scripted_controls = {"throttle": 1.0 if t > 1.0 else 0.0, "brake": 0.0 if t > 1.0 else 1.0, "handbrake": 0.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0, "starter": 1.0 if t < 1.5 else 0.0, "assist.auto_shift": 1.0}
		var pos: Vector3 = main.chassis_session_position()
		var d := Vector2(pos.x - start.x, pos.y - start.y).length()
		min_z = minf(min_z, pos.z)
		max_z = maxf(max_z, pos.z)
		if t >= next_log:
			next_log = t + 0.25
			var ss: Dictionary = sim.get_streaming_status()
			var load_sum := 0.0
			for wheel in range(sim.get_vehicle_wheel_count(main.VEHICLE_NAME)):
				load_sum += sim.get_wheel_load_n(main.VEHICLE_NAME, wheel)
			var up_y: float = sim.get_body_transform("chassis").basis.y.y
			print("RG_EMPTY_TILE t=%.2f d=%.0f x=%.1f y=%.1f z=%.2f v=%.1f load=%.0f up=%.2f falls=%d misses=%d gate=%s" % [t, d, pos.x, pos.y, pos.z, sim.get_body_speed_mps("chassis"), load_sum, up_y, int(ss.get("falls", 0)), int(ss.get("fill_misses", 0)), str(ss)])
		if d > dist or t > 150.0:
			done = true
		if Time.get_ticks_msec() - wall > 240000:
			_fail("wall timeout")
			return
	print("RG_EMPTY_TILE result=done min_z=%.2f max_z=%.2f" % [min_z, max_z])
	quit(0)
