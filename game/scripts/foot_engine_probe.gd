extends SceneTree
# game/scripts/foot_engine_probe.gd - what the parked car does while the player is on foot (needs a real renderer):
#   godot --path game --script res://scripts/foot_engine_probe.gd -- --flat --vehicle car_hyper_n2o
# Prints RG_FOOT lines: the car's powertrain state every second through idle, "engine off", getting out and walking.
var main: Node
var sim: Node

func _initialize() -> void:
	_run.call_deferred()

func _frames(n: int) -> void:
	for i in n:
		await process_frame

func _line(tag: String) -> void:
	var pt: Dictionary = sim.get_vehicle_powertrain(main.VEHICLE_NAME)
	var ms: Dictionary = sim.get_mode_state()
	print("RG_FOOT %-18s v=%.1f req_kw=%.0f mode=%s gear=%d sel=%d rpm=%.0f eng_state=%s ice_req=%s ready=%s soc=%.2f motor_rpm=%.0f park=%.0f clutch=%.2f grind=%s starter=%s ign=%.0f rdy_ch=%.0f thr=%.2f brk=%.2f hb=%.2f" % [
		tag, sim.get_body_speed_mps("chassis"), float(pt.get("hybrid_requested_power_kw", 0.0)), str(sim.get_player_mode()), int(pt.get("gear", 0)), int(pt.get("transmission_selector", 0)), float(pt.get("rpm", 0.0)), str(pt.get("engine_state", "?")),
		str(pt.get("hybrid_ice_requested", false)), str(pt.get("electric_ready", false)), float(pt.get("battery_soc", 0.0)), float(pt.get("motor_rpm", 0.0)),
		float(pt.get("park_lock_engaged", 0.0)), float(pt.get("clutch_engagement", 0.0)), str(pt.get("grind_active", false)), str(pt.get("starter_active", false)), sim.get_control("ignition"), sim.get_control("electric.ready"),
		sim.get_control("throttle"), sim.get_control("brake"), sim.get_control("handbrake")])

func _seconds(n: int, tag: String) -> void:
	for i in n:
		await _frames(60)
		_line(tag)

func _run() -> void:
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while true:
		await process_frame
		if Time.get_ticks_msec() - began > 180000:
			push_error("RG_FOOT timeout")
			quit(1)
			return
		if main.get("world_state") == "running":
			break
	sim = main._simulation
	var drive_mode := OS.get_environment("RG_PROBE_DRIVE_MODE")
	if drive_mode != "":
		sim.set_control("assist.drive_mode", float(drive_mode))
	await _seconds(4, "idle drive")
	print("RG_FOOT keys: ", sim.get_vehicle_powertrain(main.VEHICLE_NAME).keys())
	# Drive: D and full throttle for a while, then stop with the brake.
	sim.set_control("park_lock", 0.0)
	sim.set_control("gear_request", 1.0)
	main.scripted_controls = {"throttle": 1.0, "brake": 0.0, "handbrake": 0.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0, "starter": 0.0}
	await _seconds(12, "D full throttle")
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 0.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0, "starter": 0.0}
	await _seconds(10, "braking")
	await _seconds(3, "braked, stopped")
	print("RG_FOOT get out -> %s" % sim.set_player_mode("on_foot"))
	await _seconds(6, "on foot")
	var out := OS.get_environment("RG_PROBE_SHOT")
	if out != "":
		root.get_viewport().get_texture().get_image().save_png(out)
	await _seconds(6, "on foot")
	quit(0)
