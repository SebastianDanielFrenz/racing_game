extends SceneTree
# game/scripts/hyper_b_corner_test.gd - steady high-speed corner on the flat world:
#   godot --path game --script res://scripts/hyper_b_corner_test.gd -- --flat --vehicle car_hyper_b [--hb-speed 200] [--hb-radius 300]
# Accelerates straight to the target speed, then holds a left circle: steering follows the yaw rate v / R (PI on the yaw-rate
# error), throttle holds the speed (PI). After 6 s of settling it measures 14 s and prints the simulation's own numbers:
# speed, yaw rate, lateral acceleration, body slip angle (velocity direction against heading), per-axle tyre slip angles,
# steering input, downforce and its front share. Decides nothing except "held the circle and stayed upright".

const TIMEOUT_S := 200.0
var main: Node
var sim: Node
var _started_ms := 0

func _initialize() -> void:
	_run.call_deferred()

func _arg(name: String, fallback: float) -> float:
	var a := OS.get_cmdline_user_args()
	var i := a.find(name)
	return float(a[i + 1]) if i >= 0 and i + 1 < a.size() else fallback

func _speed() -> float:
	return float(sim.get_body_speed_mps("chassis"))

func _controls(throttle: float, brake: float, steer: float) -> void:
	main.scripted_controls = {"throttle": throttle, "brake": brake, "handbrake": 0.0, "steer": steer, "clutch": 0.0, "ignition": 1.0, "assist.auto_shift": 1.0}

func _timed_out() -> bool:
	return (Time.get_ticks_msec() - _started_ms) / 1000.0 > TIMEOUT_S

func _run() -> void:
	_started_ms = Time.get_ticks_msec()
	var v_target := _arg("--hb-speed", 200.0) / 3.6
	var radius := _arg("--hb-radius", 300.0)
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	while main.get("world_state") != "running":
		await process_frame
		if _timed_out():
			push_error("RG_HBC world did not start")
			quit(1)
			return
	sim = main.get_simulation()
	var name: String = main.VEHICLE_NAME
	_controls(0.0, 1.0, 0.0)
	var t_hold := float(sim.get_sim_time())
	while float(sim.get_sim_time()) - t_hold < 2.0:
		await process_frame
	# straight to the target speed
	while _speed() < v_target and not _timed_out():
		_controls(1.0, 0.0, 0.0)
		await process_frame
	var pose0: Dictionary = sim.get_chassis_session_pose()
	print("RG_HBC at speed: %.0f km/h after %.0f m" % [_speed() * 3.6, float(pose0.get("x", 0.0))])
	# the circle
	var steer := 0.0
	var steer_i := 0.0
	var thr_i := 0.3
	var last_t := float(sim.get_sim_time())
	var last_yaw := float(pose0.get("yaw_deg", 0.0))
	var yaw_rate := 0.0
	var t_turn := last_t
	var n := 0
	var sum := {"v": 0.0, "r": 0.0, "beta": 0.0, "steer": 0.0, "af": 0.0, "ar": 0.0, "down": 0.0, "front": 0.0, "thr": 0.0}
	var beta_max := 0.0
	var beta_min := 0.0
	var r_min := 1e9
	var r_max := -1e9
	var up_min := 1.0
	var next_print := 0.0
	while float(sim.get_sim_time()) - t_turn < 20.0 and not _timed_out():
		await process_frame
		var t := float(sim.get_sim_time())
		var dt := t - last_t
		if dt < 0.004:
			continue
		var pose: Dictionary = sim.get_chassis_session_pose()
		var yaw := float(pose.get("yaw_deg", 0.0))
		var dyaw := wrapf(yaw - last_yaw, -180.0, 180.0)
		yaw_rate = lerpf(yaw_rate, deg_to_rad(dyaw) / dt, 0.3)
		last_t = t
		last_yaw = yaw
		var v := _speed()
		var want := v / radius
		var err := want - yaw_rate
		steer_i = clampf(steer_i + 0.25 * err * dt, -0.3, 0.3)
		steer = clampf(steer_i + 0.15 * err, -0.3, 0.3)
		var verr := v_target - v
		thr_i = clampf(thr_i + 0.05 * verr * dt, 0.0, 1.0)
		var throttle := clampf(thr_i + 0.15 * verr, 0.0, 1.0)
		_controls(throttle, 0.0, steer)
		var vx := float(pose.get("vx", 0.0))
		var vy := float(pose.get("vy", 0.0))
		var beta := wrapf(rad_to_deg(atan2(vy, vx)) - yaw, -180.0, 180.0)
		var up: Vector3 = sim.get_body_transform("chassis").basis.z
		up_min = minf(up_min, up.y)
		if t - t_turn >= 6.0:
			var a: Dictionary = sim.get_aero_state()
			n += 1
			sum["v"] += v
			sum["r"] += yaw_rate
			sum["beta"] += beta
			sum["steer"] += steer
			sum["thr"] += throttle
			sum["af"] += rad_to_deg(float(sim.get_wheel_slip_angle(name, 0)) + float(sim.get_wheel_slip_angle(name, 1))) * 0.5
			sum["ar"] += rad_to_deg(float(sim.get_wheel_slip_angle(name, 2)) + float(sim.get_wheel_slip_angle(name, 3))) * 0.5
			sum["down"] += float(a.get("downforce_n", 0.0))
			sum["front"] += float(a.get("front_balance", 0.0))
			beta_max = maxf(beta_max, beta)
			beta_min = minf(beta_min, beta)
			r_min = minf(r_min, yaw_rate)
			r_max = maxf(r_max, yaw_rate)
		if t - t_turn >= next_print:
			next_print += 1.0
			var pt: Dictionary = sim.get_vehicle_powertrain(name) if sim.has_method("get_vehicle_powertrain") else {}
			var ae: Dictionary = sim.get_aero_state()
			print("RG_HBC t=%.0f v=%.0f km/h yaw_rate=%.3f rad/s (want %.3f) beta=%.2f deg steer=%.3f throttle=%.2f gear=%s rpm=%.0f wing=%.1f deg drag=%.0f N" % [t - t_turn, v * 3.6, yaw_rate, want, beta, steer, throttle, str(pt.get("gear", "?")), float(pt.get("engine_rpm", pt.get("rpm", 0.0))), float(ae.get("wing_pitch_offset_deg", 0.0)), float(ae.get("drag_n", 0.0))])
	main.scripted_controls = {}
	if n == 0:
		print("RG_HBC FAIL no samples")
		quit(1)
		return
	var vm: float = sum["v"] / n
	var rm: float = sum["r"] / n
	print("RG_HBC result car=%s target=%.0f km/h R=%.0f m | speed %.1f km/h | yaw rate %.4f rad/s (min %.4f max %.4f) | radius %.0f m | lateral %.2f m/s2 | body slip %.2f deg (min %.2f max %.2f) | tyre slip front %.2f deg rear %.2f deg | steer %.4f | throttle %.2f | downforce %.0f N front share %.2f | up_y min %.3f" % [
		_arg_car(), v_target * 3.6, radius, vm * 3.6, rm, r_min, r_max, vm / maxf(rm, 1e-6), vm * rm, sum["beta"] / n, beta_min, beta_max,
		sum["af"] / n, sum["ar"] / n, sum["steer"] / n, sum["thr"] / n, sum["down"] / n, sum["front"] / n, up_min])
	var ok: bool = up_min > 0.9 and absf(vm / maxf(rm, 1e-6) - radius) < radius * 0.15 and absf(vm - v_target) < 5.0
	print("RG_HBC %s" % ("PASS" if ok else "FAIL"))
	quit(0 if ok else 1)

func _arg_car() -> String:
	var a := OS.get_cmdline_user_args()
	var i := a.find("--vehicle")
	return a[i + 1] if i >= 0 and i + 1 < a.size() else "?"
