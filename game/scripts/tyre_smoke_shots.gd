extends Node
# game/scripts/tyre_smoke_shots.gd - `--tyre-smoke-shots <dir>` drives the car through burnouts, a drift and a lock-up and
# saves PNGs plus RG_SMOKE lines with the simulation cost. `--tyre-smoke-day-shots <dir>` runs only the S2 daylight set
# (burnout chase + cockpit, drift, lock-up, smoke near a test building). `--tyre-smoke-shots-only <name>[,<name>]` runs a
# subset. Needs a real window; run it off screen.
#
# The smoke is the S2 own density-grid renderer (tyre_smoke.gd + shaders/tyre_smoke.gdshader), not GPUParticles3D.

const TIMEOUT_S := 900.0
var main: Node
var out_dir: String = ""
var only: PackedStringArray = []
var day_only := false

var _cam: Camera3D
var _cam_mode := ""     # "" = the game's camera, "side" (8 m to the side, 1.5 m up, at the rear wheels), "trail" (10 m behind, 6 m outside, 2.5 m up)
var _prev_fwd := Vector3(0, 0, -1)
var _turn_sign := 1.0
var _fixed_set := false
var _fixed_eye := Vector3.ZERO
var _fixed_at := Vector3.ZERO

func _vehicle() -> Node3D:
	return main.get_body_visuals().get_vehicle_visual()

# --- S2e limit measurement: per case the peak slip power / slip fraction / zone temperature of any wheel and the peak smoke
# target under the OLD thresholds (the S2d file) and the candidate ones (the shipped file), same law as core tyre_smoke_target.
var _lim_label := ""
var _lim: Dictionary = {}
const NEWC := {"slip_power_start_w": 16000.0, "slip_power_full_w": 52000.0, "slip_fraction_start": 0.3, "slip_fraction_full": 0.6, "tread_start_c": 190.0, "tread_full_c": 290.0, "flash_c_per_kw": 2.0}
const OLD := {"slip_power_start_w": 12000.0, "slip_power_full_w": 40000.0, "slip_fraction_start": 0.2, "slip_fraction_full": 0.4, "tread_start_c": 150.0, "tread_full_c": 250.0}

func _ramp(x: float, a: float, b: float) -> float:
	return clampf((x - a) / (b - a), 0.0, 1.0)

func _target(c: Dictionary, p_w: float, frac: float, zones: Array) -> float:
	var slide := _ramp(frac, float(c["slip_fraction_start"]), float(c["slip_fraction_full"]))
	var sliding := _ramp(p_w, float(c["slip_power_start_w"]), float(c["slip_power_full_w"])) * slide
	var flash := float(c.get("flash_c_per_kw", 2.0)) * 0.001 * p_w * slide
	var hot := 0.0
	for t in zones:
		hot += _ramp(float(t) + flash, float(c["tread_start_c"]), float(c["tread_full_c"]))
	return sliding * hot / 3.0

func _sample_limits() -> void:
	var sim: Node = main.get_simulation()
	var tel: Dictionary = sim.get_telemetry(main.VEHICLE_NAME)
	var ws: Array = tel.get("wheels", [])
	var cur: Dictionary = sim.get_tyre_smoke_config()
	var d: Dictionary = _lim.get(_lim_label, {"p": 0.0, "f": 0.0, "t": 0.0, "old": 0.0, "new": 0.0, "n": 0})
	if float(sim.get_body_speed_mps("chassis")) < 4.0 and not _lim_label.begins_with("standing") and _lim_label != "launch_tc_off" and _lim_label != "launch_tc_on":
		return # slip ratio is meaningless while the car comes to a stop
	for i in range(ws.size()):
		var w: Dictionary = ws[i]
		var p_w := float(w.get("slip_power_w", 0.0))
		var k := float(sim.get_wheel_slip_ratio(main.VEHICLE_NAME, i))
		var a := clampf(float(sim.get_wheel_slip_angle(main.VEHICLE_NAME, i)), -1.4, 1.4)
		var frac := sqrt(k * k + tan(a) * tan(a))
		var zs := [float(w.get("surface_inner_c", 0.0)), float(w.get("surface_middle_c", 0.0)), float(w.get("surface_outer_c", 0.0))]
		var co := OLD.duplicate()
		co["flash_c_per_kw"] = float(cur.get("flash_c_per_kw", 2.0))
		d["p"] = maxf(d["p"], p_w * 0.001)
		d["f"] = maxf(d["f"], frac)
		d["t"] = maxf(d["t"], maxf(zs[0], maxf(zs[1], zs[2])))
		var to := _target(co, p_w, frac, zs)
		if to > d.get("best_old", -1.0):
			d["best_old"] = to
			d["detail"] = "t=%.1f v=%.1f wheel=%d P=%.0fkW k=%.2f a=%.1fdeg frac=%.2f zones=%.0f/%.0f/%.0f new=%.2f" % [float(sim.get_sim_time()), float(sim.get_body_speed_mps("chassis")), i, p_w * 0.001, k, rad_to_deg(a), frac, zs[0], zs[1], zs[2], _target(NEWC, p_w, frac, zs)]
		d["old"] = maxf(d["old"], to)
		d["new"] = maxf(d["new"], _target(NEWC, p_w, frac, zs))
	d["n"] += 1
	_lim[_lim_label] = d

func _limits_case(label: String, controls: Dictionary, seconds: float, prep: Dictionary = {}, prep_s: float = 0.0) -> void:
	var sim: Node = main.get_simulation()
	await _reset_car(sim)
	if prep_s > 0.0:
		_controls(prep)
		await _wait_sim(sim, prep_s)
	_controls(controls)
	_lim_label = label
	await _wait_sim(sim, seconds)
	_lim_label = ""
	var d: Dictionary = _lim.get(label, {})
	print("RG_SMOKE LIMITS %s peakP=%.0fkW peakFrac=%.3f peakZoneC=%.0f targetOld=%.3f targetNew=%.3f v=%.1f | %s" % [label, d.get("p", 0.0), d.get("f", 0.0), d.get("t", 0.0), d.get("old", 0.0), d.get("new", 0.0), float(sim.get_body_speed_mps("chassis")), d.get("detail", "")])

func _limits() -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = "chase"
	var tc := {"throttle": 1.0, "assist.traction_control": 1.0}
	for st in [0.05, 0.12, 0.25, 0.5]:
		await _limits_case("corner_tc_steer%.2f" % st, {"throttle": 0.4, "steer": st, "assist.traction_control": 1.0}, 4.0, tc, 6.0)
	await _limits_case("abs_stop_tc", {"brake": 1.0, "assist.abs": 1.0, "assist.traction_control": 1.0}, 4.0, tc, 7.0)
	await _limits_case("brake_corner_tc", {"brake": 0.6, "steer": 0.12, "assist.abs": 1.0, "assist.traction_control": 1.0}, 3.0, tc, 6.0)

func _process(_delta: float) -> void:
	if _lim_label != "":
		_sample_limits()
	if _cam_mode == "":
		return
	var v := _vehicle()
	if v == null:
		return
	var fwd: Vector3 = v.global_transform.basis.x
	fwd.y = 0.0
	fwd = fwd.normalized()
	var turn := _prev_fwd.cross(fwd).y # > 0: turning left (counter-clockwise seen from above)
	if absf(turn) > 1e-4:
		_turn_sign = signf(turn)
	_prev_fwd = fwd
	var right := fwd.cross(Vector3.UP)
	var pos := v.global_position
	var eye: Vector3
	var at: Vector3
	if _cam_mode == "side":
		eye = pos + right * 8.0 + Vector3.UP * 1.5
		at = pos - fwd * 1.3 + Vector3.UP * 0.3
	elif _cam_mode == "fixed":
		# S2e: a world-fixed camera 2.5 m beside the start point, 1 m up, looking back along the track: the plume of a
		# standing burnout drifts over and around it, so the camera sits inside the cloud.
		if not _fixed_set:
			_fixed_eye = pos + right * 1.8 + fwd * 2.0 + Vector3.UP * 1.0
			_fixed_at = pos + fwd * 7.0 + Vector3.UP * 0.3
			_fixed_set = true
		eye = _fixed_eye
		at = _fixed_at
	elif _cam_mode == "inside":
		# S2e: a camera standing in the plume behind the car, looking down at the road and the car.
		eye = pos - fwd * 3.2 + Vector3.UP * 1.1
		at = pos - fwd * 0.5 + Vector3.UP * 0.2
	else:
		var outside := right * _turn_sign # left turn -> the outside is on the right
		eye = pos - fwd * 10.0 + outside * 6.0 + Vector3.UP * 2.5
		at = pos + Vector3.UP * 0.5
	if _cam == null:
		_cam = Camera3D.new()
		_cam.fov = 60.0
		add_child(_cam)
	_cam.global_position = eye
	_cam.look_at(at, Vector3.UP)
	_cam.current = true

func _cam_off() -> void:
	_cam_mode = ""
	_fixed_set = false
	var c: Camera3D = main._director.active_camera()
	if c != null:
		c.make_current()

func _ready() -> void:
	_run.call_deferred()

func _frames(n: int) -> void:
	for _i in range(n):
		await get_tree().process_frame

func _wait_sim(simulation: Node, seconds: float) -> void:
	var until: float = float(simulation.get_sim_time()) + seconds
	while float(simulation.get_sim_time()) < until:
		await _frames(2)

func _shot(name: String) -> void:
	await _frames(3)
	await RenderingServer.frame_post_draw
	var size := get_viewport().get_visible_rect().size
	var path := out_dir.path_join("%s_%dx%d.png" % [name, int(size.x), int(size.y)])
	print("RG_SMOKE SHOT %s err=%d" % [path, get_viewport().get_texture().get_image().save_png(path)])
	_log_grids()

# The same frame with and without the smoke boxes: a pixel difference proves the raymarch really drew (and where). The
# physics is paused first so the car and camera are identical in both pictures.
func _shot_pair(name: String) -> void:
	var smoke: Node = main._tyre_smoke
	var sim: Node = main.get_simulation()
	sim.set_paused(true)
	await _frames(12)
	await RenderingServer.frame_post_draw
	var size := get_viewport().get_visible_rect().size
	var off := out_dir.path_join("%s_nosmoke_%dx%d.png" % [name, int(size.x), int(size.y)])
	smoke.visible = false
	await _frames(3)
	await RenderingServer.frame_post_draw
	get_viewport().get_texture().get_image().save_png(off)
	smoke.visible = true
	await _frames(3)
	await RenderingServer.frame_post_draw
	var path := out_dir.path_join("%s_%dx%d.png" % [name, int(size.x), int(size.y)])
	print("RG_SMOKE SHOT %s err=%d" % [path, get_viewport().get_texture().get_image().save_png(path)])
	var cc := get_viewport().get_camera_3d()
	print("RG_SMOKE CAM pos=%s fwd=%s car=%s" % [str(cc.global_position), str(-cc.global_transform.basis.z), str(_vehicle().global_position)])
	_log_grids()
	sim.set_paused(false)

func _log_grids() -> void:
	var sim: Node = main.get_simulation()
	var gs: Array = sim.get_tyre_smoke_grids()
	for gi in range(gs.size()):
		var g: Dictionary = gs[gi]
		var b: PackedByteArray = g["rgba"]
		var max_a := 0
		var sum_a := 0
		var nz := 0
		var i := 3
		while i < b.size():
			var a := int(b[i])
			if a > max_a: max_a = a
			if a > 0: nz += 1
			sum_a += a
			i += 4
		# World centroid and extent of the smoke (alpha byte is sqrt-encoded: density ~ a^2) against the camera.
		var nx := int(g["nx"]); var ny := int(g["ny"])
		var cell := float(g["cell_m"])
		var org: Vector3 = g["origin"]
		var xa: Vector3 = g["x_axis"]; var ya: Vector3 = g["y_axis"]
		var wsum := 0.0
		var cen := Vector3.ZERO
		var bmin := Vector3(1e9, 1e9, 1e9); var bmax := Vector3(-1e9, -1e9, -1e9)
		for vi in range(b.size() / 4):
			var av := int(b[vi * 4 + 3])
			if av == 0:
				continue
			var ix := vi % nx; var iy := (vi / nx) % ny; var iz := vi / (nx * ny)
			var wp := org + xa * ((ix + 0.5) * cell) + ya * ((iy + 0.5) * cell) + Vector3.UP * ((iz + 0.5) * cell)
			var dd := float(av) * float(av)
			wsum += dd
			cen += wp * dd
			bmin = bmin.min(wp); bmax = bmax.max(wp)
		if wsum > 0.0:
			cen /= wsum
		var cam := get_viewport().get_camera_3d()
		if cam:
			var fwd := -cam.global_transform.basis.z
			var inv_x := xa; var inv_y := ya
			var od := 0.0
			var hits := 0
			for si in range(100):
				var q := cam.global_position + fwd * (0.1 * si) - org
				var gxv := q.dot(inv_x) / cell; var gyv := q.dot(inv_y) / cell; var gzv := q.y / cell
				var ixv := int(floor(gxv)); var iyv := int(floor(gyv)); var izv := int(floor(gzv))
				if ixv < 0 or iyv < 0 or izv < 0 or ixv >= nx or iyv >= ny or izv >= int(g["nz"]):
					continue
				hits += 1
				var avv := float(b[((izv * ny + iyv) * nx + ixv) * 4 + 3]) / 255.0
				od += avv * avv * 0.3 * 0.1
			print("RG_SMOKE CENTRAL_RAY samples_in_box=%d density_integral=%.4f (x sigma 2.5 = optical depth)" % [hits, od])
		var dsum := 0.0; var dmax := 0.0; var dthin := 0
		for vi2 in range(b.size() / 4):
			var a2 := float(b[vi2 * 4 + 3]) / 255.0
			if a2 > 0.0:
				var d2 := a2 * a2 * 0.3
				dsum += d2; dmax = maxf(dmax, d2)
				if d2 > 0.02: dthin += 1
		print("RG_SMOKE DENSITY nz_mean=%.4f max=%.3f voxels_over_0.02=%d (full=0.3; optical depth per m = sigma x density)" % [dsum / maxf(float(nz), 1.0), dmax, dthin])
		print("RG_SMOKE WHERE centroid=%s min=%s max=%s cam=%s" % [str(cen), str(bmin), str(bmax), str(cam.global_position if cam else Vector3.ZERO)])
		print("RG_SMOKE GRID %d empty=%s dims=%dx%dx%d cell=%.2f origin=%s a_max=%d nz=%d mean=%.1f" % [
			gi, str(g.get("empty", true)), int(g["nx"]), int(g["ny"]), int(g["nz"]), float(g["cell_m"]),
			str(g["origin"]), max_a, nz, float(sum_a) / maxf(float(b.size() / 4), 1.0)])

func _want(name: String) -> bool:
	return only.is_empty() or name in only

func _controls(extra: Dictionary) -> void:
	var c := {"throttle": 0.0, "steer": 0.0, "brake": 0.0, "handbrake": 0.0, "clutch": 0.0, "ignition": 1.0,
		"assist.auto_shift": 1.0, "assist.auto_clutch": 1.0, "gear_request": -100.0, "assist.traction_control": 0.0, "assist.abs": 0.0, "assist.launch_control": 0.0}
	c.merge(extra, true)
	main.scripted_controls = c

func _rear_power_kw(sim: Node) -> float:
	var ws: Array = sim.get_telemetry(main.VEHICLE_NAME).get("wheels", [])
	if ws.size() < 4:
		return 0.0
	return 0.5 * (float(ws[2].get("slip_power_w", 0.0)) + float(ws[3].get("slip_power_w", 0.0))) * 0.001

func _report(tag: String) -> void:
	var sim: Node = main.get_simulation()
	var cost: Dictionary = sim.get_tyre_smoke_cost()
	var tel: Dictionary = sim.get_telemetry(main.VEHICLE_NAME)
	var p := PackedStringArray()
	var temps := PackedStringArray()
	for w in tel.get("wheels", []):
		p.append("P=%.0fkW" % (float(w.get("slip_power_w", 0.0)) * 0.001))
		temps.append("%s valid=%s surf=%.0fC zones=%.0f/%.0f/%.0f bulk=%.0fC" % [str(w.get("name", "?")), str(w.has("surface_c")),
			float(w.get("surface_c", -1.0)), float(w.get("surface_inner_c", -1.0)), float(w.get("surface_middle_c", -1.0)),
			float(w.get("surface_outer_c", -1.0)), float(w.get("bulk_c", -1.0))])
	var up: Dictionary = main._tyre_smoke.upload_stats()
	print("RG_SMOKE %s speed=%.1f alive=%d emitted=%d sim=%.2fms splat=%.2fms sdf=%.2fms upload=%.2f/%.2fms wheels[%s]" % [
		tag, float(tel.get("gps_mps", 0.0)), int(cost.get("alive", 0)), int(cost.get("emitted", 0)),
		float(cost.get("sim_ms", 0.0)), float(cost.get("splat_ms", 0.0)), float(cost.get("sdf_ms", 0.0)),
		float(up.get("avg_ms", 0.0)), float(up.get("max_ms", 0.0)), ", ".join(p)])
	print("RG_SMOKE UPLOAD_MAX frame=%d of %d used=%d" % [int(up.get("max_frame", 0)), int(up.get("frames", 0)), int(up.get("max_used", 0))])
	print("RG_SMOKE TEMPS %s wear_on=%s [%s]" % [tag, str(tel.get("wheels", [{}])[0].has("wear_multiplier")), " | ".join(temps)])

func _scene(name: String, controls: Dictionary, shoot_at: float, cam: String, seconds: float = -1.0) -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = cam
	_controls(controls)
	var t := 0.0
	var total := seconds if seconds > 0.0 else shoot_at + 0.3
	var shot_done := false
	while t < total:
		await _wait_sim(sim, 0.5)
		t += 0.5
		_report("%s t=%.1f" % [name, t])
		if not shot_done and t >= shoot_at:
			await _shot_pair(name)
			shot_done = true

func _reset_car(sim: Node) -> void:
	main.scripted_controls = {}
	sim.reset_vehicle_to_spawn()
	await _wait_sim(sim, 1.5)
	if sim.has_method("clear_tyre_smoke"):
		sim.clear_tyre_smoke()
	_controls({"brake": 1.0, "handbrake": 1.0})
	await _wait_sim(sim, 2.5)
	_controls({})
	await _wait_sim(sim, 0.5)

# A rolling start then throttle + brake: a standing burnout did not launch in S0.
func _rolling_burnout(name: String, cam: String) -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = cam
	_controls({"throttle": 1.0})
	await _wait_sim(sim, 3.0)
	_report("%s roll" % name)
	_controls({"throttle": 1.0, "brake": 0.5})
	var t := 0.0
	var shot_done := false
	while t < 3.0:
		await _wait_sim(sim, 0.5)
		t += 0.5
		_report("%s burn t=%.1f" % [name, t])
		# the shot waits for a built-up cloud (a burnout's wheelspin only lasts a second or two)
		if not shot_done and t >= 1.5 and (int(sim.get_tyre_smoke_cost().get("alive", 0)) >= 150 or t >= 2.5):
			await _shot_pair(name)
			shot_done = true

# Standing burnout: throttle in 1st, the brake modulated by a PI on the body speed so the car stays nearly still while the
# (front-biased) brakes hold it and the rear wheels spin. The cloud then stays around the car.
func _standing_burnout(name: String, cam: String) -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = "chase"
	if cam == "side" or cam == "inside" or cam == "fixed":
		_cam_mode = cam
	# Manual clutch (the auto clutch opens under the brake): rev in 1st with the clutch pressed and the service brake on,
	# then drop the clutch. The brake holds the car on the front tyres; the engine overpowers the smaller rear brakes.
	var base := {"brake": 1.0, "gear_request": 1.0, "assist.auto_shift": 0.0, "assist.auto_clutch": 0.0}
	var c := base.duplicate()
	c.merge({"throttle": 0.7, "clutch": 1.0}, true)
	_controls(c)
	await _wait_sim(sim, 1.5)
	c = base.duplicate()
	c.merge({"throttle": 1.0, "clutch": 0.0}, true)
	_controls(c)
	var t := 0.0
	var shot_done := false
	while t < 6.0:
		await _wait_sim(sim, 0.5)
		t += 0.5
		_report("%s hold t=%.1f v=%.1f" % [name, t, float(sim.get_body_speed_mps("chassis"))])
		if not shot_done and t >= 3.0:
			await _shot_pair(name)
			shot_done = true
	_cam_off()

func _drift(name: String, cam: String = "chase") -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = "chase"
	if cam == "trail":
		_cam_mode = "trail"
	# 60-90 km/h entry (16-25 m/s), then handbrake + steer breaks the rear away; throttle holds the slide.
	_controls({"throttle": 1.0})
	var guard := 0.0
	while float(sim.get_body_speed_mps("chassis")) < 20.0 and guard < 12.0:
		await _wait_sim(sim, 0.1)
		guard += 0.1
	_report("%s entry v=%.1f" % [name, float(sim.get_body_speed_mps("chassis"))])
	_controls({"throttle": 1.0, "steer": 0.9, "handbrake": 1.0})
	await _wait_sim(sim, 1.0)
	_controls({"throttle": 1.0, "steer": 0.5})
	var t := 0.0
	var shot_done := false
	while t < 5.0:
		await _wait_sim(sim, 0.5)
		t += 0.5
		_report("%s slide t=%.1f v=%.1f" % [name, t, float(sim.get_body_speed_mps("chassis"))])
		if not shot_done and t >= 1.5 and ((_rear_power_kw(sim) >= 120.0 and int(sim.get_tyre_smoke_cost().get("alive", 0)) >= 150) or t >= 4.5):
			await _shot_pair(name)
			shot_done = true
	_cam_off()

func _building(name: String) -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = "chase"
	var info: Dictionary = sim.add_tyre_smoke_test_building(30.0, 4.0, 3.0, 9.0)
	if info.is_empty():
		print("RG_SMOKE %s skipped (no session)" % name)
		return
	# A visible box exactly where the smoke SDF sees the test building.
	var box := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = info["size"]
	box.mesh = mesh
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.55, 0.52, 0.48)
	mat.roughness = 1.0
	box.material_override = mat
	box.position = info["centre"]
	add_child(box)
	_controls({"throttle": 1.0})
	await _wait_sim(sim, 3.0)
	_controls({"throttle": 1.0, "brake": 0.5})
	var t := 0.0
	var shot_done := false
	while t < 3.5:
		await _wait_sim(sim, 0.5)
		t += 0.5
		_report("%s burn t=%.1f" % [name, t])
		if not shot_done and t >= 1.5:
			await _shot_pair(name)
			shot_done = true
	sim.clear_tyre_smoke_test_building()
	box.queue_free()

# Frame time with the smoke boxes on and off in the same scene (the GPU timer is not exposed; vsync may cap both).
func _cost_pass() -> void:
	var smoke: Node = main._tyre_smoke
	var old_fps := Engine.max_fps
	Engine.max_fps = 0
	DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
	var on := await _frame_ms(2.0)
	smoke.visible = false
	var off := await _frame_ms(2.0)
	smoke.visible = true
	DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_ENABLED)
	Engine.max_fps = old_fps
	print("RG_SMOKE COST frame_on=%.3fms frame_off=%.3fms delta=%.3fms" % [on, off, on - off])

func _frame_ms(seconds: float) -> float:
	var t0 := Time.get_ticks_usec()
	var frames := 0
	while float(Time.get_ticks_usec() - t0) < seconds * 1000000.0:
		await get_tree().process_frame
		frames += 1
	return float(Time.get_ticks_usec() - t0) / 1000.0 / maxf(float(frames), 1.0)

func _run() -> void:
	var guard := get_tree().create_timer(TIMEOUT_S)
	guard.timeout.connect(func():
		print("RG_SMOKE FAIL timeout")
		get_tree().quit(1))
	DirAccess.make_dir_recursive_absolute(out_dir)
	var sim: Node = main.get_simulation()
	while not (sim.is_running() and sim.get_step_count() > 240):
		await _frames(2)
	await _wait_sim(sim, 2.0)
	for child in main.get_children():
		if child is CanvasLayer:
			child.visible = false # no HUD in the pictures
	var smoke: Node = main._tyre_smoke
	print("RG_SMOKE ready=%s pool_total=%d cfg_ok=%s grids=%d" % [str(smoke.is_ready()), smoke.pool_total(), str(smoke._ok), sim.get_tyre_smoke_grids().size()])

	# --- daylight (S2) ---
	if _want("limits"):
		await _limits()
	if _want("burnout_chase"):
		await _reset_car(sim)
		await _rolling_burnout("burnout_chase", "chase")
		if not day_only or only.is_empty():
			await _cost_pass()
	if _want("burnout_cockpit"):
		await _reset_car(sim)
		await _rolling_burnout("burnout_cockpit", "cockpit")
	if _want("drift_chase"):
		await _reset_car(sim)
		await _drift("drift_chase")
	if _want("standing_chase"):
		await _reset_car(sim)
		_lim_label = "standing_burnout"
		await _standing_burnout("standing_chase", "chase")
		_lim_label = ""
		var dl: Dictionary = _lim.get("standing_burnout", {})
		print("RG_SMOKE LIMITS standing_burnout peakP=%.0fkW peakFrac=%.3f peakZoneC=%.0f targetOld=%.3f targetNew=%.3f" % [dl.get("p", 0.0), dl.get("f", 0.0), dl.get("t", 0.0), dl.get("old", 0.0), dl.get("new", 0.0)])
	if _want("standing_side"):
		await _reset_car(sim)
		await _standing_burnout("standing_side", "side")
	if _want("standing_inside"):
		await _reset_car(sim)
		await _standing_burnout("standing_inside", "inside")
	if _want("standing_fixed"):
		await _reset_car(sim)
		await _standing_burnout("standing_fixed", "fixed")
	if _want("drift_trail"):
		await _reset_car(sim)
		_lim_label = "drift"
		await _drift("drift_trail", "trail")
		_lim_label = ""
		var dd: Dictionary = _lim.get("drift", {})
		print("RG_SMOKE LIMITS drift peakP=%.0fkW peakFrac=%.3f peakZoneC=%.0f targetOld=%.3f targetNew=%.3f" % [dd.get("p", 0.0), dd.get("f", 0.0), dd.get("t", 0.0), dd.get("old", 0.0), dd.get("new", 0.0)])
	if _want("lockup_chase"):
		await _reset_car(sim)
		_controls({"throttle": 1.0})
		await _wait_sim(sim, 5.0)
		await _scene("lockup_chase", {"brake": 1.0}, 0.8, "chase", 2.0)
	if _want("building"):
		await _reset_car(sim)
		await _building("building")

	if day_only:
		print("RG_SMOKE done")
		main.scripted_controls = {}
		get_tree().quit(0)
		return

	var sky: Node = main.get_sky_controller()
	if _want("rain_cockpit"):
		sim.apply_weather_cheat({"rain_mm_h": 12.0})
		await _scene("rain_cockpit", {}, 3.0, "cockpit", 3.5)
		smoke.cull_enabled = false
		await _frames(10)
		await _shot("rain_cockpit_cull_off")
		smoke.cull_enabled = true
		sim.normal_weather()
	if _want("night_burnout_rear") or _want("night_follower") or _want("night_dense_vs_thin"):
		if sky.sky != null:
			sky.sky.set_local_time_h(23.0)
			sky.sky.set_rate(0.0)
			sky.apply_now()
	if _want("night_burnout_rear"):
		await _reset_car(sim)
		await _scene("night_burnout_rear", {"throttle": 1.0, "brake": 0.45}, 2.5, "chase", 3.5)
	if _want("night_follower"):
		var lamps := _follower_lamps()
		await _reset_car(sim)
		await _scene("night_follower", {"throttle": 1.0}, 2.5, "chase", 3.5)
		lamps.queue_free()
	if _want("night_dense_vs_thin"):
		await _dense_vs_thin()
	print("RG_SMOKE done")
	main.scripted_controls = {}
	get_tree().quit(0)

func _back() -> Vector3:
	var fwd: Vector3 = main.get_body_visuals().get_vehicle_visual().global_transform.basis.x
	fwd.y = 0.0
	return -fwd.normalized()

func _follower_lamps() -> Node3D:
	var root := Node3D.new()
	var body: Node3D = main.get_body_visuals().get_vehicle_visual()
	var back: Vector3 = _back()
	root.name = "FollowerLamps"
	add_child(root)
	for side in [-0.7, 0.7]:
		var s := SpotLight3D.new()
		s.spot_range = 60.0
		s.spot_angle = 22.0
		s.light_energy = 40.0
		s.shadow_enabled = false
		root.add_child(s)
		s.global_position = body.global_position + back * 14.0 + Vector3(0, 0.75, 0) + Vector3.UP.cross(back).normalized() * side
		s.look_at(body.global_position + Vector3(0, 0.3, 0), Vector3.UP)
	return root

# The same lamp behind a dense and a thin puff (a billboard smoke shader kept for the S3 night lighting work).
func _dense_vs_thin() -> void:
	var base: Vector3 = main.get_body_visuals().get_vehicle_visual().global_position + Vector3(0, 0, 0)
	var back := _back()
	var side := Vector3.UP.cross(back).normalized()
	var holder := Node3D.new()
	add_child(holder)
	var mat := ShaderMaterial.new()
	mat.shader = load("res://shaders/tyre_smoke_billboard.gdshader")
	for k in range(2):
		var dens := 0.9 if k == 0 else 0.12
		var p := GPUParticles3D.new()
		p.amount = 120
		p.lifetime = 100.0
		p.preprocess = 1.0
		p.one_shot = false
		p.explosiveness = 1.0
		p.local_coords = false
		p.visibility_aabb = AABB(Vector3(-20, -20, -20), Vector3(40, 40, 40))
		var m := ParticleProcessMaterial.new()
		m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_SPHERE
		m.emission_sphere_radius = 1.2
		m.gravity = Vector3.ZERO
		m.initial_velocity_min = 0.0
		m.initial_velocity_max = 0.0
		m.color = Color(0.86, 0.86, 0.88, dens)
		m.scale_min = 1.0
		m.scale_max = 1.6
		p.process_material = m
		var q := QuadMesh.new()
		q.size = Vector2(1.5, 1.5)
		q.material = mat
		p.draw_pass_1 = q
		holder.add_child(p)
		p.global_position = base + back * 9.0 + side * (-3.0 + 6.0 * k) + Vector3(0, 1.6, 0)
		p.emitting = true
	var lamp := SpotLight3D.new()
	lamp.spot_range = 40.0
	lamp.spot_angle = 55.0
	lamp.light_energy = 60.0
	lamp.light_color = Color(1.0, 0.25, 0.2)
	holder.add_child(lamp)
	lamp.global_position = base + back * 16.0 + Vector3(0, 1.6, 0)
	lamp.look_at(base + back * 9.0 + Vector3(0, 1.6, 0), Vector3.UP)
	var cam := Camera3D.new()
	holder.add_child(cam)
	cam.global_position = base + back * 2.0 + Vector3(0, 1.8, 0)
	cam.look_at(base + back * 9.0 + Vector3(0, 1.6, 0), Vector3.UP)
	cam.far = 500.0
	cam.current = true
	await _frames(40)
	await _shot("night_dense_vs_thin")
	holder.queue_free()
