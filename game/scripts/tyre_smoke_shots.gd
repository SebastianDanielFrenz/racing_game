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
		print("RG_SMOKE WHERE centroid=%s min=%s max=%s cam=%s" % [str(cen), str(bmin), str(bmax), str(cam.global_position if cam else Vector3.ZERO)])
		print("RG_SMOKE GRID %d empty=%s dims=%dx%dx%d cell=%.2f origin=%s a_max=%d nz=%d mean=%.1f" % [
			gi, str(g.get("empty", true)), int(g["nx"]), int(g["ny"]), int(g["nz"]), float(g["cell_m"]),
			str(g["origin"]), max_a, nz, float(sum_a) / maxf(float(b.size() / 4), 1.0)])

func _want(name: String) -> bool:
	return only.is_empty() or name in only

func _controls(extra: Dictionary) -> void:
	var c := {"throttle": 0.0, "steer": 0.0, "brake": 0.0, "handbrake": 0.0, "clutch": 0.0, "ignition": 1.0,
		"assist.auto_shift": 1.0, "assist.traction_control": 0.0, "assist.abs": 0.0, "assist.launch_control": 0.0}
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

func _drift(name: String, cam: String = "chase") -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = cam
	_controls({"throttle": 1.0})
	await _wait_sim(sim, 4.0)
	_report("%s entry" % name)
	_controls({"throttle": 1.0, "steer": 0.9, "handbrake": 0.8})
	await _wait_sim(sim, 1.0)
	_controls({"throttle": 1.0, "steer": 0.65})
	var t := 0.0
	var shot_done := false
	while t < 3.5:
		await _wait_sim(sim, 0.5)
		t += 0.5
		_report("%s slide t=%.1f" % [name, t])
		# shoot while the rear tyres really slide (the break-away moment differs from run to run)
		if not shot_done and t >= 1.5 and (_rear_power_kw(sim) >= 150.0 or t >= 3.5):
			await _shot_pair(name)
			shot_done = true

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
	if _want("burnout_orbit"):
		await _reset_car(sim)
		await _rolling_burnout("burnout_orbit", "orbit")
	if _want("drift_orbit"):
		await _reset_car(sim)
		await _drift("drift_orbit", "orbit")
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
