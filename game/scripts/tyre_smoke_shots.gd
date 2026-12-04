extends Node
# game/scripts/tyre_smoke_shots.gd - `--tyre-smoke-shots <dir>` (needs a real window; run it off screen). Drives the car through
# a burnout, a drift and a hard-braking lock-up in daylight, then at night, and saves PNGs plus RG_SMOKE lines with the live
# numbers (per wheel: slip power, intensity, emitting particles) and the frame cost. Shots:
#   burnout_chase, burnout_cockpit (nothing inside the car), drift_chase, lockup_chase, rain_cockpit (cull on) and
#   rain_cockpit_cull_off (what the cabin cull removes), night_burnout_rear (brake lights on), night_follower (a follower's
#   headlights, emulated by two spots, into the cloud), night_dense_vs_thin (the same lamp behind a dense and a thin puff).
# `--tyre-smoke-shots-only <name>[,<name>]` runs a subset.

const TIMEOUT_S := 600.0
var main: Node
var out_dir: String = ""
var only: PackedStringArray = []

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

func _want(name: String) -> bool:
	return only.is_empty() or name in only

func _controls(extra: Dictionary) -> void:
	var c := {"throttle": 0.0, "steer": 0.0, "brake": 0.0, "handbrake": 0.0, "clutch": 0.0, "ignition": 1.0,
		"assist.auto_shift": 1.0, "assist.traction_control": 0.0, "assist.abs": 0.0, "assist.launch_control": 0.0}
	c.merge(extra, true)
	main.scripted_controls = c

func _report(tag: String) -> void:
	var smoke: Node = main._tyre_smoke
	var parts: PackedStringArray = []
	var live := 0
	for e in smoke._emitters:
		var n: GPUParticles3D = e["node"]
		if n.emitting:
			live += int(n.amount * n.amount_ratio)
	for o in smoke.last:
		parts.append("P=%.0fkW I=%.2f" % [float(o["slip_power_w"]) * 0.001, float(o["intensity"])])
	var sim: Node = main.get_simulation()
	var tel: Dictionary = sim.get_telemetry(main.VEHICLE_NAME)
	var ws: Array = tel.get("wheels", [])
	var temps: PackedStringArray = []
	for w in ws:
		temps.append("%.0fC" % float(w.get("surface_c", 0.0)))
	print("RG_SMOKE %s speed=%.1f live_pool=%d wheels[%s] tread[%s]" % [tag, float(tel.get("gps_mps", 0.0)), live, ", ".join(parts), ", ".join(temps)])

# Run the controls, report every half second, shoot once after `shoot_at` seconds.
func _scene(name: String, controls: Dictionary, shoot_at: float, cam: String, seconds: float = -1.0) -> void:
	var sim: Node = main.get_simulation()
	main._drive_view = cam # main.gd picks the rig from it every frame
	_controls(controls)
	var t := 0.0
	var total := seconds if seconds > 0.0 else shoot_at + 0.3
	var shot_done := false
	while t < total:
		await _wait_sim(sim, 0.5)
		t += 0.5
		_report("%s t=%.1f" % [name, t])
		if not shot_done and t >= shoot_at:
			await _shot(name)
			shot_done = true

func _reset_car(sim: Node) -> void:
	_controls({"brake": 1.0, "handbrake": 1.0})
	await _wait_sim(sim, 4.0)
	_controls({})
	await _wait_sim(sim, 0.5)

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
	print("RG_SMOKE ready=%s pool_total=%d cfg_ok=%s" % [str(smoke.is_ready()), smoke.pool_total(), str(smoke._ok)])
	var sky: Node = main.get_sky_controller()
	if _want("burnout_chase"):
		await _scene("burnout_chase", {"throttle": 1.0}, 2.0, "chase", 3.0)
	if _want("burnout_cockpit"):
		await _scene("burnout_cockpit", {"throttle": 1.0}, 2.0, "cockpit", 3.0)
	if _want("drift_chase"):
		await _scene("drift_chase", {"throttle": 1.0, "steer": 0.5}, 3.0, "chase", 4.0)
	if _want("lockup_chase"):
		_controls({"throttle": 1.0})
		await _wait_sim(sim, 5.0)
		await _scene("lockup_chase", {"brake": 1.0}, 1.0, "chase", 2.0)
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
		await _scene("night_burnout_rear", {"throttle": 1.0, "brake": 0.45}, 2.5, "chase", 3.5)
	if _want("night_follower"):
		var lamps := _follower_lamps()
		await _scene("night_follower", {"throttle": 1.0}, 2.5, "chase", 3.5)
		lamps.queue_free()
	if _want("night_dense_vs_thin"):
		await _dense_vs_thin()
	print("RG_SMOKE done")
	main.scripted_controls = {}
	get_tree().quit(0)

# The direction behind the car, horizontal (the visual's x axis is the car's forward).
func _back() -> Vector3:
	var fwd: Vector3 = main.get_body_visuals().get_vehicle_visual().global_transform.basis.x
	fwd.y = 0.0
	return -fwd.normalized()

# Two spots behind the car, aimed forward and slightly down, like a follower's low beams (a second real car is not in the scene).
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

# The same lamp behind a dense and a thin puff: shows how deep the light gets.
func _dense_vs_thin() -> void:
	var smoke: Node = main._tyre_smoke
	var base: Vector3 = main.get_body_visuals().get_vehicle_visual().global_position + Vector3(0, 0, 0)
	var back := _back()
	var side := Vector3.UP.cross(back).normalized()
	var holder := Node3D.new()
	add_child(holder)
	var mat: ShaderMaterial = smoke._material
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
	# The camera on the far side of the smoke from the lamp, looking toward it.
	var cam := Camera3D.new()
	holder.add_child(cam)
	cam.global_position = base + back * 2.0 + Vector3(0, 1.8, 0)
	cam.look_at(base + back * 9.0 + Vector3(0, 1.6, 0), Vector3.UP)
	cam.far = 500.0
	cam.current = true
	await _frames(40)
	await _shot("night_dense_vs_thin")
	holder.queue_free()
