extends Node3D
# Tyre spray: water droplets + mist on a wet road, snow clumps on a snowy one, dust on dry loose ground, thrown backwards by
# every tyre (the rear tyres most). The EMISSION RULE lives in the engine-neutral core (rg/tyre_spray.h, numbers in
# data/world/tyre_spray.json, tests test_tyre_spray.cpp); this node only applies the numbers it returns to GPU particles:
# one GPUParticles3D per wheel and material, world-space, a fixed pool each (the amount_ratio carries the rate).
# Cabin: shaders/tyre_spray.gdshader culls against the same global cabin box as rain, snow and the smoke
# (tyre_smoke.gd writes rg_cabin_xf / rg_cabin_half).
const SurfaceMaterials := preload("res://scripts/surface_materials.gd")
const FrameProbe := preload("res://scripts/frame_probe.gd")
const CONFIG := "world/tyre_spray.json"
const MATERIALS := ["water", "mist", "snow", "dust"]
const OFF_RATIO := 0.004

var simulation: Node
var main: Node
var visuals: Node
var vehicle_name := ""
var enabled := true
var density := 1.0         # graphics.smoke_density also scales the spray (one slider for all particles)

var _ok := false
var _cfg: Dictionary = {}
var _visual: Node3D
var _emitters: Array = []  # per wheel: {root: Node3D, parts: [GPUParticles3D x4], mats: [ShaderMaterial x4], radius: float}
var _noise: NoiseTexture2D
var _sun: DirectionalLight3D
var _sun_find_t := 0.0
var _light := Color(1, 1, 1)
var _inited: Array = [false, false, false, false]
var frame_total_us := 0
var frames := 0
var last_dump: Array = []

func _ready() -> void:
	process_priority = 61
	if simulation == null or not simulation.has_method("load_tyre_spray"):
		return
	var err: String = simulation.load_tyre_spray(SurfaceMaterials.data_dir().path_join(CONFIG))
	if err != "":
		push_warning("tyre_spray: " + err)
		return
	_cfg = simulation.get_tyre_spray_config()
	_noise = NoiseTexture2D.new()
	var fn := FastNoiseLite.new()
	fn.noise_type = FastNoiseLite.TYPE_SIMPLEX_SMOOTH
	fn.frequency = 0.035
	fn.fractal_type = FastNoiseLite.FRACTAL_FBM
	fn.fractal_octaves = 3
	_noise.noise = fn
	_noise.width = 128
	_noise.height = 128
	_noise.seamless = true
	_ok = true

func is_ready() -> bool:
	return _ok

func _make_part(kind: int, pool: int) -> Array:
	var p := GPUParticles3D.new()
	p.amount = pool
	p.lifetime = 1.0
	p.local_coords = false
	p.emitting = false
	p.explosiveness = 0.0
	p.randomness = 0.6
	p.fixed_fps = 0
	p.draw_order = GPUParticles3D.DRAW_ORDER_VIEW_DEPTH
	p.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	p.visibility_aabb = AABB(Vector3(-60, -10, -60), Vector3(120, 50, 120))
	var pm := ParticleProcessMaterial.new()
	pm.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_SPHERE
	pm.emission_sphere_radius = 0.08
	pm.angle_min = 0.0
	pm.angle_max = 360.0
	pm.scale_min = 0.7
	pm.scale_max = 1.3
	var grad := Gradient.new()
	grad.offsets = PackedFloat32Array([0.0, 0.1, 0.6, 1.0])
	grad.colors = PackedColorArray([Color(1, 1, 1, 0), Color(1, 1, 1, 1), Color(1, 1, 1, 1), Color(1, 1, 1, 0)])
	var gt := GradientTexture1D.new()
	gt.gradient = grad
	pm.color_ramp = gt
	p.process_material = pm
	var quad := QuadMesh.new()
	quad.size = Vector2(1, 1)
	var mat := ShaderMaterial.new()
	mat.shader = load("res://shaders/tyre_spray.gdshader")
	mat.set_shader_parameter("noise_tex", _noise)
	match kind:
		0: # droplets: small, clean discs
			mat.set_shader_parameter("edge_noise", 0.1)
			mat.set_shader_parameter("soft_m", 0.08)
			mat.set_shader_parameter("fade_in", 0.04)
			mat.set_shader_parameter("fade_out", 0.7)
		1: # mist: big soft wisps
			mat.set_shader_parameter("edge_noise", 0.9)
			mat.set_shader_parameter("soft_m", 0.8)
			mat.set_shader_parameter("fade_in", 0.2)
			mat.set_shader_parameter("fade_out", 0.35)
		2: # snow: soft powder puffs
			mat.set_shader_parameter("edge_noise", 0.08)
			mat.set_shader_parameter("soft_m", 0.5)
			mat.set_shader_parameter("fade_in", 0.1)
			mat.set_shader_parameter("fade_out", 0.5)
			mat.set_shader_parameter("core_shade", 0.0)
			mat.set_shader_parameter("stretch", 2.0)
			pm.particle_flag_align_y = true
		3: # dust: wisps, brownish
			mat.set_shader_parameter("edge_noise", 0.9)
			mat.set_shader_parameter("soft_m", 0.8)
			mat.set_shader_parameter("fade_in", 0.2)
			mat.set_shader_parameter("fade_out", 0.4)
	quad.material = mat
	p.draw_pass_1 = quad
	return [p, mat, pm]

func _clear() -> void:
	for e in _emitters:
		(e["root"] as Node).queue_free()
	_emitters.clear()
	_inited = [false, false, false, false]

func _bind(v: Node3D) -> void:
	_clear()
	_visual = v
	var pools: Array = _cfg.get("pools", [64, 64, 64, 64])
	var entries: Array = v.get_wheel_entries()
	for i in range(entries.size()):
		var root := Node3D.new()
		root.name = "SprayWheel%d" % i
		add_child(root)
		var parts: Array = []
		var mats: Array = []
		var pms: Array = []
		for k in range(4):
			var made := _make_part(k, int(pools[k]))
			root.add_child(made[0])
			parts.append(made[0])
			mats.append(made[1])
			pms.append(made[2])
		_emitters.append({"root": root, "parts": parts, "mats": mats, "pms": pms, "radius": float(simulation.get_wheel_radius(vehicle_name, i)), "inited": [false, false, false, false]})

func _find_sun() -> void:
	_sun = null
	for l in get_tree().root.find_children("*", "DirectionalLight3D", true, false):
		if (l as DirectionalLight3D).visible:
			_sun = l
			break

func _update_light(delta: float) -> void:
	_sun_find_t -= delta
	if _sun == null or not is_instance_valid(_sun) or _sun_find_t <= 0.0:
		_find_sun()
		_sun_find_t = 1.0
	var sun := Color(0, 0, 0)
	if _sun != null:
		sun = _sun.light_color * minf(maxf(_sun.light_energy, 0.0), 2.0) * 0.45
	var ambient := Color(0.35, 0.37, 0.42)
	var world := get_viewport().world_3d
	if world != null and world.environment != null:
		var env: Environment = world.environment
		ambient = env.ambient_light_color * maxf(env.ambient_light_energy, 0.0)
		if ambient.r + ambient.g + ambient.b < 0.05:
			ambient = Color(0.12, 0.13, 0.16) # a night: spray is nearly black without lights on it
	_light = Color(minf(ambient.r + sun.r, 1.15), minf(ambient.g + sun.g, 1.15), minf(ambient.b + sun.b, 1.15))

func _g(v: Vector3) -> Vector3:
	return Vector3(-v.y, v.z, -v.x) # session (ISO: x forward, y left, z up) -> Godot axes

func _process(delta: float) -> void:
	if not _ok or delta <= 0.0:
		return
	if visuals == null:
		visuals = main.get_body_visuals() if main != null else null
		if visuals == null:
			return
	var t0 := Time.get_ticks_usec()
	if main != null:
		vehicle_name = str(main.VEHICLE_NAME)
	var v: Node3D = visuals.get_vehicle_visual() if visuals.has_method("get_vehicle_visual") else null
	if v == null or not v.model_loaded():
		return
	if v != _visual or _emitters.size() != v.get_wheel_entries().size():
		_bind(v) # also when the wheel entries appear after the model (they were empty at first bind)
	if not enabled:
		for e in _emitters:
			for p in e["parts"]:
				(p as GPUParticles3D).emitting = false
		return
	_update_light(delta)
	var motion: Dictionary = simulation.get_camera_motion_sample()
	var vel := _g(motion.get("velocity", Vector3.ZERO))
	var fwd := _g(motion.get("forward", Vector3(1, 0, 0)))
	var left := _g(motion.get("left", Vector3(0, 1, 0)))
	var up := _g(motion.get("up", Vector3(0, 0, 1)))
	var data: Array = simulation.update_tyre_spray(delta)
	var entries: Array = v.get_wheel_entries()
	last_dump = data
	for i in range(mini(data.size(), _emitters.size())):
		var em: Dictionary = _emitters[i]
		var w: Dictionary = data[i]
		var node: Node3D = entries[i]["wheel"] if entries[i]["wheel"] != null else entries[i]["susp"]
		var root: Node3D = em["root"]
		if node != null:
			root.global_position = node.global_position - up.normalized() * float(em["radius"]) * 0.92
		var chans: Array = w["channels"]
		for k in range(4):
			_apply(em, k, chans[k], vel, fwd, left, up)
	var dt_us := Time.get_ticks_usec() - t0
	frame_total_us += dt_us
	frames += 1
	FrameProbe.add("tyre_spray", dt_us)

func _apply(em: Dictionary, k: int, c: Dictionary, vel: Vector3, fwd: Vector3, left: Vector3, up: Vector3) -> void:
	var p: GPUParticles3D = em["parts"][k]
	var ratio := minf(float(c["ratio"]) * density, 1.0)
	var pool := int(c["pool"])
	# amount_ratio is the emitting fraction of the fixed pool: rate * lifetime / pool.
	var frac := minf(float(c["rate_per_s"]) * density * float(c["lifetime_s"]) / maxf(float(pool), 1.0), 1.0)
	if ratio <= OFF_RATIO or frac <= OFF_RATIO:
		p.emitting = false
		return
	var pm: ParticleProcessMaterial = em["pms"][k]
	var mat: ShaderMaterial = em["mats"][k]
	var inited: Array = em["inited"]
	if not inited[k]:
		p.lifetime = float(c["lifetime_s"])
		var curve := Curve.new()
		curve.min_value = 0.0
		curve.max_value = 8.0
		curve.add_point(Vector2(0, 1.0))
		curve.add_point(Vector2(1, float(c["size_end_m"]) / maxf(float(c["size_m"]), 1e-4)))
		var ct := CurveTexture.new()
		ct.curve = curve
		pm.scale_curve = ct
		inited[k] = true
	var el := deg_to_rad(float(c["elevation_deg"]))
	var back := -fwd.normalized()
	var rel := (back * cos(el) + up.normalized() * sin(el)) * float(c["exit_speed_mps"])
	rel += left.normalized() * float(c["side"]) * float(c["exit_speed_mps"])
	var total := vel * float(c["carry"]) + rel
	var speed := total.length()
	if speed < 0.01:
		total = back * 0.5
		speed = 0.5
	pm.direction = total / speed
	pm.initial_velocity_min = speed * 0.75
	pm.initial_velocity_max = speed * 1.15
	pm.spread = float(c["spread_deg"])
	pm.gravity = Vector3(0, -9.81 * float(c["gravity_scale"]), 0)
	var damp := float(c["drag_per_s"]) * speed * 0.6
	pm.damping_min = damp * 0.7
	pm.damping_max = damp * 1.3
	pm.scale_min = float(c["size_m"]) * 0.7
	pm.scale_max = float(c["size_m"]) * 1.3
	var col: Color = c["rgb"]
	pm.color = Color(col.r, col.g, col.b, float(c["opacity"]))
	mat.set_shader_parameter("light_color", Vector3(_light.r, _light.g, _light.b))
	p.amount_ratio = frac
	p.emitting = true

func debug_state() -> String:
	var out := PackedStringArray()
	out.append("emitters=%d density=%.2f enabled=%s dump=%d" % [_emitters.size(), density, str(enabled), last_dump.size()])
	if last_dump.size() > 2:
		var c2: Dictionary = last_dump[2]["channels"][0]
		out.append("w2water ratio=%.2f rate=%.1f life=%.2f pool=%d" % [float(c2["ratio"]), float(c2["rate_per_s"]), float(c2["lifetime_s"]), int(c2["pool"])])
	for i in range(_emitters.size()):
		var e: Dictionary = _emitters[i]
		for k in range(4):
			var p: GPUParticles3D = e["parts"][k]
			if p.emitting:
				var pm: ParticleProcessMaterial = e["pms"][k]
				out.append("w%d/%s amount=%d ratio=%.2f life=%.2f pos=%s dir=%s v=%.1f sc=%.2f" % [i, MATERIALS[k], p.amount, p.amount_ratio, p.lifetime, str(p.global_position), str(pm.direction), pm.initial_velocity_max, pm.scale_max])
	return " | ".join(out)

func stats() -> Dictionary:
	return {"avg_ms": float(frame_total_us) / 1000.0 / maxf(float(frames), 1.0), "frames": frames}
