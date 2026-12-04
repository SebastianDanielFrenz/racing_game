extends Node3D
# Tyre smoke (RACE-17), presentation only. The law (how much, what colour, which surface, the shared particle budget, the
# cabin box) is core's rg/tyre_smoke.h; this node only draws it: one GPUParticles3D per wheel in WORLD coordinates (the car
# drives out of its own smoke), emitted at the contact patch, spread across the tread by the zone temperatures, drifting with
# the wind, lit by the scene lights (shaders/tyre_smoke.gdshader), and never drawn inside the car: the cabin volume is a global
# shader box (cabin_cull.gdshaderinc, also used by weather_fx.gd for rain and snow) plus a particle collision box around the body
# so smoke slides over the car instead of through it.
# Numbers: data/world/tyre_smoke.json (RgSimulation.get_tyre_smoke_config). Emitters have a fixed pool and are never resized
# while running; the scene budget only changes how much of the pool emits (amount_ratio).
const SurfaceMaterials := preload("res://scripts/surface_materials.gd")
const FrameProbe := preload("res://scripts/frame_probe.gd")
const CONFIG := "world/tyre_smoke.json"

var simulation: Node
var main: Node             # main.gd: the body visuals are created after this node
var visuals: Node          # body_visuals.gd (found through main)
var weather_fx: Node       # weather_fx.gd: the wetness under the car
var vehicle_name := ""
var density := 1.0         # graphics.smoke_density
var cull_enabled := true   # false: the cabin volume is not applied (shots compare with / without)
var cfg: Dictionary = {}
var last: Array = []       # the last per-wheel law output (diagnostics, shots)

var _ok := false
var _visual: Node3D
var _wheels := 0
var _emitters: Array = []
var _burst: GPUParticles3D
var _material: ShaderMaterial
var _box_node: Node3D
var _collider: GPUParticlesCollisionBox3D
var _half := Vector3.ZERO
var _last_origin := Vector3.ZERO
var _model_id := ""

func _ready() -> void:
	process_priority = 60
	var path := SurfaceMaterials.data_dir().path_join(CONFIG)
	if simulation == null or not simulation.has_method("load_tyre_smoke"):
		return
	var err: String = simulation.load_tyre_smoke(path)
	if err != "":
		push_warning("tyre_smoke: " + err)
		return
	cfg = simulation.get_tyre_smoke_config()
	_material = ShaderMaterial.new()
	_material.shader = load("res://shaders/tyre_smoke.gdshader")
	_material.set_shader_parameter("sigma_per_m", float(cfg["sigma_per_m"]))
	_material.set_shader_parameter("g_forward", float(cfg["g_forward"]))
	_material.set_shader_parameter("light_gain", float(cfg["light_gain"]))
	_material.set_shader_parameter("soft_m", float(cfg["soft_m"]))
	_ok = true

func _make_emitter(amount: int, one_shot: bool) -> Dictionary:
	var p := GPUParticles3D.new()
	p.amount = amount
	p.lifetime = float(cfg["lifetime_s"])
	p.local_coords = false
	p.emitting = false
	p.amount_ratio = 0.0
	p.draw_order = GPUParticles3D.DRAW_ORDER_VIEW_DEPTH
	p.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	p.visibility_aabb = AABB(Vector3(-150, -5, -150), Vector3(300, 40, 300))
	p.collision_base_size = float(cfg["size_start_m"]) * 0.25
	if one_shot:
		p.one_shot = true
		p.explosiveness = 1.0
	var m := ParticleProcessMaterial.new()
	m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_BOX
	m.emission_box_extents = Vector3(0.1, 0.02, 0.1)
	m.spread = float(cfg["exit_spread_deg"])
	m.damping_min = float(cfg["drag_per_s"])
	m.damping_max = float(cfg["drag_per_s"])
	m.gravity = Vector3(0, float(cfg["rise_mps2"]), 0)
	m.collision_mode = ParticleProcessMaterial.COLLISION_RIGID
	m.collision_bounce = float(cfg["collision_bounce"])
	m.collision_friction = float(cfg["collision_friction"])
	m.collision_use_scale = true
	# Size: the puff grows from size_start_m to size_end_m over its life.
	var growth := float(cfg["size_end_m"]) / maxf(float(cfg["size_start_m"]), 0.01)
	var grow := Curve.new()
	grow.min_value = 0.0
	grow.max_value = maxf(growth, 1.0)
	grow.add_point(Vector2(0.0, 1.0))
	grow.add_point(Vector2(1.0, growth))
	var grow_tex := CurveTexture.new()
	grow_tex.curve = grow
	m.scale_curve = grow_tex
	# Opacity: rises over fade_in_s, then thins out to nothing at the end of its life.
	var g := Gradient.new()
	var rise := clampf(float(cfg["fade_in_s"]) / float(cfg["lifetime_s"]), 0.001, 0.5)
	g.offsets = PackedFloat32Array([0.0, rise, 1.0])
	g.colors = PackedColorArray([Color(1, 1, 1, 0), Color(1, 1, 1, 1), Color(1, 1, 1, 0)])
	var ramp := GradientTexture1D.new()
	ramp.gradient = g
	m.color_ramp = ramp
	p.process_material = m
	var mesh := QuadMesh.new()
	mesh.size = Vector2(float(cfg["size_start_m"]), float(cfg["size_start_m"]))
	mesh.material = _material
	p.draw_pass_1 = mesh
	add_child(p)
	return {"node": p, "mat": m, "last_patch": Vector3.ZERO, "have_last": false, "dir": Vector3.ZERO}

func _clear() -> void:
	for e in _emitters:
		e["node"].queue_free()
	_emitters.clear()
	if _burst != null:
		_burst.queue_free()
		_burst = null
	if _box_node != null and is_instance_valid(_box_node):
		_box_node.queue_free()
	_box_node = null
	_collider = null
	RenderingServer.global_shader_parameter_set("rg_cabin_half", Vector3.ZERO)

func _bind(v: Node3D) -> void:
	_clear()
	_visual = v
	var entries: Array = v.get_wheel_entries()
	_wheels = entries.size()
	if _wheels == 0:
		return
	for _i in range(_wheels):
		_emitters.append(_make_emitter(int(cfg["pool"]), false))
	var b := _make_emitter(maxi(int(cfg["burst_particles"]), 1), true)
	_burst = b["node"]
	_burst.set_meta("mat", b["mat"])
	_build_volume(v)

# The body's bounding box in the model's axes (wheels, suspension and steering nodes left out) -> the cabin box.
func _build_volume(v: Node3D) -> void:
	var root: Node3D = v.get_model_root()
	if root == null:
		return
	var skip: Array = []
	for e in v.get_wheel_entries():
		for k in ["susp", "steer", "wheel"]:
			if e[k] != null:
				skip.append(e[k])
	var inv := root.global_transform.affine_inverse()
	var lo := Vector3(INF, INF, INF)
	var hi := Vector3(-INF, -INF, -INF)
	for node in root.find_children("*", "MeshInstance3D", true, false):
		var mi := node as MeshInstance3D
		if mi.mesh == null or not mi.visible:
			continue
		var under_wheel := false
		for s in skip:
			if s == mi or s.is_ancestor_of(mi):
				under_wheel = true
				break
		if under_wheel:
			continue
		var box: AABB = (inv * mi.global_transform) * mi.get_aabb()
		lo = lo.min(box.position)
		hi = hi.max(box.end)
	if lo.x == INF:
		return
	_model_id = v.model_absolute_path.get_file().get_basename()
	var vol: Dictionary = simulation.get_tyre_smoke_cabin(_model_id, lo, hi)
	_half = vol["half"]
	_box_node = Node3D.new()
	_box_node.name = "SmokeCabinVolume"
	_box_node.position = vol["centre"]
	root.add_child(_box_node)
	_collider = GPUParticlesCollisionBox3D.new()
	_collider.size = _half * 2.0
	_box_node.add_child(_collider)

func is_ready() -> bool:
	return _ok and _wheels > 0

# Total emitter pool of the car (all wheels): the particles it can hold at once.
func pool_total() -> int:
	return _wheels * int(cfg.get("pool", 0))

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
	if v != _visual or v.get_wheel_entries().size() != _wheels or (_wheels == 0):
		_bind(v)
		if _wheels == 0:
			return
	var origin: Vector3 = simulation.get_render_origin_session()
	var rebased := origin != _last_origin
	_last_origin = origin
	if _box_node != null:
		RenderingServer.global_shader_parameter_set("rg_cabin_xf", _box_node.global_transform.affine_inverse())
		RenderingServer.global_shader_parameter_set("rg_cabin_half", _half if cull_enabled else Vector3.ZERO)
	var wet := 0.0
	if weather_fx != null:
		wet = float(weather_fx.wet_look.get("wetness", 0.0))
	# The shared scene budget: the player's car is the only one with tyre telemetry so far, so it gets its full share.
	var share: Array = simulation.allocate_tyre_smoke_budget([{"emitters": _wheels, "distance_m": 0.0, "visible": true, "player": true}])
	var cap := float(share[0]["ratio_cap"]) if share.size() > 0 else 1.0
	var boost := float(share[0]["size_boost"]) if share.size() > 0 else 1.0
	var out: Array = simulation.update_tyre_smoke(vehicle_name, wet, delta, cap, boost)
	last = out
	var wind: Vector3 = simulation.get_wind_godot()
	var entries: Array = v.get_wheel_entries()
	var root: Node3D = v.get_model_root()
	var lateral: Vector3 = root.global_transform.basis.x.normalized()
	var drag := float(cfg["drag_per_s"])
	for i in range(mini(_wheels, out.size())):
		var e: Dictionary = _emitters[i]
		var o: Dictionary = out[i]
		var wn: Node3D = entries[i]["wheel"]
		if wn == null:
			continue
		var radius: float = simulation.get_wheel_radius(vehicle_name, i)
		var centre: Vector3 = wn.global_position
		var patch := centre - Vector3(0, radius, 0)
		var vel := Vector3.ZERO
		if e["have_last"] and not rebased:
			vel = (patch - e["last_patch"]) / delta
			vel.y = 0.0
		e["last_patch"] = patch
		e["have_last"] = true
		var speed := vel.length()
		if speed > 0.5:
			e["dir"] = vel / speed
		var node: GPUParticles3D = e["node"]
		var m: ParticleProcessMaterial = e["mat"]
		var outward := 1.0 if root.to_local(centre).x >= 0.0 else -1.0
		var width: float = simulation.get_wheel_width(vehicle_name, i)
		var side := lateral * outward * float(o["lateral_centre"]) * width * 0.5
		var yaw_dir: Vector3 = e["dir"] if (e["dir"] as Vector3).length_squared() > 0.1 else -root.global_transform.basis.z
		node.global_transform = Transform3D(Basis.looking_at(yaw_dir, Vector3.UP), patch + side + Vector3(0, 0.02, 0))
		m.emission_box_extents = Vector3(maxf(width * 0.5 * float(o["lateral_half"]), 0.02), 0.02, 0.1)
		var col: Color = o["rgb"]
		m.color = Color(col.r, col.g, col.b, float(o["opacity"]))
		var s := float(o["size_scale"])
		m.scale_min = s * 0.8
		m.scale_max = s * 1.2
		var exit_speed := float(o["exit_speed_mps"])
		m.direction = Vector3(0, 0, -1) # along the emitter's -Z, which points the way the patch travels
		m.initial_velocity_min = exit_speed * 0.8
		m.initial_velocity_max = exit_speed * 1.2
		m.gravity = Vector3(0, float(cfg["rise_mps2"]), 0) + wind * drag
		var ratio := clampf(float(o["amount_ratio"]) * density, 0.0, 1.0)
		node.amount_ratio = ratio
		var on := ratio > 0.001
		if on != node.emitting:
			node.emitting = on
		if rebased and on:
			node.restart()
		if bool(o["puff"]) and _burst != null:
			_burst_at(patch, o, wind)
	FrameProbe.add("tyre_smoke", Time.get_ticks_usec() - t0)

func _burst_at(patch: Vector3, o: Dictionary, wind: Vector3) -> void:
	var m: ParticleProcessMaterial = _burst.get_meta("mat")
	_burst.amount_ratio = 1.0
	_burst.global_position = patch + Vector3(0, 0.1, 0)
	m.color = Color((o["rgb"] as Color).r, (o["rgb"] as Color).g, (o["rgb"] as Color).b, float(o["puff_opacity"]))
	var s := float(o["puff_size_m"]) / maxf(float(cfg["size_start_m"]), 0.01)
	m.scale_min = s * 0.8
	m.scale_max = s * 1.2
	m.direction = Vector3.UP
	m.spread = 180.0
	m.initial_velocity_min = 0.5
	m.initial_velocity_max = 2.0
	m.gravity = Vector3(0, float(cfg["rise_mps2"]), 0) + wind * float(cfg["drag_per_s"])
	_burst.restart()
	_burst.emitting = true
