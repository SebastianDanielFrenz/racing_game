extends Node3D
# Tyre smoke (RACE-17), S2: the simulation and density splat run in the engine-neutral core on the session's stepping
# thread (rg/smoke_runtime.h); this node only uploads each finished grid as an ImageTexture3D and draws one raymarched box
# per smoking car (shaders/tyre_smoke.gdshader). The numbers are data/world/tyre_smoke.json (strict loader in core).
#
# Presentation only: no physics is touched. The grids are already free of every car's cabin (core smoke_grid.h), and the
# rain/snow cabin cull (cabin_cull.gdshaderinc) keeps its global cabin box from this node. Nothing is allocated per frame in
# the simulation; the renderer uploads one 3D texture per car and never blocks the simulation (lock-free triple buffer).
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

var _ok := false
var _visual: Node3D
var _wheels := 0
var _slots: Array = []     # {node: MeshInstance3D, mat: ShaderMaterial, tex: ImageTexture3D, slices: Array, dims: Vector3i}
var _box_node: Node3D
var _half := Vector3.ZERO
var _last_origin := Vector3.ZERO
var _model_id := ""
var _sun: DirectionalLight3D
var _sun_find_t := 0.0
var _noise_tex: ImageTexture3D
var _dims := Vector3i(1, 1, 1)
var _prewarm_left := 0
var _time_s := 0.0
var upload_total_us := 0
var upload_max_frame := 0
var upload_max_used := 0
var upload_max_us := 0
var upload_frames := 0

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
	_dims = Vector3i(maxi(int(cfg.get("grid_cells_x", 64)), 1), maxi(int(cfg.get("grid_cells_y", 32)), 1), maxi(int(cfg.get("grid_cells_z", 64)), 1))
	_noise_tex = _make_noise_texture()
	_ok = true

# A small tiling 3D noise for the billows: random texels, linear filtering and repeat. 16^3 RGBA8 = 16 KB, one fetch/step.
func _make_noise_texture() -> ImageTexture3D:
	var n := 16
	var rng := RandomNumberGenerator.new()
	rng.seed = 0x51E5
	var slices: Array = []
	for z in range(n):
		var img := Image.create_empty(n, n, false, Image.FORMAT_RGBA8)
		for y in range(n):
			for x in range(n):
				img.set_pixel(x, y, Color(rng.randf(), rng.randf(), rng.randf(), 1.0))
		slices.append(img)
	var tex := ImageTexture3D.new()
	tex.create(Image.FORMAT_RGBA8, n, n, n, false, slices)
	return tex

func _make_slot() -> Dictionary:
	var node := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = Vector3.ONE
	node.mesh = mesh
	node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	node.visible = false
	var mat := ShaderMaterial.new()
	mat.shader = load("res://shaders/tyre_smoke.gdshader")
	_set_look_uniforms(mat)
	node.material_override = mat
	add_child(node)
	# Pre-create the 3D texture at the configured dims with zero density, so the first smoke frame never pays the
	# ImageTexture3D.create + 64-image setup (S2 gap: a ~20 ms spike on the first plume).
	var slices: Array = []
	for z in range(_dims.z):
		slices.append(Image.create_empty(_dims.x, _dims.y, false, Image.FORMAT_RGBA8))
	var tex := ImageTexture3D.new()
	tex.create(Image.FORMAT_RGBA8, _dims.x, _dims.y, _dims.z, false, slices)
	mat.set_shader_parameter("density_tex", tex)
	mat.set_shader_parameter("grid_dims", Vector3(_dims.x, _dims.y, _dims.z))
	mat.set_shader_parameter("cell_m", 0.2)
	mat.set_shader_parameter("box_size", Vector3(_dims.x, _dims.y, _dims.z) * 0.2)
	return {"node": node, "mat": mat, "tex": tex, "slices": slices, "dims": _dims}

func _set_look_uniforms(mat: ShaderMaterial) -> void:
	mat.set_shader_parameter("sigma_per_m", float(cfg.get("sigma_per_m", 2.5)))
	mat.set_shader_parameter("g_forward", float(cfg.get("g_forward", 0.6)))
	mat.set_shader_parameter("light_gain", float(cfg.get("light_gain", 1.0)))
	mat.set_shader_parameter("steps_near", int(cfg.get("grid_raymarch_steps_near", 48)))
	mat.set_shader_parameter("steps_far", int(cfg.get("grid_raymarch_steps_far", 20)))
	mat.set_shader_parameter("far_distance_m", float(cfg.get("grid_raymarch_far_distance_m", 35.0)))
	mat.set_shader_parameter("shadow_steps", int(cfg.get("grid_shadow_steps", 6)))
	mat.set_shader_parameter("shadow_distance_m", float(cfg.get("grid_shadow_distance_m", 3.0)))
	mat.set_shader_parameter("density_scale", maxf(density, 0.0))
	mat.set_shader_parameter("density_full", float(cfg.get("grid_density_full", 1.0)))
	mat.set_shader_parameter("noise_tex", _noise_tex)
	mat.set_shader_parameter("noise_scale", float(cfg.get("grid_noise_scale", 0.12)))
	mat.set_shader_parameter("noise_strength", float(cfg.get("grid_noise_strength", 0.45)))
	mat.set_shader_parameter("noise_wind", float(cfg.get("grid_noise_wind", 0.15)))
	mat.set_shader_parameter("noise_rise", float(cfg.get("grid_noise_rise_per_s", 0.06)))
	mat.set_shader_parameter("detail_scale", float(cfg.get("grid_detail_scale", 0.37)))
	mat.set_shader_parameter("wisp_strength", float(cfg.get("grid_wisp_strength", 0.0)))
	mat.set_shader_parameter("ms_gain", float(cfg.get("light_multi_scatter", 0.0)))

# The body's bounding box in the model's axes (wheels, suspension and steering nodes left out) -> the cabin box the rain and
# snow shaders cull against (the smoke grids have their own cabin guard in core).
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
	# The same cabin for the core smoke grid/removal, in the body frame (x forward, y left, z up). The model axes are
	# x across, y up, z forward, so swap them (a symmetric cabin makes the left/right sign irrelevant).
	_box_node = Node3D.new()
	_box_node.name = "SmokeCabinVolume"
	_box_node.position = vol["centre"]
	root.add_child(_box_node)

func is_ready() -> bool:
	return _ok

func pool_total() -> int:
	return int(cfg.get("scene_particle_budget", 0))

func _clear() -> void:
	for s in _slots:
		(s["node"] as Node).queue_free()
	_slots.clear()
	if _box_node != null and is_instance_valid(_box_node):
		_box_node.queue_free()
	_box_node = null
	RenderingServer.global_shader_parameter_set("rg_cabin_half", Vector3.ZERO)

func _bind(v: Node3D) -> void:
	_clear()
	_visual = v
	_wheels = v.get_wheel_entries().size()
	_build_volume(v)
	_ensure_slot(0)
	_prewarm_left = 3

func _find_sun() -> void:
	_sun = null
	var lights := get_tree().root.find_children("*", "DirectionalLight3D", true, false)
	for l in lights:
		if (l as DirectionalLight3D).visible:
			_sun = l
			break

func _update_lighting(delta: float) -> void:
	_sun_find_t -= delta
	if _sun == null or not is_instance_valid(_sun) or _sun_find_t <= 0.0:
		_find_sun()
		_sun_find_t = 1.0
	var sun_dir := Vector3.UP
	var sun_col := Color(1, 1, 1)
	var energy := 0.0
	if _sun != null:
		sun_dir = _sun.global_transform.basis.z.normalized()
		sun_col = _sun.light_color
		energy = maxf(_sun.light_energy, 0.0) * 0.25
	var ambient := Color(0.35, 0.37, 0.42)
	var world := get_viewport().world_3d
	if world != null and world.environment != null:
		var env: Environment = world.environment
		ambient = env.ambient_light_color * maxf(env.ambient_light_energy, 0.0)
		if ambient.r + ambient.g + ambient.b < 0.05:
			ambient = Color(0.35, 0.37, 0.42)
	for s in _slots:
		var mat: ShaderMaterial = s["mat"]
		mat.set_shader_parameter("sun_direction", sun_dir)
		mat.set_shader_parameter("sun_color", Color(sun_col.r, sun_col.g, sun_col.b))
		mat.set_shader_parameter("sun_energy", energy)
		mat.set_shader_parameter("ambient_color", Color(ambient.r, ambient.g, ambient.b))
		mat.set_shader_parameter("ambient_min", float(cfg.get("light_ambient_min", 0.0)))
		mat.set_shader_parameter("sun_iso", float(cfg.get("light_sun_iso", 0.0)))
		mat.set_shader_parameter("density_scale", maxf(density, 0.0))
		mat.set_shader_parameter("density_full", float(cfg.get("grid_density_full", 1.0)))
		mat.set_shader_parameter("time_s", _time_s)
		mat.set_shader_parameter("wind_world", simulation.get_wind_godot())

func _ensure_slot(i: int) -> Dictionary:
	while _slots.size() <= i:
		_slots.append(_make_slot())
	return _slots[i]

func _upload_grid(slot: Dictionary, g: Dictionary) -> bool:
	var nx := int(g["nx"])
	var ny := int(g["ny"])
	var nz := int(g["nz"])
	var cell := float(g["cell_m"])
	if nx <= 0 or ny <= 0 or nz <= 0 or cell <= 0.0:
		return false
	var rgba: PackedByteArray = g["rgba"]
	if rgba.size() < nx * ny * nz * 4:
		return false
	var dims := Vector3i(nx, ny, nz)
	var slices: Array = slot["slices"]
	if dims != slot["dims"]:
		slices.clear()
		var plane := nx * ny * 4
		for z in range(nz):
			var img := Image.create_empty(nx, ny, false, Image.FORMAT_RGBA8)
			slices.append(img)
		slot["slices"] = slices
		slot["dims"] = dims
		var tex := ImageTexture3D.new()
		tex.create(Image.FORMAT_RGBA8, nx, ny, nz, false, slices)
		slot["tex"] = tex
	var plane := nx * ny * 4
	for z in range(nz):
		var img: Image = slices[z]
		img.set_data(nx, ny, false, Image.FORMAT_RGBA8, rgba.slice(z * plane, (z + 1) * plane))
	var tex: ImageTexture3D = slot["tex"]
	tex.update(slices)
	# The box: centred on the grid, local axes = the grid's own (forward, left, up).
	var x_axis: Vector3 = (g["x_axis"] as Vector3).normalized()
	var y_axis: Vector3 = (g["y_axis"] as Vector3).normalized()
	var z_axis := Vector3.UP
	var size := Vector3(nx * cell, ny * cell, nz * cell)
	var origin: Vector3 = g["origin"]
	var basis := Basis(x_axis, y_axis, z_axis)
	var node: MeshInstance3D = slot["node"]
	(node.mesh as BoxMesh).size = size
	node.global_transform = Transform3D(basis, origin + x_axis * size.x * 0.5 + y_axis * size.y * 0.5 + z_axis * size.z * 0.5)
	var mat: ShaderMaterial = slot["mat"]
	mat.set_shader_parameter("density_tex", tex)
	mat.set_shader_parameter("box_size", size)
	mat.set_shader_parameter("grid_dims", Vector3(nx, ny, nz))
	mat.set_shader_parameter("cell_m", cell)
	mat.set_shader_parameter("world_to_local", node.global_transform.affine_inverse())
	mat.set_shader_parameter("grid_to_world", node.global_transform)
	node.visible = true
	return true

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
	if v != _visual:
		_bind(v)
	var origin: Vector3 = simulation.get_render_origin_session()
	_last_origin = origin
	if _box_node != null:
		RenderingServer.global_shader_parameter_set("rg_cabin_xf", _box_node.global_transform.affine_inverse())
		RenderingServer.global_shader_parameter_set("rg_cabin_half", _half if cull_enabled else Vector3.ZERO)
	var wet := 0.0
	if weather_fx != null:
		wet = float(weather_fx.wet_look.get("wetness", 0.0))
	simulation.set_tyre_smoke_wetness(wet)
	simulation.sync_tyre_smoke_world()
	_time_s = Time.get_ticks_msec() * 0.001
	var cam := get_viewport().get_camera_3d()
	if cam != null and v != null:
		simulation.set_tyre_smoke_camera_distance(cam.global_position.distance_to(v.global_position))
	_update_lighting(delta)
	var frames: Array = simulation.get_tyre_smoke_grids()
	var used := 0
	for j in range(frames.size()):
		var g: Dictionary = frames[j]
		var slot := _ensure_slot(used)
		if bool(g.get("empty", true)) or not _upload_grid(slot, g):
			(slot["node"] as MeshInstance3D).visible = false
			continue
		used += 1
	for i in range(used, _slots.size()):
		(_slots[i]["node"] as MeshInstance3D).visible = false
	# Two frames of a zero-density box compile the raymarch shader before the first real plume (pre-warm, gap 9).
	if _prewarm_left > 0 and used == 0:
		var pw := _ensure_slot(0)
		var pw_node: MeshInstance3D = pw["node"]
		var pw_size := Vector3(0.6, 0.6, 0.6)
		(pw_node.mesh as BoxMesh).size = pw_size
		pw_node.global_transform = Transform3D(Basis(), v.global_position + Vector3(0.0, 0.6, 0.0))
		var pw_mat: ShaderMaterial = pw["mat"]
		pw_mat.set_shader_parameter("box_size", pw_size)
		pw_mat.set_shader_parameter("world_to_local", pw_node.global_transform.affine_inverse())
		pw_mat.set_shader_parameter("grid_to_world", pw_node.global_transform)
		pw_node.visible = true
		_prewarm_left -= 1
	var dt_us := Time.get_ticks_usec() - t0
	upload_total_us += dt_us
	if dt_us > upload_max_us:
		upload_max_frame = upload_frames
		upload_max_used = used
	upload_max_us = maxi(upload_max_us, dt_us)
	upload_frames += 1
	FrameProbe.add("tyre_smoke", dt_us)

# Render-thread cost of the upload path (the only smoke work left on the render thread).
func upload_stats() -> Dictionary:
	return {"avg_ms": float(upload_total_us) / 1000.0 / maxf(float(upload_frames), 1.0), "max_ms": float(upload_max_us) / 1000.0, "frames": upload_frames, "max_frame": upload_max_frame, "max_used": upload_max_used}
