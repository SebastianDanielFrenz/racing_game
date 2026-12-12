extends Node
# Live rear-view mirror (physics_sim a045795: car_hyper node rear_mirror, glass material rear_mirror_glass, socket
# socket_rear_mirror). Generic: any car model whose glb has a surface with the material named in
# data/controls/rear_mirror.json ("glass_material") gets it; other cars never create this node.
#
# How: a real mirror shows the world as seen from the eye's reflection about the glass plane, left/right swapped back.
# So a SubViewport (same World3D as the game, own_world_3d off) holds a Camera3D at the eye reflected about the glass
# plane, looking through the glass (backwards), with an OFF-AXIS frustum whose near plane is the glass plane itself and
# whose window is exactly the glass rectangle: everything in front of the glass (windscreen, bonnet, the car's own nose)
# is clipped by the near plane, and the field of view follows the head position like a real mirror. The viewport
# texture goes on the glass surface through an unlit shader that flips u (the mirror image).
# Cost control: the viewport renders only while the active camera is a cockpit camera (within max_eye_distance_m of
# the driver eye) and the glass is in its frustum and faces it; otherwise UPDATE_DISABLED (no GPU/CPU cost beyond this
# script's few vector operations). VR renders it once (mono) from the active camera's position.
const SHADER := """
shader_type spatial;
render_mode unshaded, cull_disabled;
uniform sampler2D mirror_tex : source_color, filter_linear;
uniform float brightness = 1.0;
void fragment() {
	ALBEDO = texture(mirror_tex, vec2(1.0 - UV.x, UV.y)).rgb * brightness;
}
"""
const CONFIG := "res://../data/controls/rear_mirror.json"
const OWN_CAR_LAYER := 1 << 19 # visual layer 20: the own car's meshes when hide_own_car; the mirror camera does not render it

var vehicle_name := ""
var forced_active := false # tests: render regardless of the camera
var enabled := true
var _cfg := {}
var _glass: MeshInstance3D
var _surface := -1
var _eye: Node3D
var _viewport: SubViewport
var _camera: Camera3D
var _material: ShaderMaterial
var _local_centre := Vector3.ZERO
var _local_normal := Vector3.FORWARD
var _glass_w := 0.22
var _glass_h := 0.042
var _frame := 0
var _active := false
var render_count := 0 # tests/diagnostics: frames the mirror viewport was asked to render

static func load_config() -> Dictionary:
	var v = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path(CONFIG)))
	return v if v is Dictionary else {}

# Finds the glass surface (a MeshInstance3D + surface index) in a loaded model, or [null, -1].
static func find_glass(model: Node, material_name: String) -> Array:
	var stack: Array = [model]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is MeshInstance3D and n.mesh != null:
			var mi := n as MeshInstance3D
			for s in range(mi.mesh.get_surface_count()):
				var m := mi.get_active_material(s)
				if m != null and m.resource_name == material_name:
					return [mi, s]
		stack.append_array(n.get_children())
	return [null, -1]

# Adds the mirror to a model when it has the glass and the socket; returns it or null.
static func attach_to(model: Node3D, car: String = "") -> Node:
	if OS.get_environment("RG_REAR_MIRROR") == "0":
		return null
	var existing := model.get_node_or_null("RearMirror")
	if existing != null:
		return existing
	var cfg := load_config()
	if cfg.is_empty() or not bool(cfg.get("enabled", true)):
		return null
	var found := find_glass(model, str(cfg.get("glass_material", "rear_mirror_glass")))
	if found[0] == null or model.find_child(str(cfg.get("socket", "socket_rear_mirror")), true, false) == null:
		return null
	var node := Node.new()
	node.name = "RearMirror"
	node.set_script(load("res://scripts/rear_mirror.gd"))
	node.set("vehicle_name", car)
	node.set("_cfg", cfg)
	node.set("_glass", found[0])
	node.set("_surface", found[1])
	model.add_child(node)
	return node

func _ready() -> void:
	var model := get_parent() as Node3D
	_eye = model.find_child("socket_driver_eye", true, false) as Node3D
	if _eye == null or _glass == null:
		set_process(false)
		return
	_measure_glass(model)
	var width := int(_cfg.get("width_px", 512))
	var height := maxi(8, int(round(width * _glass_h / _glass_w)))
	_viewport = SubViewport.new()
	_viewport.name = "MirrorViewport"
	_viewport.size = Vector2i(width, height)
	_viewport.own_world_3d = false # the game's World3D
	_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	_viewport.msaa_3d = Viewport.MSAA_DISABLED
	_viewport.screen_space_aa = Viewport.SCREEN_SPACE_AA_DISABLED
	_viewport.disable_3d = false
	_viewport.handle_input_locally = false
	_viewport.gui_disable_input = true
	add_child(_viewport)
	_camera = Camera3D.new()
	_camera.name = "MirrorCamera"
	_camera.keep_aspect = Camera3D.KEEP_HEIGHT
	_viewport.add_child(_camera)
	if bool(_cfg.get("hide_own_car", true)):
		# The car has no rear window: from the seat the mirror would show the cabin's own rear. Like a see-through
		# mirror the own car's meshes move from visual layer 1 to layer 20 (every other camera renders both) and
		# the mirror camera leaves layer 20 out, so it shows the world behind the car.
		_camera.cull_mask = 0xFFFFF & ~OWN_CAR_LAYER
		_hide_in(model)
		get_tree().node_added.connect(_on_node_added)
	_camera.current = true
	var shader := Shader.new()
	shader.code = SHADER
	_material = ShaderMaterial.new()
	_material.shader = shader
	_material.resource_name = "rear_mirror_live"
	_material.set_shader_parameter("mirror_tex", _viewport.get_texture())
	_material.set_shader_parameter("brightness", float(_cfg.get("brightness", 1.0)))
	_glass.set_surface_override_material(_surface, _material)
	enabled = true

# Glass centre, normal and size from the mesh surface itself (model-local space of the glass instance).
func _measure_glass(model: Node3D) -> void:
	var arrays := _glass.mesh.surface_get_arrays(_surface)
	var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	if verts.is_empty():
		return
	var lo := verts[0]
	var hi := verts[0]
	var sum := Vector3.ZERO
	for v in verts:
		lo = lo.min(v)
		hi = hi.max(v)
		sum += v
	_local_centre = sum / float(verts.size())
	var normals = arrays[Mesh.ARRAY_NORMAL]
	var nrm := Vector3.ZERO
	if normals is PackedVector3Array and not normals.is_empty():
		for nv in normals:
			nrm += nv
	if nrm.length() < 0.5 and verts.size() >= 3:
		nrm = (verts[1] - verts[0]).cross(verts[2] - verts[0])
	_local_normal = nrm.normalized()
	# The quad's extents: thickness = along the normal (about 0), the two others = width (longer) and height.
	var ext := hi - lo
	var dims: Array = [ext.x, ext.y, ext.z]
	dims.sort()
	if dims[1] > 0.001:
		_glass_w = maxf(dims[2], dims[1])
		_glass_h = minf(dims[2], dims[1])
		if _glass_h < 0.002:
			_glass_h = 0.042 # a degenerate (zero-height) AABB: keep the authored size
		# A tilted quad's AABB is larger than the quad: measure along the quad's own axes instead.
	var right_local := Vector3.UP.cross(_local_normal)
	if right_local.length() < 0.1:
		right_local = Vector3.RIGHT
	right_local = right_local.normalized()
	var up_local := _local_normal.cross(right_local).normalized()
	var w_lo := INF
	var w_hi := -INF
	var h_lo := INF
	var h_hi := -INF
	for v in verts:
		var a := (v - _local_centre).dot(right_local)
		var b := (v - _local_centre).dot(up_local)
		w_lo = minf(w_lo, a)
		w_hi = maxf(w_hi, a)
		h_lo = minf(h_lo, b)
		h_hi = maxf(h_hi, b)
	_glass_w = maxf(w_hi - w_lo, 0.001)
	_glass_h = maxf(h_hi - h_lo, 0.001)
	_local_centre += right_local * (w_lo + w_hi) * 0.5 + up_local * (h_lo + h_hi) * 0.5

func is_active() -> bool:
	return _active

func viewport() -> SubViewport:
	return _viewport

func glass_size() -> Vector2:
	return Vector2(_glass_w, _glass_h)

func _process(_dt: float) -> void:
	if _viewport == null:
		return
	var main_cam := get_viewport().get_camera_3d()
	var want := enabled and _glass.is_visible_in_tree() and (main_cam != null or forced_active)
	var eye_pos := Vector3.ZERO
	var centre := _glass.global_transform * _local_centre
	var normal := (_glass.global_transform.basis * _local_normal).normalized()
	if want:
		eye_pos = main_cam.global_position if main_cam != null else _eye.global_position
		if not forced_active:
			want = eye_pos.distance_to(_eye.global_position) <= float(_cfg.get("max_eye_distance_m", 1.6)) \
				and main_cam.is_position_in_frustum(centre)
		if want and (eye_pos - centre).dot(normal) < 0.0:
			normal = -normal # always the side the eye is on
		want = want and (eye_pos - centre).dot(normal) > 0.005
	if not want:
		if _active:
			_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
			_active = false
		return
	# Aim: the modelled glass is untilted, so from a normal seat the eye's reflected line of sight points up into the
	# headliner. A driver adjusts the mirror; this does the same for the view (the housing itself is not tilted): the
	# glass normal is rotated (at most max_aim_deg from the modelled one) so the line of sight from the eye through the
	# glass centre is reflected to aim_pitch_deg above/below the car's rearward horizontal.
	if bool(_cfg.get("auto_aim", true)):
		var car_basis := (get_parent() as Node3D).global_transform.basis
		var rear := -(car_basis * Vector3(0, 0, 1)).normalized()
		var up_c := (car_basis * Vector3.UP).normalized()
		var pitch := deg_to_rad(float(_cfg.get("aim_pitch_deg", -2.0)))
		var t := rear * cos(pitch) + up_c * sin(pitch)
		var v := (centre - eye_pos).normalized()
		var aimed := (t - v).normalized()
		var max_rad := deg_to_rad(float(_cfg.get("max_aim_deg", 25.0)))
		var ang := normal.angle_to(aimed)
		if ang > max_rad and ang > 1e-5:
			aimed = normal.slerp(aimed, max_rad / ang)
		if (eye_pos - centre).dot(aimed) > 0.005:
			normal = aimed
	var every := maxi(1, int(_cfg.get("update_every_n_frames", 1)))
	_frame += 1
	if (_frame % every) != 0 and _active:
		return
	# The reflected eye is on the far (front) side of the glass; the camera looks through the glass along the normal
	# (towards the driver, i.e. rearwards), near plane = the glass plane.
	var d := (eye_pos - centre).dot(normal)
	var virtual_eye := eye_pos - 2.0 * d * normal
	var look := normal # from the reflected eye (in front of the glass) through the glass: towards the driver side = rearwards
	var car_up := (get_parent() as Node3D).global_transform.basis * Vector3.UP # the model root's up (glTF +Y), with the car's roll/pitch
	var up := (car_up - look * car_up.dot(look)).normalized()
	_camera.global_transform = Transform3D(Basis.looking_at(look, up), virtual_eye)
	# The glass plane is exactly d in front of the camera: near plane = the glass plane, frustum window = the glass
	# rectangle (size = its height, offset = where its centre sits relative to the camera axis).
	var rel := _camera.global_transform.affine_inverse() * centre
	_camera.projection = Camera3D.PROJECTION_FRUSTUM
	_camera.size = _glass_h
	_camera.frustum_offset = Vector2(rel.x, rel.y)
	_camera.near = maxf(d, 0.01)
	_camera.far = main_cam.far if main_cam != null else 2000.0
	if not _active:
		_viewport.render_target_update_mode = SubViewport.UPDATE_ALWAYS
		_active = true
	render_count += 1

func _hide_in(root: Node) -> void:
	var stack: Array = [root]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is VisualInstance3D:
			_move_layer(n)
		stack.append_array(n.get_children())

func _move_layer(vi: VisualInstance3D) -> void:
	if vi is MeshInstance3D and (vi.layers & 1) != 0:
		vi.layers = (vi.layers & ~1) | OWN_CAR_LAYER

func _on_node_added(node: Node) -> void:
	if node is MeshInstance3D and get_parent().is_ancestor_of(node):
		_move_layer(node)
