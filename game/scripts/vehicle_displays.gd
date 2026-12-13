extends Node3D
# The screens in a vehicle's cabin (rg/vehicle_display.h through RgVehicleDisplay). A model whose stem has a display
# file (data/displays/<stem>.json) gets, per listed screen, a SubViewport whose texture is shown on the named display
# quad of the model. "pages" screens draw the page view (vehicle_display_screen.gd); a "cluster" screen shows the
# existing driving cluster (digital_cluster.gd). This script only forwards: live value dictionaries in, menu actions
# and touch rays in, the view out. Attached by vehicle_visual.gd before the static mesh merge.
const SCREEN := preload("res://scripts/vehicle_display_screen.gd")
const FEED_INTERVAL_S := 0.1
const CLUSTER_SIZE := Vector2(1024, 400) # digital_cluster.gd draws in this fixed space

var simulation: Node
var vehicle_name := ""
var display: RgVehicleDisplay
var _model: Node3D
var _screens: Array = [] # {id, content, touch, mesh, viewport, canvas, corners [tl, tr, bl] in the mesh's frame}
var _feed_in := 0.0
var _last_error := ""

static func display_path(model_absolute_path: String) -> String:
	var stem := model_absolute_path.get_file().get_basename()
	return ProjectSettings.globalize_path("res://").path_join("../data/displays/%s.json" % stem).simplify_path()

static func has_displays(model_absolute_path: String) -> bool:
	return FileAccess.file_exists(display_path(model_absolute_path))

# Loads the display file and puts a viewport on every listed quad. False (and a warning) when the file is refused.
func setup(model: Node3D, model_absolute_path: String) -> bool:
	_model = model
	if not ClassDB.class_exists("RgVehicleDisplay"):
		return false
	display = RgVehicleDisplay.new()
	_last_error = display.load(display_path(model_absolute_path))
	if _last_error != "":
		push_warning("vehicle_displays.gd: %s" % _last_error)
		return false
	for def in display.get_displays():
		var mesh := model.find_child(str(def["node"]), true, false) as MeshInstance3D
		if mesh == null:
			push_warning("vehicle_displays.gd: %s has no mesh node '%s' for display '%s'" % [model_absolute_path.get_file(), def["node"], def["id"]])
			continue
		_attach(def, mesh)
	return not _screens.is_empty()

func last_error() -> String:
	return _last_error

func screen_ids() -> Array:
	return _screens.map(func(s): return s["id"])

func get_view(id: String) -> Dictionary:
	for s in _screens:
		if s["id"] == id and s["content"] == "pages":
			return s["canvas"].view
	return {}

func _attach(def: Dictionary, mesh: MeshInstance3D) -> void:
	var size := Vector2i(int(def["width_px"]), int(def["height_px"]))
	var viewport := SubViewport.new()
	viewport.name = "Display_%s" % def["id"]
	viewport.size = size
	viewport.disable_3d = true
	viewport.render_target_update_mode = SubViewport.UPDATE_ONCE
	add_child(viewport)
	var canvas := Control.new()
	if def["content"] == "cluster":
		# The driving cluster keeps its own 1024 x 400 drawing; it is scaled to the screen's height and centred.
		canvas.set_script(load("res://scripts/digital_cluster.gd"))
		canvas.set("simulation", simulation)
		canvas.set("vehicle_name", vehicle_name)
		canvas.size = CLUSTER_SIZE
		var k: float = min(size.x / CLUSTER_SIZE.x, size.y / CLUSTER_SIZE.y)
		canvas.scale = Vector2(k, k)
		canvas.position = (Vector2(size) - CLUSTER_SIZE * k) * 0.5
		var backdrop := ColorRect.new()
		backdrop.color = preload("res://scripts/ui/ui_theme.gd").role(&"surface_cluster")
		backdrop.size = Vector2(size)
		viewport.add_child(backdrop)
	else:
		canvas.set_script(SCREEN)
		canvas.size = Vector2(size)
	viewport.add_child(canvas)
	canvas.draw.connect(func() -> void: viewport.render_target_update_mode = SubViewport.UPDATE_ONCE)
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_texture = viewport.get_texture()
	material.texture_filter = BaseMaterial3D.TEXTURE_FILTER_LINEAR_WITH_MIPMAPS
	mesh.material_override = material
	mesh.set_meta("rg_keep_separate", true) # car_mesh_merge.gd: stays its own instance
	_screens.append({"id": str(def["id"]), "content": str(def["content"]), "touch": bool(def["touch"]), "mesh": mesh,
		"viewport": viewport, "canvas": canvas, "corners": _corners(mesh)})

# The quad's corners by its UVs: (0,0) top-left, (1,0) top-right, (0,1) bottom-left, in the mesh's own frame.
static func _corners(mesh: MeshInstance3D) -> Array:
	if mesh.mesh == null or mesh.mesh.get_surface_count() == 0:
		return []
	var arrays := mesh.mesh.surface_get_arrays(0)
	var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	var uvs = arrays[Mesh.ARRAY_TEX_UV]
	if uvs == null or uvs.size() != vertices.size() or vertices.is_empty():
		return []
	var out := []
	for want in [Vector2(0, 0), Vector2(1, 0), Vector2(0, 1)]:
		var best := 0
		for i in vertices.size():
			if uvs[i].distance_squared_to(want) < uvs[best].distance_squared_to(want):
				best = i
		out.append(vertices[best])
	return out

# ---- input ---------------------------------------------------------------------------------------------------------

# A menu action of the control schema (RgVehicleDisplay.input_actions()) goes to every paged screen.
func handle_action(action_id: String) -> bool:
	var changed := false
	for s in _screens:
		if s["content"] == "pages" and display.input(s["id"], action_id):
			changed = true
	if changed:
		_refresh()
	return changed

# A world-space ray on a touch screen: true when it met a screen (whether or not the touch changed anything).
func touch_ray(origin: Vector3, direction: Vector3) -> bool:
	var best: Dictionary = {}
	var best_hit := Vector3(-1, -1, -1)
	for s in _screens:
		if not s["touch"] or s["corners"].size() != 3:
			continue
		var xf: Transform3D = s["mesh"].global_transform
		var hit: Vector3 = RgVehicleDisplay.ray_uv(origin, direction, xf * s["corners"][0], xf * s["corners"][1], xf * s["corners"][2])
		if hit.z >= 0.0 and (best.is_empty() or hit.z < best_hit.z):
			best = s
			best_hit = hit
	if best.is_empty():
		return false
	if display.touch(best["id"], best_hit.x, best_hit.y):
		_refresh()
	return true

# Where a screen's fraction (u, v) lies in the world (tests and tools aim rays with it).
func screen_point(id: String, u: float, v: float) -> Vector3:
	for s in _screens:
		if s["id"] == id and s["corners"].size() == 3:
			var c: Array = s["corners"]
			return s["mesh"].global_transform * (c[0] + (c[1] - c[0]) * u + (c[2] - c[0]) * v)
	return Vector3.ZERO

func _pointer_allowed(camera: Camera3D) -> bool:
	if camera == null or Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		return false
	var visual := _model.get_parent() if _model != null else null
	var mouse: Node = visual.get_cockpit_mouse() if visual != null and visual.has_method("get_cockpit_mouse") else null
	if mouse != null:
		# The mounted controls' rules (driving live, eye in the seat, no menu, not over a UI element); a control under
		# the pointer takes the click, not the screen behind it.
		return mouse.pointer_allowed(camera) and mouse.hovered_id() == ""
	return true

func _unhandled_input(event: InputEvent) -> void:
	if not (event is InputEventMouseButton) or not event.pressed or event.button_index != MOUSE_BUTTON_LEFT or display == null:
		return
	var camera := get_viewport().get_camera_3d()
	if not _pointer_allowed(camera):
		return
	if touch_ray(camera.project_ray_origin(event.position), camera.project_ray_normal(event.position)):
		get_viewport().set_input_as_handled()

# ---- per frame -----------------------------------------------------------------------------------------------------

func _process(delta: float) -> void:
	if display == null or _screens.is_empty():
		return
	_feed_in -= delta
	if _feed_in > 0.0:
		return
	_feed_in = FEED_INTERVAL_S
	_feed()
	_refresh()

func _feed() -> void:
	if simulation == null or not simulation.has_method("get_vehicle_powertrain"):
		return
	display.clear_values()
	display.set_values("powertrain", simulation.get_vehicle_powertrain(vehicle_name))
	display.set_values("nitrous", simulation.get_vehicle_nitrous(vehicle_name))
	var thermal: Dictionary = simulation.get_vehicle_thermal(vehicle_name)
	display.set_values("thermal", thermal)
	if bool(thermal.get("present", false)):
		display.set_values("thermal", {"fan": "On" if bool(thermal.get("fan_on", false)) else "Off"})
	display.set_values("weather", simulation.get_weather_state())
	for i in int(simulation.get_vehicle_wheel_count(vehicle_name)):
		display.set_values("wheel.%s" % simulation.get_wheel_name(vehicle_name, i), {
			"load_n": float(simulation.get_wheel_load_n(vehicle_name, i)),
			"slip_ratio": float(simulation.get_wheel_slip_ratio(vehicle_name, i)),
			"slip_angle": float(simulation.get_wheel_slip_angle(vehicle_name, i)),
			"surface": str(simulation.get_wheel_surface_name(vehicle_name, i)),
		})
	display.set_damage(simulation.get_damage_state())

func _refresh() -> void:
	for s in _screens:
		if s["content"] == "pages":
			s["canvas"].set_view(display.update(s["id"]))
