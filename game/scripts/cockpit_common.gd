extends Node3D
const DriverState := preload("res://scripts/driver_state.gd") # preloaded once: this is called several times per frame
# Visual-only GLB extraction and data-driven mounts. No driver/physics logic.
# The layout per car art: which sockets take which controls. A model file not listed here has no common cockpit.
const LAYOUTS := {
	"car_hyper.glb": "res://../data/cockpits/car_hyper_common.json",
	"car_hyper_b.glb": "res://../data/cockpits/car_hyper_b_common.json",
}
const DEFAULT_LAYOUT := "car_hyper.glb" # attach_to without a source path (tests)
var simulation: Node
var vehicle_name := ""
var model_path := ""
var _mounted: Array[Node3D] = []
var _parts: Dictionary = {}  # mount id -> mounted part (cockpit_<id>)
var _blanks: Dictionary = {} # mount id -> blank cap clone shown while the control is unavailable (EPB, unoffered drive modes)
var mouse: Node = null       # cockpit_mouse.gd adapter (clicking the controls), null without a simulation
var _layout: Dictionary = {}
var _materials: Dictionary = {}
var _lamp_specs: Dictionary = {}
var _only_when: Dictionary = {} # mount id -> powertrain snapshot flag that must be true for the part to show (the N2O switch: nitrous_fitted)
var _poses: Array = [] # {node, rest (Basis), axis (glTF), angles, channel}: controls posed from a control channel
var _replaces: Dictionary = {} # mount id -> car-model node that shows while the part is not shown (the blank N2O cover)
var _selector: Dictionary = {} # {node, rest (position), axis (glTF), step (m)}: the car art's own P R N D selector
var _glows: Array = []         # {node, rule}: small lamps over the car art's own dark indicator strips and P R N D dots

static func has_layout(model_file: String) -> bool:
	return LAYOUTS.has(model_file)

static func layout_path(source_path: String) -> String:
	var file := source_path.get_file()
	return str(LAYOUTS.get(file if file != "" else DEFAULT_LAYOUT, ""))

static func attach_to(model: Node3D, sim: Node = null, car: String = "", source_path: String = "") -> Node3D:
	var existing := model.get_node_or_null("CommonCockpit")
	if existing != null: return existing
	var script := load("res://scripts/cockpit_common.gd")
	var node: Node3D = script.new()
	node.name = "CommonCockpit"
	node.set("simulation",sim)
	node.set("vehicle_name",car)
	node.set("model_path",source_path)
	model.add_child(node)
	return node

static func iso(v: Array) -> Vector3:
	return Vector3(float(v[1]),float(v[2]),float(v[0]))

static func mount_basis(normal: Array, up: Array) -> Basis:
	var z := iso(normal).normalized()
	var x := iso(up)
	x = (x-z*x.dot(z)).normalized()
	var y := z.cross(x).normalized()
	# Part glTF axes are ISO Y,Z,X, not ISO X,Y,Z.
	return Basis(y,z,x)

func _ready() -> void:
	var model := get_parent() as Node3D
	# Garage reflection clones already contain the mounted trees.
	if model.has_meta("common_cockpit_mounted"):
		set_process(false)
		return
	var path := ProjectSettings.globalize_path(layout_path(model_path))
	var layout_value = JSON.parse_string(FileAccess.get_file_as_string(path))
	if not layout_value is Dictionary:
		push_error("Common cockpit: invalid layout %s" % path)
		return
	_layout = layout_value
	var base := path.get_base_dir()
	var rig: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(base.path_join(_layout["rig"])))
	for spec in rig.get("lights",{}).values():
		for material in spec["materials"]: _lamp_specs[material] = spec
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	if doc.append_from_file(base.path_join(_layout["model"]),state) != OK:
		push_error("Common cockpit: cannot load parts GLB")
		return
	var library := doc.generate_scene(state)
	if library == null: return
	# Read engine-neutral socket frames from the rig; GLTF metadata forwarding
	# is importer-dependent. Explicit node metadata can override it in tests/scenes.
	var socket_frames: Dictionary = {}
	var car_rig_path := model_path.get_basename()+".rig.json"
	if model_path != "" and FileAccess.file_exists(car_rig_path):
		var car_rig_value = JSON.parse_string(FileAccess.get_file_as_string(car_rig_path))
		if car_rig_value is Dictionary:
			for frame in car_rig_value.get("sockets",[]): socket_frames[frame["name"]] = frame
	for mount in _layout["mounts"]:
		if mount.has("art"): continue # the car art's own control (paddle, DRS button): nothing to mount, cockpit_mouse.gd moves it
		# A control that exists only on some cars ("only_when": a snapshot flag) needs the live car to decide: without a
		# simulation (garage preview, pure-GDScript tests) it is not mounted at all.
		if mount.has("only_when") and simulation == null: continue
		var source := library.find_child("part_"+str(mount["part"]),true,false) as Node3D
		if source == null:
			push_error("Common cockpit: missing part %s" % mount["part"])
			continue
		var socket := model.find_child(str(mount["socket"]),true,false) as Node3D
		var parent: Node3D = socket if socket != null else model.find_child(str(mount["parent"]),true,false) as Node3D
		if parent == null and str(mount["parent"]).begins_with("car_hyper"): parent = model
		if parent == null:
			push_error("Common cockpit: missing mount parent %s" % mount["parent"])
			continue
		var part := source.duplicate() as Node3D
		part.name = "cockpit_"+str(mount["id"])
		var normal: Array = mount["normal"]
		var up: Array = mount["up"]
		if socket != null:
			var frame: Dictionary = socket_frames.get(mount["socket"],{})
			normal = frame.get("normal",normal)
			up = frame.get("up",up)
			normal = socket.get_meta("normal",normal)
			up = socket.get_meta("up",up)
		# "offset" (ISO, in the socket's frame) places one of several controls that share a socket (a button row).
		part.transform = Transform3D(mount_basis(normal,up),iso(mount.get("offset",[0,0,0])) if socket != null else iso(mount["position"]))
		parent.add_child(part)
		if mount.has("legend"): enlarge_legend(part,str(mount["part"]),_layout["legends"][mount["legend"]])
		_mounted.append(part)
		_parts[str(mount["id"])] = part
		if mount.has("only_when"):
			_only_when[str(mount["id"])] = str(mount["only_when"])
			part.visible = false # until the first snapshot says the car has it
			if mount.has("replaces"):
				var cover := model.find_child(str(mount["replaces"]),true,false) as Node3D
				if cover != null:
					cover.set_meta("rg_keep_separate",true) # car_mesh_merge.gd must not bake it into the cabin
					_replaces[str(mount["id"])] = cover
		_copy_lamp_materials(part)
	library.free()
	_make_blank_caps()
	for rule in _layout.get("poses",[]):
		for part in _mounted:
			var node := part.find_child(str(rule["node"]),true,false) as Node3D
			if node == null: continue
			_poses.append({"node":node,"rest":node.transform.basis,"axis":iso(rule["axis"]).normalized(),"angles":rule["angles_rad"],"channel":str(rule["channel"])})
	_setup_selector(model,car_rig_path)
	_make_glows()
	model.set_meta("common_cockpit_mounted",true)
	print("RG_COCKPIT_COMMON mounted=%d" % _mounted.size())
	set_process(simulation != null)
	_attach_mouse(path, car_rig_path, model)

# The layout's "legends" presets, named by a mount's "legend": a console seen from farther off than the original
# hypercar's needs a wider button and a taller legend. Only this mounted copy changes; the shared part does not.
# width_scale widens housing and cap (part y); the legend's own strokes are stretched to height_m (part x) and as
# wide as they get at that scale, up to max_width_m. A symbol drawn above the text (TC's car) is dropped.
static func enlarge_legend(part: Node3D, pid: String, preset: Dictionary) -> void:
	var width_scale := float(preset["width_scale"])
	var stack: Array[Node] = [part]
	while not stack.is_empty():
		var node := stack.pop_back() as Node
		for child in node.get_children(): stack.append(child)
		var mesh_node := node as MeshInstance3D
		if mesh_node == null: continue
		var mesh := ArrayMesh.new()
		for surface in range(mesh_node.mesh.get_surface_count()):
			var material := mesh_node.mesh.surface_get_material(surface)
			var arrays := mesh_node.mesh.surface_get_arrays(surface)
			if material != null and material.resource_name == "legend_" + pid:
				var bright := material.duplicate() as StandardMaterial3D
				bright.emission_enabled = true
				bright.emission = bright.albedo_color
				bright.emission_energy_multiplier = float(preset["emission"])
				material = bright
				arrays = _stretched_legend(arrays,float(preset["text_top_m"]),float(preset["height_m"]),float(preset["max_width_m"]))
			else:
				var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
				for i in range(vertices.size()): vertices[i].x *= width_scale
				arrays[Mesh.ARRAY_VERTEX] = vertices
			mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES,arrays)
			mesh.surface_set_material(surface,material)
		var overrides: Array[Material] = []
		for surface in range(mesh.get_surface_count()): overrides.append(mesh_node.get_surface_override_material(surface))
		mesh_node.mesh = mesh
		for surface in range(overrides.size()): mesh_node.set_surface_override_material(surface,overrides[surface])

# Mesh axes of a part: x = across the button, z = up the text. Triangles reaching above text_top_m are the symbol.
static func _stretched_legend(arrays: Array, text_top_m: float, height_m: float, max_width_m: float) -> Array:
	var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	var indices := PackedInt32Array()
	if arrays[Mesh.ARRAY_INDEX] != null: indices = arrays[Mesh.ARRAY_INDEX]
	if indices.is_empty():
		for i in range(vertices.size()): indices.append(i)
	var kept := PackedInt32Array()
	var lo := Vector2(INF,INF)
	var hi := Vector2(-INF,-INF)
	for t in range(0,indices.size(),3):
		if maxf(vertices[indices[t]].z,maxf(vertices[indices[t+1]].z,vertices[indices[t+2]].z)) > text_top_m: continue
		for k in range(3):
			var v := vertices[indices[t+k]]
			kept.append(indices[t+k])
			lo = Vector2(minf(lo.x,v.x),minf(lo.y,v.z))
			hi = Vector2(maxf(hi.x,v.x),maxf(hi.y,v.z))
	if kept.is_empty(): return arrays
	var height_scale := height_m / (hi.y - lo.y)
	var width_scale := minf(height_scale,max_width_m / (hi.x - lo.x))
	var centre := (lo + hi) * 0.5
	for i in range(vertices.size()):
		vertices[i].x = (vertices[i].x - centre.x) * width_scale
		vertices[i].z = (vertices[i].z - centre.y) * height_scale
	var result := arrays.duplicate()
	result[Mesh.ARRAY_VERTEX] = vertices
	result[Mesh.ARRAY_INDEX] = kept
	return result

# A control whose layout entry says blank_when_unavailable gets a hidden clone of the spare blank cap in its place;
# cockpit_mouse.gd shows it while the core reports the control unavailable.
func _make_blank_caps() -> void:
	var spare: Node3D = _parts.get("spare")
	if spare == null: return
	for mount in _layout["mounts"]:
		var control: Dictionary = mount.get("control", {})
		var id := str(mount["id"])
		if not bool(control.get("blank_when_unavailable", false)) or not _parts.has(id): continue
		var part: Node3D = _parts[id]
		var cap := spare.duplicate() as Node3D
		cap.name = "blank_" + id
		cap.transform = part.transform
		if mount.has("legend"): enlarge_legend(cap,"spare",_layout["legends"][mount["legend"]])
		cap.visible = false
		part.get_parent().add_child(cap)
		_blanks[id] = cap

func _attach_mouse(layout_path: String, car_rig_path: String, model: Node3D) -> void:
	if simulation == null or not simulation.has_method("get_vehicle_powertrain"): return
	var node := Node.new()
	node.name = "CockpitMouse"
	node.set_script(load("res://scripts/cockpit_mouse.gd"))
	node.set("simulation", simulation)
	node.set("vehicle_name", vehicle_name)
	add_child(node)
	if node.setup(layout_path, car_rig_path if FileAccess.file_exists(car_rig_path) else "", model, _parts, _blanks):
		mouse = node
	else:
		node.queue_free()

func _copy_lamp_materials(root: Node) -> void:
	var stack: Array[Node] = [root]
	while not stack.is_empty():
		var node := stack.pop_back() as Node
		for child in node.get_children(): stack.append(child)
		if not node is MeshInstance3D: continue
		var mesh_node := node as MeshInstance3D
		for surface in range(mesh_node.mesh.get_surface_count()):
			var material := mesh_node.get_active_material(surface) as StandardMaterial3D
			if material == null or not _lamp_specs.has(material.resource_name): continue
			var copy := material.duplicate() as StandardMaterial3D
			mesh_node.set_surface_override_material(surface,copy)
			if not _materials.has(copy.resource_name): _materials[copy.resource_name] = []
			_materials[copy.resource_name].append(copy)

# The layout's "selector": a node of the car art that slides along its rig joint (prismatic, `slots` equal steps).
func _setup_selector(model: Node3D, car_rig_path: String) -> void:
	var spec: Dictionary = _layout.get("selector",{})
	if spec.is_empty() or not FileAccess.file_exists(car_rig_path): return
	var node := model.find_child(str(spec["node"]),true,false) as Node3D
	if node == null:
		push_error("Common cockpit: missing selector node %s" % spec["node"])
		return
	for entry in JSON.parse_string(FileAccess.get_file_as_string(car_rig_path)).get("nodes",[]):
		if entry.get("name","") != spec["node"] or not entry.has("joint"): continue
		var joint: Dictionary = entry["joint"]
		_selector = {"node":node,"rest":node.position,"axis":iso(joint["axis"]).normalized(),"step":float(joint["max"]) / float(int(spec["slots"]) - 1)}
		return
	push_error("Common cockpit: the car rig has no joint for %s" % spec["node"])

# The layout's "glows": a lamp box laid over an unlit strip or dot modelled in the car art, lit by the same
# DriverActions state as the control it belongs to. Colour and strength come from the parts rig lamp it names.
func _make_glows() -> void:
	for rule in _layout.get("glows",[]):
		var spec: Dictionary = _lamp_specs.get(rule["lamp"],{})
		if spec.is_empty():
			push_error("Common cockpit: unknown glow lamp %s" % rule["lamp"])
			continue
		var rgb: Array = spec["emissive_on"]
		var material := StandardMaterial3D.new()
		material.albedo_color = Color(float(rgb[0]),float(rgb[1]),float(rgb[2]))
		material.emission_enabled = true
		material.emission = material.albedo_color
		material.emission_energy_multiplier = float(spec["emissive_strength_on"])
		var box := BoxMesh.new()
		box.size = iso(rule["size"]).abs()
		var node := MeshInstance3D.new()
		node.name = "glow_" + str(rule["id"])
		node.mesh = box
		node.material_override = material
		node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		node.position = iso(rule["position"])
		node.visible = false
		add_child(node)
		_glows.append({"node":node,"rule":rule})

# 0 P, 1 R, 2 N, 3 D: the selector letter of a selector car (B, S and M<n> sit in D), else the gearbox's own gear;
# the park lock always shows P.
static func selector_slot(snapshot: Dictionary, label: String) -> int:
	if bool(snapshot.get("park_lock_engaged",false)): return 0
	if label != "":
		var slot := "PRN".find(label.left(1))
		return slot if slot >= 0 else 3
	var gear := int(snapshot.get("gear",0))
	return 1 if gear < 0 else (2 if gear == 0 else 3)

var selector_position := -1 # the slot the selector shows (tests)

func update_selector(snapshot: Dictionary, channels: Dictionary = {}) -> void:
	if _layout.get("selector",{}).is_empty() or snapshot.is_empty(): return
	var slot := selector_slot(snapshot,str(RgDriverActions.state("transmission",snapshot,channels)["label"]))
	if slot == selector_position: return
	selector_position = slot
	if not _selector.is_empty():
		(_selector["node"] as Node3D).position = (_selector["rest"] as Vector3) + (_selector["axis"] as Vector3) * (float(_selector["step"]) * slot)

func update_glows(snapshot: Dictionary, channels: Dictionary = {}) -> void:
	for glow in _glows:
		var rule: Dictionary = glow["rule"]
		var on := false
		if rule.has("slot"):
			on = selector_position == int(rule["slot"])
		else:
			var state: Dictionary = RgDriverActions.state(rule["action"],snapshot,channels)
			if rule.has("min_value"): on = bool(state["fitted"]) and float(state["value"]) >= float(rule["min_value"])
			else: on = (int(state["lamp_segments"]) & (1 << int(rule["segment"]))) != 0
		var node: MeshInstance3D = glow["node"]
		if node.visible != on: node.visible = on

func is_glowing(id: String) -> bool:
	for glow in _glows:
		if str(glow["rule"]["id"]) == id: return (glow["node"] as Node3D).visible
	return false

var _lamp_applied: Dictionary = {} # lamp material name -> last applied on/off

func update_lamps(snapshot: Dictionary, channels: Dictionary = {}) -> void:
	var states: Dictionary = {}
	for rule in _layout.get("lamps",[]):
		var name: String = rule["material"]
		var on := false
		if rule.has("action"):
			var action: String = rule["action"]
			if not states.has(action): states[action] = RgDriverActions.state(action,snapshot,channels)
			on = (int(states[action]["lamp_segments"]) & (1 << int(rule["segment"]))) != 0
		else:
			# New driver functions arrive in C1; the existing start ring still
			# reads the published engine state, with no new game behaviour.
			var field: String = rule["field"]
			on = snapshot.has(field) and snapshot.get(field) == rule["equals"]
		if not _lamp_specs.has(name): continue
		# Material parameters are pushed to the RenderingServer only on a change: a setter call re-uploads the
		# material's uniforms even with the same value, every frame for every lamp (perf, 2026-10-15).
		if _lamp_applied.get(name, null) == on: continue
		_lamp_applied[name] = on
		var spec: Dictionary = _lamp_specs[name]
		var rgb: Array = spec["emissive_on"]
		for material in _materials.get(name,[]):
			material.emission_enabled = on
			material.emission = Color(float(rgb[0]),float(rgb[1]),float(rgb[2])) if on else Color.BLACK
			material.emission_energy_multiplier = float(spec["emissive_strength_on"]) if on else 0.0

const FrameProbe := preload("res://scripts/frame_probe.gd")
func _process(_delta: float) -> void:
	var probe_t0 := Time.get_ticks_usec()
	_process_body(_delta)
	FrameProbe.add("cockpit_common", Time.get_ticks_usec() - probe_t0)
func _process_body(_delta: float) -> void:
	if simulation != null and simulation.has_method("get_vehicle_powertrain"):
		var channels: Dictionary = DriverState.channels(simulation) if simulation.has_method("get_control") else {}
		var snapshot: Dictionary = simulation.get_vehicle_powertrain(vehicle_name)
		update_lamps(snapshot,channels)
		update_conditional(snapshot)
		update_selector(snapshot,channels)
		update_glows(snapshot,channels)
	if simulation != null and simulation.has_method("get_control"):
		update_poses(simulation)

# Shows a car-specific control (layout "only_when") only while the snapshot flag is true: the N2O arm switch on a car with
# a nitrous kit. A hidden control is also inert for the mouse (rg::CockpitHit availability reads the same snapshot).
func update_conditional(snapshot: Dictionary) -> void:
	for id in _only_when:
		var part: Node3D = _parts.get(id)
		var show := bool(snapshot.get(_only_when[id], false))
		if part != null and part.visible != show:
			part.visible = show
		var cover: Node3D = _replaces.get(id)
		if cover != null and cover.visible == show:
			cover.visible = not show

func is_part_shown(id: String) -> bool:
	var part: Node3D = _parts.get(id)
	return part != null and part.visible

# Poses the switches listed under "poses" from their control channel (the shared DriverActions state: the O key and
# any cockpit switch move the same channel). Visual only.
func update_poses(sim: Object) -> void:
	for p in _poses:
		var angles: Array = p["angles"]
		var index := clampi(int(round(float(sim.get_control(p["channel"])))),0,angles.size()-1)
		(p["node"] as Node3D).transform.basis = (p["rest"] as Basis) * Basis(p["axis"],float(angles[index]))

func pose_angle(node_name: String) -> float:
	for p in _poses:
		if (p["node"] as Node).name == node_name:
			var n := p["node"] as Node3D
			return ((p["rest"] as Basis).inverse() * n.transform.basis).get_euler().length()
	return NAN

func mounted_count() -> int:
	return _mounted.size()
