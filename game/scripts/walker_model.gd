extends Node3D
# game/scripts/walker_model.gd — a generic person built from primitive meshes
# (capsules, spheres, boxes; no imported asset) that applies a WalkerPose from
# RgWalkerAnimation. Display only. The proportions are RgWalkerAnimation's
# body block, the colours and thicknesses the "model" block of
# data/controls/walker.json. The model's origin is the soles' plane under the
# person and it faces -Z (Godot forward); the sign conversions from the rig
# frame of rg/walker_anim.h (x right, z forward) are all in apply_pose().

var _body: Dictionary
var _m: Dictionary

var _pelvis: Node3D
var _torso: Node3D
var _head: Node3D
var _hip: Array[Node3D] = []
var _knee: Array[Node3D] = []
var _ankle: Array[Node3D] = []
var _shoulder: Array[Node3D] = []
var _elbow: Array[Node3D] = []

func build(body: Dictionary, model: Dictionary) -> void:
	_body = body
	_m = model
	var skin := Color.html(str(_m["skin"]))
	var hair := Color.html(str(_m["hair"]))
	var shirt := Color.html(str(_m["shirt"]))
	var trousers := Color.html(str(_m["trousers"]))
	var shoes := Color.html(str(_m["shoes"]))
	var hip_w: float = body["hip_half_width_m"]
	var sh_w: float = body["shoulder_half_width_m"]

	_pelvis = Node3D.new()
	_pelvis.name = "Pelvis"
	add_child(_pelvis)
	# The pelvis block (trousers colour) and the torso above it (shirt colour):
	# capsules squeezed to an elliptical cross-section.
	var pelvis_h: float = _m["pelvis_height_m"]
	_pelvis.add_child(_ellipsoid_capsule(float(_m["pelvis_half_width_m"]), float(_m["pelvis_half_depth_m"]), pelvis_h, trousers, Vector3(0.0, 0.0, 0.0)))

	_torso = Node3D.new()
	_torso.name = "Torso"
	_pelvis.add_child(_torso)
	var torso_len: float = body["torso_m"]
	_torso.add_child(_ellipsoid_capsule(float(_m["torso_half_width_m"]), float(_m["torso_half_depth_m"]), torso_len + 0.04, shirt, Vector3(0.0, torso_len * 0.5 + 0.01, 0.0)))

	var neck := _capsule(0.045, float(body["neck_m"]) + 0.05, skin)
	neck.position = Vector3(0.0, torso_len + float(body["neck_m"]) * 0.5, 0.0)
	_torso.add_child(neck)
	_head = Node3D.new()
	_head.name = "Head"
	_head.position = Vector3(0.0, torso_len, 0.0)
	_torso.add_child(_head)
	var hr: float = body["head_radius_m"]
	var head_centre := Vector3(0.0, float(body["neck_m"]) + hr, 0.0)
	_head.add_child(_sphere(hr, skin, head_centre, Vector3(0.9, 1.08, 1.0)))
	# Hair: a slightly larger cap over the back and top of the head, the face stays skin-coloured.
	_head.add_child(_sphere(hr * 1.06, hair, head_centre + Vector3(0.0, hr * 0.14, hr * 0.26), Vector3(0.9, 1.0, 1.0)))
	_head.add_child(_sphere(hr * 0.2, skin, head_centre + Vector3(0.0, -hr * 0.1, -hr * 0.98), Vector3(0.7, 1.0, 1.0)))

	for side in 2:
		var sgn := -1.0 if side == 0 else 1.0 # left = -X (the person faces -Z), right = +X
		# Leg: hip pivot -> thigh -> knee pivot -> shin -> ankle pivot -> foot.
		var hip := Node3D.new()
		hip.name = "Hip" + ("L" if side == 0 else "R")
		hip.position = Vector3(sgn * hip_w, 0.0, 0.0)
		_pelvis.add_child(hip)
		_hip.append(hip)
		var thigh_len: float = body["thigh_m"]
		var thigh := _capsule(float(_m["limb_radius_m"]), thigh_len + float(_m["limb_radius_m"]), trousers)
		thigh.position = Vector3(0.0, -thigh_len * 0.5, 0.0)
		hip.add_child(thigh)
		var knee := Node3D.new()
		knee.position = Vector3(0.0, -thigh_len, 0.0)
		hip.add_child(knee)
		_knee.append(knee)
		var shin_len: float = body["shin_m"]
		var shin := _capsule(float(_m["shin_radius_m"]), shin_len + float(_m["shin_radius_m"]), trousers)
		shin.position = Vector3(0.0, -shin_len * 0.5, 0.0)
		knee.add_child(shin)
		var ankle := Node3D.new()
		ankle.position = Vector3(0.0, -shin_len, 0.0)
		knee.add_child(ankle)
		_ankle.append(ankle)
		var foot_len: float = body["foot_length_m"]
		var foot_h: float = float(body["ankle_height_m"]) + 0.01
		var foot := MeshInstance3D.new()
		var box := BoxMesh.new()
		box.size = Vector3(float(_m["foot_width_m"]), foot_h, foot_len)
		foot.mesh = box
		foot.material_override = _material(shoes)
		# The heel sits 0.07 m behind the ankle; the sole is the plane `ankle_height_m` below it.
		foot.position = Vector3(0.0, -float(body["ankle_height_m"]) + foot_h * 0.5, -(foot_len * 0.5 - 0.07))
		ankle.add_child(foot)

		# Arm: shoulder pivot -> upper arm (sleeve) -> elbow pivot -> forearm -> hand.
		var shoulder := Node3D.new()
		shoulder.name = "Shoulder" + ("L" if side == 0 else "R")
		shoulder.position = Vector3(sgn * sh_w, torso_len - 0.04, 0.0)
		_torso.add_child(shoulder)
		_shoulder.append(shoulder)
		var ua_len: float = body["upper_arm_m"]
		var ua := _capsule(float(_m["upper_arm_radius_m"]), ua_len + float(_m["upper_arm_radius_m"]), shirt)
		ua.position = Vector3(0.0, -ua_len * 0.5, 0.0)
		shoulder.add_child(ua)
		var elbow := Node3D.new()
		elbow.position = Vector3(0.0, -ua_len, 0.0)
		shoulder.add_child(elbow)
		_elbow.append(elbow)
		var fa_len: float = body["forearm_m"]
		var fa := _capsule(float(_m["forearm_radius_m"]), fa_len + float(_m["forearm_radius_m"]), skin)
		fa.position = Vector3(0.0, -fa_len * 0.5, 0.0)
		elbow.add_child(fa)
		elbow.add_child(_sphere(float(_m["hand_radius_m"]), skin, Vector3(0.0, -fa_len - float(_m["hand_radius_m"]) * 0.6, 0.0), Vector3(0.9, 1.2, 0.8)))

	apply_pose({})

# pose: RgWalkerAnimation.step()'s dictionary ({} = the standing pose).
func apply_pose(pose: Dictionary) -> void:
	var height: float = pose.get("pelvis_height_m", float(_body["thigh_m"]) + float(_body["shin_m"]) + float(_body["ankle_height_m"]))
	_pelvis.position = Vector3(float(pose.get("pelvis_lateral_m", 0.0)), height, 0.0)
	# Rig frame -> Godot (-Z forward, +X right): a hanging limb swings forward with +X rotation, a leaning
	# torso goes forward with -X rotation, "right side down" is a -Z rotation, a left turn is +Y.
	_pelvis.rotation = Vector3(0.0, float(pose.get("pelvis_yaw", 0.0)), -float(pose.get("pelvis_roll", 0.0)))
	_torso.rotation = Vector3(-float(pose.get("torso_pitch", 0.0)), float(pose.get("torso_yaw", 0.0)), -float(pose.get("torso_roll", 0.0)))
	_head.rotation = Vector3(-float(pose.get("head_pitch", 0.0)), 0.0, 0.0)
	var legs: Array = [pose.get("left_leg", Vector3.ZERO), pose.get("right_leg", Vector3.ZERO)]
	var arms: Array = [pose.get("left_arm", Vector3.ZERO), pose.get("right_arm", Vector3.ZERO)]
	for side in 2:
		var leg: Vector3 = legs[side]
		_hip[side].rotation = Vector3(leg.x, 0.0, 0.0)
		_knee[side].rotation = Vector3(-leg.y, 0.0, 0.0)
		_ankle[side].rotation = Vector3(leg.z, 0.0, 0.0)
		var arm: Vector3 = arms[side]
		# Abduction swings the hanging arm outward: +Z rotation moves its hand toward +X, so the left arm (at -X) needs the opposite sign.
		_shoulder[side].rotation = Vector3(arm.x, 0.0, arm.y * (-1.0 if side == 0 else 1.0))
		_elbow[side].rotation = Vector3(arm.z, 0.0, 0.0)

func _material(color: Color) -> StandardMaterial3D:
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	material.roughness = 0.85
	return material

func _capsule(radius: float, height: float, color: Color) -> MeshInstance3D:
	var node := MeshInstance3D.new()
	var mesh := CapsuleMesh.new()
	mesh.radius = radius
	mesh.height = maxf(height, radius * 2.0 + 0.001)
	mesh.radial_segments = 12
	mesh.rings = 4
	node.mesh = mesh
	node.material_override = _material(color)
	return node

func _sphere(radius: float, color: Color, at: Vector3, scale_xyz: Vector3) -> MeshInstance3D:
	var node := MeshInstance3D.new()
	var mesh := SphereMesh.new()
	mesh.radius = radius
	mesh.height = radius * 2.0
	mesh.radial_segments = 16
	mesh.rings = 8
	node.mesh = mesh
	node.material_override = _material(color)
	node.position = at
	node.scale = scale_xyz
	return node

# A capsule of half-width `hw` (x) and half-depth `hd` (z), `length` tall.
func _ellipsoid_capsule(hw: float, hd: float, length: float, color: Color, at: Vector3) -> MeshInstance3D:
	var node := _capsule(hw, length + hw * 0.0, color)
	(node.mesh as CapsuleMesh).height = maxf(length, hw * 2.0 + 0.001)
	node.scale = Vector3(1.0, 1.0, hd / hw)
	node.position = at
	return node
