extends Node3D
# game/scripts/walker_visual.gd — render of the on-foot player: a procedural
# person (walker_model.gd) animated by RgWalkerAnimation (rg/walker_anim.h) from
# the numbers RgSimulation.get_walker_state() already carries (horizontal and
# vertical speed, grounded, facing). Display only: the pose comes from the
# simulation (origin-relative Godot frame, feet position + facing), nothing is
# decided here. Hidden while no walker exists and in first person (the camera
# is inside the body). Body proportions, gait numbers and colours are
# data/controls/walker.json.

const WalkerModel := preload("res://scripts/walker_model.gd")

var simulation: Node
var director: Node

var _model: Node3D
var _anim: RefCounted
var _was_visible := false

func _ready() -> void:
	name = "WalkerVisual"
	visible = false
	var path := ProjectSettings.globalize_path("res://../data/controls/walker.json")
	_anim = ClassDB.instantiate("RgWalkerAnimation")
	var err: String = _anim.load_config(path)
	if err != "":
		push_warning("walker animation config: " + err + " (built-in defaults)")
	var model_block: Dictionary = {}
	var parsed = JSON.parse_string(FileAccess.get_file_as_string(path))
	if parsed is Dictionary and parsed.get("model") is Dictionary:
		model_block = parsed["model"]
	_model = WalkerModel.new()
	_model.name = "Person"
	add_child(_model)
	if model_block.is_empty():
		push_warning("walker model block missing in " + path)
	else:
		_model.build(_anim.get_body(), model_block)

func _process(delta: float) -> void:
	if simulation == null or int(simulation.get_step_count()) <= 0:
		_hide()
		return
	var ws: Dictionary = simulation.get_walker_state()
	if ws.is_empty():
		_hide()
		return
	var first_person := false
	if director != null:
		var rig: Node3D = director.active_rig()
		first_person = director.active_name == "walker" and rig != null and bool(rig.first_person)
	visible = not first_person
	position = ws["position"]
	var facing: Vector3 = ws["facing"]
	# The person faces -Z: yaw so that -Z -> facing (Godot yaw: counter-clockwise from above = left turn).
	var yaw := atan2(-facing.x, -facing.z)
	rotation = Vector3(0.0, yaw, 0.0)
	if not _was_visible:
		_anim.reset()
		_was_visible = true
	var v: Vector3 = ws.get("velocity", Vector3.ZERO)
	var pose: Dictionary = _anim.step(Vector2(v.x, v.z).length(), v.y, bool(ws.get("grounded", true)), yaw, delta)
	_model.apply_pose(pose)

func _hide() -> void:
	visible = false
	_was_visible = false
