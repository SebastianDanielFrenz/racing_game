extends SceneTree
# `godot --path game --script res://scripts/radio_logo_shots.gd -- --out <dir>` (a window is needed): draws every logo of
# data/radio/logos.json through radio_logo.gd on a dark 1280x720 background, one PNG for the contact sheet (radio_logos.png).
var _frames := 0
var _out := ""
var _ids: Array = []
var _logo: Control
var _stub: Node

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	for i in range(args.size()):
		if args[i] == "--out" and i + 1 < args.size():
			_out = args[i + 1]
	DirAccess.make_dir_recursive_absolute(_out)
	root.size = Vector2i(1280, 720)
	var bg := ColorRect.new()
	bg.color = Color(0.25, 0.32, 0.25)
	bg.set_anchors_preset(Control.PRESET_FULL_RECT)
	root.add_child(bg)
	var parsed = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/radio/logos.json")))
	_ids = (parsed["logos"] as Dictionary).keys()
	var stub_script := GDScript.new()
	stub_script.source_code = "extends Node\nvar radio = 1\nvar id := ''\nfunc get_state():\n\treturn {'power': true, 'logo_id': id, 'logo_alpha': 1.0, 'logo_left_px': 28.0, 'logo_size_px': 88.0, 'logo_center_y': 0.5}\n"
	stub_script.reload()
	_stub = Node.new()
	_stub.set_script(stub_script)
	root.add_child(_stub)
	_logo = Control.new()
	_logo.set_script(load("res://scripts/radio_logo.gd"))
	_logo.logos_path = ProjectSettings.globalize_path("res://../data/radio/logos.json")
	_logo.player = _stub
	root.add_child(_logo)

func _process(_d: float) -> bool:
	_frames += 1
	if _frames < 3:
		return false
	var idx := (_frames - 3) / 4
	var phase := (_frames - 3) % 4
	if idx >= _ids.size():
		quit(0)
		return true
	if phase == 0:
		_stub.id = _ids[idx]
		return false
	if phase == 3:
		var img := root.get_texture().get_image()
		# the logo sits at x 28..116, y ~ 290..430: crop to that column
		var crop := img.get_region(Rect2i(0, 270, 160, 190))
		crop.save_png(_out.path_join("logo_%s.png" % _ids[idx]))
	return false
