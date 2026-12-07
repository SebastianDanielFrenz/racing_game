extends SceneTree
# game/scripts/rear_mirror_test.gd - the live rear mirror (rear_mirror.gd) on the real car_hyper model:
#   godot --headless --path game --script res://scripts/rear_mirror_test.gd
# Checks: the glass surface is found by its material name, the mirror is created for the car_hyper model only,
# the viewport is idle unless a camera sits near the driver eye (cockpit view), and a car model without the glass
# gets no mirror. Prints RG_REAR_MIRROR_TEST ok / failures.
var failures := 0

func check(value: bool, label: String) -> void:
	if not value:
		failures += 1
		push_error("rear mirror: " + label)

func _initialize() -> void:
	_run.call_deferred()

func _load(path: String) -> Node3D:
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	if doc.append_from_file(path, state) != OK:
		return null
	var node: Node3D = doc.generate_scene(state)
	node.transform.basis = Basis(Vector3(0, 1, 0), Vector3(0, 0, 1), Vector3(1, 0, 0)) # glTF -> physics frame, as vehicle_visual.gd
	return node

func _run() -> void:
	var Mirror = load("res://scripts/rear_mirror.gd")
	var hyper := _load(ProjectSettings.globalize_path("res://../external/physics_sim/data/models/car_hyper/car_hyper.glb"))
	check(hyper != null, "car_hyper.glb loads")
	root.add_child(hyper)
	var found: Array = Mirror.find_glass(hyper, "rear_mirror_glass")
	check(found[0] != null and found[1] >= 0, "rear_mirror_glass surface found by material name")
	var mirror: Node = Mirror.attach_to(hyper, "player")
	check(mirror != null, "mirror attached to car_hyper")
	if mirror != null:
		await process_frame
		var size: Vector2 = mirror.glass_size()
		check(absf(size.x - 0.22) < 0.01 and absf(size.y - 0.042) < 0.005, "glass measured 0.22 x 0.042 m (got %s)" % size)
		check(mirror.viewport().render_target_update_mode == SubViewport.UPDATE_DISABLED, "viewport idle without a camera")
		check(not mirror.is_active(), "inactive without a camera")
		# A camera at the driver eye, looking forward: the cockpit view.
		var eye: Node3D = hyper.find_child("socket_driver_eye", true, false)
		var cam := Camera3D.new()
		root.add_child(cam)
		cam.global_position = eye.global_position
		cam.look_at(eye.global_position + hyper.global_transform.basis * Vector3(0, 0, 1) * 2.0 + Vector3.UP * 0.1)
		cam.current = true
		await process_frame
		await process_frame
		check(mirror.is_active(), "active with a camera at the driver eye")
		check(mirror.viewport().render_target_update_mode == SubViewport.UPDATE_ALWAYS, "viewport renders in cockpit view")
		# A chase-like camera far away.
		cam.global_position = eye.global_position + Vector3(0, 3, 8)
		cam.look_at(eye.global_position)
		await process_frame
		await process_frame
		check(not mirror.is_active() and mirror.viewport().render_target_update_mode == SubViewport.UPDATE_DISABLED, "idle again for a distant camera")
	# A model without the glass: no mirror.
	var plain := Node3D.new()
	plain.add_child(Node3D.new())
	root.add_child(plain)
	check(Mirror.attach_to(plain) == null, "model without the glass gets no mirror")
	print("RG_REAR_MIRROR_TEST %s" % ("ok" if failures == 0 else "FAILED %d" % failures))
	quit(1 if failures > 0 else 0)
