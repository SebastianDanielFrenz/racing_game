extends SceneTree
# game/scripts/walker_model_shots.gd - contact sheets of the on-foot person model (needs a real renderer):
#   godot --path game --script res://scripts/walker_model_shots.gd -- --out-dir <dir>
# Writes walker_walk.png, walker_run.png, walker_jump.png: eight poses of one cycle side by side, seen from the
# side (and a three-quarter view row). Display check of the model + RgWalkerAnimation only, no simulation.
# Prints RG_WALKER_SHOT lines with the pose numbers behind each sheet.

const WalkerModel := preload("res://scripts/walker_model.gd")
const DT := 1.0 / 60.0

func _initialize() -> void:
	_run.call_deferred()

func _arg(name: String) -> String:
	var a := OS.get_cmdline_user_args()
	var i := a.find(name)
	return a[i + 1] if i >= 0 and i + 1 < a.size() else ""

func _make_person(path: String, model_block: Dictionary, parent: Node3D, x: float) -> Array:
	var anim: RefCounted = ClassDB.instantiate("RgWalkerAnimation")
	var err: String = anim.load_config(path)
	if err != "":
		push_error("RG_WALKER_SHOT config: " + err)
	var model: Node3D = WalkerModel.new()
	parent.add_child(model)
	model.build(anim.get_body(), model_block)
	model.position = Vector3(x, 0.0, 0.0)
	return [anim, model]

func _run() -> void:
	var out_dir := _arg("--out-dir")
	var path := ProjectSettings.globalize_path("res://../data/controls/walker.json")
	var model_block: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(path))["model"]
	var world := Node3D.new()
	root.add_child(world)
	var env := WorldEnvironment.new()
	env.environment = Environment.new()
	env.environment.background_mode = Environment.BG_COLOR
	env.environment.background_color = Color(0.72, 0.8, 0.9)
	env.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.environment.ambient_light_color = Color(0.75, 0.75, 0.8)
	env.environment.ambient_light_energy = 0.7
	world.add_child(env)
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-50.0, 35.0, 0.0)
	world.add_child(sun)
	var ground := MeshInstance3D.new()
	var plane := PlaneMesh.new()
	plane.size = Vector2(40.0, 8.0)
	ground.mesh = plane
	var gm := StandardMaterial3D.new()
	gm.albedo_color = Color(0.35, 0.42, 0.3)
	ground.material_override = gm
	world.add_child(ground)
	var cam := Camera3D.new()
	cam.projection = Camera3D.PROJECTION_ORTHOGONAL
	cam.size = 5.2
	world.add_child(cam)

	var sheets := {
		"walk": {"speed": 1.6, "vz": 0.0, "grounded": true, "frames": 8},
		"run": {"speed": 5.0, "vz": 0.0, "grounded": true, "frames": 8},
		"jump": {"speed": 3.0, "vz": 0.0, "grounded": false, "frames": 8},
	}
	for key in sheets.keys():
		var sheet: Dictionary = sheets[key]
		var n: int = sheet["frames"]
		var persons: Array = []
		for k in n:
			var pair := _make_person(path, model_block, world, (k - (n - 1) * 0.5) * 0.62)
			persons.append(pair)
		# Warm up (accelerate to the speed), then advance person k by k * cycle / n.
		var cadence := 2.4 if key == "walk" else 3.2
		var step_frames := int(round(60.0 / cadence / float(n) * 2.0)) # a full two-step cycle over the sheet
		for k in n:
			var anim: RefCounted = persons[k][0]
			var model: Node3D = persons[k][1]
			var yaw := 0.0
			var pose: Dictionary = {}
			if key == "jump":
				# Stand, then take off with 5 m/s up: person k is k * 0.1 s into the jump (the last ones land).
				for i in 60:
					pose = anim.step(0.0, 0.0, true, yaw, DT)
				var vz := 4.2
				var frames := 6 * k
				for i in frames:
					vz -= 9.81 * DT
					var z_airborne := vz > -4.6 and float(i) < 49.0
					pose = anim.step(sheet["speed"], vz, not (i >= 0 and float(i) * DT < 0.85), yaw, DT)
				if k == 0:
					pose = anim.step(sheet["speed"], 4.2, false, yaw, DT)
			else:
				for i in 150:
					pose = anim.step(sheet["speed"], 0.0, true, yaw, DT)
				for i in k * step_frames:
					pose = anim.step(sheet["speed"], 0.0, true, yaw, DT)
			model.apply_pose(pose)
			if k == 0 or k == n - 1:
				print("RG_WALKER_SHOT %s k=%d pelvis=%.3f gait=%.2f run=%.2f air=%.2f crouch=%.2f" % [key, k, pose["pelvis_height_m"], pose["gait_phase"], pose["run_weight"], pose["air_weight"], pose["crouch"]])
		# Side view (looking along -X... the persons walk toward -Z, so look from +X) and a three-quarter view.
		for view in ["side", "three_quarter"]:
			if view == "side":
				cam.position = Vector3(8.0, 0.95, 0.0)
				cam.look_at(Vector3(0.0, 0.95, 0.0), Vector3.UP)
				cam.size = 1.6 * 1.0
				# Persons are spread along X; looking from +X they would overlap, so spread them along Z for this view.
				for k in n:
					persons[k][1].position = Vector3(0.0, 0.0, (k - (n - 1) * 0.5) * 1.15)
				cam.position = Vector3(8.0, 0.95, 0.0)
				cam.look_at(Vector3(0.0, 0.95, 0.0), Vector3.UP)
				cam.size = 8.6
			else:
				for k in n:
					persons[k][1].position = Vector3((k - (n - 1) * 0.5) * 0.62, 0.0, 0.0)
					persons[k][1].rotation = Vector3(0.0, deg_to_rad(-35.0), 0.0)
				cam.position = Vector3(0.0, 1.3, 8.0)
				cam.look_at(Vector3(0.0, 0.95, 0.0), Vector3.UP)
				cam.size = 5.6
			for i in 3:
				await process_frame
			if view == "side":
				var img := root.get_viewport().get_texture().get_image()
				if out_dir != "":
					img.save_png(out_dir.path_join("walker_%s.png" % key))
		for p in persons:
			(p[1] as Node3D).queue_free()
		await process_frame
	quit(0)
