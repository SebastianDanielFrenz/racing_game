extends SceneTree
# game/scripts/hyper_b_cockpit_shots.gd - driver's-eye stills of a car's cabin in the flat world (needs a window):
#   godot --path game --script res://scripts/hyper_b_cockpit_shots.gd -- --flat --vehicle car_hyper_b --hb-out <dir> [--hb-eye x,y,z]
# --hb-eye = the eye point in CHASSIS coordinates (ISO). Three stills from a camera of its own (ahead, toward the centre
# console, down at the pedals) and one of the game's own cockpit view.
var main: Node
var sim: Node

func _initialize() -> void:
	_run.call_deferred()

func _arg(name: String) -> String:
	var a := OS.get_cmdline_user_args()
	var i := a.find(name)
	return a[i + 1] if i >= 0 and i + 1 < a.size() else ""

func _run() -> void:
	var out_dir := _arg("--hb-out")
	DirAccess.make_dir_recursive_absolute(out_dir)
	var e := _arg("--hb-eye").split(",")
	var eye := Vector3(float(e[0]), float(e[1]), float(e[2])) if e.size() == 3 else Vector3(0.20, 0.33, 0.333)
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while main.get("world_state") != "running":
		await process_frame
		if (Time.get_ticks_msec() - began) / 1000.0 > 150.0:
			quit(1)
			return
	sim = main.get_simulation()
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 1.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0}
	var t0 := float(sim.get_sim_time())
	while float(sim.get_sim_time()) - t0 < 3.0:
		await process_frame
	var hidden: Array = []
	for c in main.get_children():
		if c is CanvasLayer and c.visible:
			hidden.append(c)
			c.visible = false
	var cam := Camera3D.new()
	cam.fov = 80.0
	cam.near = 0.03
	root.add_child(cam)
	cam.make_current()
	# look targets relative to the eye, in the car frame (forward, left, up)
	for shot in [["eye_ahead.png", Vector3(1.0, 0.0, -0.18)], ["eye_console.png", Vector3(0.75, -0.75, -0.45)], ["eye_pedals.png", Vector3(0.8, 0.0, -0.75)], ["eye_door.png", Vector3(0.3, 1.0, -0.35)]]:
		for _i in range(6):
			var car: Transform3D = sim.get_body_transform("chassis")
			var b: Basis = car.basis
			var d: Vector3 = shot[1]
			cam.global_position = car.origin + b.x * eye.x + b.y * eye.y + b.z * eye.z
			cam.look_at(cam.global_position + b.x * d.x + b.y * d.y + b.z * d.z, b.z)
			await process_frame
		root.get_viewport().get_texture().get_image().save_png(out_dir.path_join(shot[0]))
		print("RG_HBS shot %s" % shot[0])
	# daylight exterior set: around the car, in the car frame (forward, left, up), looking at the body centre
	cam.fov = 40.0
	for shot in [["ext_front_three_quarter.png", Vector3(5.2, 3.4, 1.0)], ["ext_side.png", Vector3(0.2, 7.5, 0.4)], ["ext_rear_three_quarter.png", Vector3(-5.4, 3.2, 1.2)], ["ext_front.png", Vector3(7.0, 0.0, 0.4)], ["ext_rear.png", Vector3(-7.0, 0.0, 0.6)], ["ext_top_three_quarter.png", Vector3(4.0, -3.6, 3.2)]]:
		for _i in range(6):
			var car2: Transform3D = sim.get_body_transform("chassis")
			var b2: Basis = car2.basis
			var o: Vector3 = shot[1]
			cam.global_position = car2.origin + b2.x * o.x + b2.y * o.y + b2.z * o.z
			cam.look_at(car2.origin + b2.x * 0.2 + b2.z * 0.05, b2.z)
			await process_frame
		root.get_viewport().get_texture().get_image().save_png(out_dir.path_join(shot[0]))
		print("RG_HBS shot %s" % shot[0])
	cam.queue_free()
	main.set_drive_view("cockpit")
	for _i in range(40):
		await process_frame
	root.get_viewport().get_texture().get_image().save_png(out_dir.path_join("game_cockpit_view.png"))
	for c in hidden:
		c.visible = true
	for _i in range(4):
		await process_frame
	root.get_viewport().get_texture().get_image().save_png(out_dir.path_join("game_cockpit_view_with_overlays.png"))
	print("RG_HBS shot game_cockpit_view.png")
	quit(0)
