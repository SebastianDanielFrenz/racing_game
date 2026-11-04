extends SceneTree
# Fields plan F3 season screenshots (docs/fields_plan.md, owner review stop after F3): the field colour tier on the real
# world at four dates, from above the spawn. Run windowed with the fields world config:
#   RG_WORLD_CONFIG=data/world/world_config_rhein_main_hessen_fields.json
#   godot --path game --resolution 2560x1440 --position 30000,30000 --script res://scripts/field_shots.gd -- --drive
# Shots go to RG_FIELD_SHOTS_OUT (default out/field_shots/<width>x<height>/), one per date and view, named
# <date>_<view>.png. RG_FIELD_SHOTS_DATES (comma list of YYYY-MM-DD) and RG_FIELD_SHOTS_VIEWS (comma list of
# name:dx:dy:height:look_dx:look_dy, metres from the car) override the defaults. The clock stops at 13:30 so the light
# is the same time of day on every date; only the date moves.
const DEFAULT_DATES := "2026-04-20,2026-06-21,2026-08-15,2026-10-15"
const DEFAULT_VIEWS := "high:0:0:160:900:600,low:0:0:35:260:170"
var main: Node
var camera: Camera3D

func _initialize() -> void:
	_run.call_deferred()

func _godot(p: Vector3, origin: Vector3) -> Vector3:
	var d := p - origin
	return Vector3(-d.y, d.z, -d.x)

func _ground(sim: Node, p: Vector2, origin: Vector3) -> float:
	var h: Variant = sim.get_camera_ground_height(_godot(Vector3(p.x, p.y, 0.0), origin))
	if h == null:
		return NAN
	return float(h) + origin.z

func _wait_frames(n: int) -> void:
	for i in range(n):
		await process_frame

# The field colours for the date are on screen: the streamer published after the date change and the recolour sweep
# has reached that version; the terrain stream is idle.
func _wait_fields(view: Node, published_before: int) -> Dictionary:
	var began := Time.get_ticks_msec()
	var st: Dictionary = {}
	while Time.get_ticks_msec() - began < 120000:
		await process_frame
		st = view.get_field_stats()
		var board := int(st.get("board_version", 0))
		if int(st.get("publishes", 0)) > published_before and int(st.get("tiles_resident", 0)) >= int(st.get("tiles_wanted", 1)) \
				and not bool(st.get("sweeping", true)) and int(st.get("swept_version", -1)) == board and view.is_stream_idle():
			return st
	push_warning("RG_FIELD_SHOTS fields did not settle in 120 s: %s" % str(st))
	return st

func _run() -> void:
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while main.world_state != "running":
		if main.world_state == "failed" or Time.get_ticks_msec() - began > 900000:
			push_error("RG_FIELD_SHOTS world startup failed")
			quit(1)
			return
		await process_frame
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 1.0, "steer": 0.0}
	# A harness never owns the mouse: world input off (no capture on a stray click), the cursor free.
	main._input_map.set_world_input_active(false)
	Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
	main.get_director().set_process(false)
	var view: Node = main.get_world_view()
	var st0: Dictionary = view.get_field_stats()
	print("RG_FIELD_SHOTS start stats=%s" % str(st0))
	if not bool(st0.get("enabled", false)):
		push_error("RG_FIELD_SHOTS the field layer is off (RG_WORLD_CONFIG must be the _fields config, graphics.field_detail colour)")
		quit(1)
		return
	camera = Camera3D.new()
	camera.fov = 60
	camera.near = 0.5
	camera.far = 25000
	main.add_child(camera)
	camera.current = true
	# Hide the HUD, gauge, widgets and minimap: the shots are about the ground.
	main._set_world_ui_visible(false)
	for child in main.find_children("*", "CanvasLayer", true, false):
		child.visible = false
	var sim: Node = main.get_simulation()
	var sky = main._sky.sky
	sky.set_rate(0.0)
	sky.set_local_time_h(13.5)
	var size := DisplayServer.window_get_size() # pixels, not the scaled UI size
	var default_dir := ProjectSettings.globalize_path("res://../out/field_shots").path_join("%dx%d" % [int(size.x), int(size.y)])
	var directory := OS.get_environment("RG_FIELD_SHOTS_OUT") if OS.get_environment("RG_FIELD_SHOTS_OUT") != "" else default_dir
	DirAccess.make_dir_recursive_absolute(directory)
	var dates_text := OS.get_environment("RG_FIELD_SHOTS_DATES") if OS.get_environment("RG_FIELD_SHOTS_DATES") != "" else DEFAULT_DATES
	var views_text := OS.get_environment("RG_FIELD_SHOTS_VIEWS") if OS.get_environment("RG_FIELD_SHOTS_VIEWS") != "" else DEFAULT_VIEWS
	var car: Vector3 = main.chassis_session_position()
	for date in dates_text.split(","):
		var parts := date.split("-")
		var published := int(view.get_field_stats().get("publishes", 0))
		sky.set_date(int(parts[0]), int(parts[1]), int(parts[2]))
		main._sky.apply_now()
		var st: Dictionary = await _wait_fields(view, published)
		print("RG_FIELD_SHOTS date=%s stats=%s" % [date, str(st)])
		for spec in views_text.split(","):
			var f := spec.split(":")
			var origin: Vector3 = sim.get_render_origin_session()
			var eye_xy := Vector2(car.x + float(f[1]), car.y + float(f[2]))
			var look_xy := eye_xy + Vector2(float(f[4]), float(f[5]))
			var g_eye := _ground(sim, eye_xy, origin)
			var g_look := _ground(sim, look_xy, origin)
			if is_nan(g_eye):
				g_eye = car.z
			if is_nan(g_look):
				g_look = g_eye
			var eye := Vector3(eye_xy.x, eye_xy.y, g_eye + float(f[3]))
			var target := Vector3(look_xy.x, look_xy.y, g_look)
			camera.position = _godot(eye, origin)
			camera.look_at(_godot(target, origin), Vector3.UP)
			view.update_focus(eye_xy.x, eye_xy.y)
			await _wait_frames(4)
			while not view.is_stream_idle() or bool(view.get_field_stats().get("sweeping", false)):
				await process_frame
			await _wait_frames(2)
			await RenderingServer.frame_post_draw
			var path := directory.path_join("%s_%s.png" % [date, f[0]])
			var result := root.get_texture().get_image().save_png(path)
			print("RG_FIELD_SHOTS file=%s eye=%s target=%s result=%d" % [path, str(eye), str(target), result])
	print("RG_FIELD_SHOTS done stats=%s" % str(view.get_field_stats()))
	quit(0)
