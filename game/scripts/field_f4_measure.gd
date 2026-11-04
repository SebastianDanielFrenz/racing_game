extends SceneTree
# Fields plan F4 measurements (docs/fields_plan.md, merge gate of the low tier): the low field tier on the real world, off screen.
#   RG_WORLD_CONFIG=data/world/world_config_rhein_main_hessen_fields.json RG_G2M_CACHE=... RG_G2M_HOME=...
#   godot --path game --resolution 2560x1440 --position 30000,30000 --script res://scripts/field_f4_measure.gd -- --drive
# RG_F4_MODES is a comma list of
#   census  the edge census and the near/far agreement on the live geometry at a few sites, the page install costs and the
#           raster stats of the low tier (RG_F4_CENSUS_SAMPLES points per level, default 20000)
#   shots   the date 2026-06-21 at 13:30 in the tier "low" and in the tier "colour", views high / low / edge_near / edge_far
#           (the two edge views stand outside the longest field edge near the car and look into the field), into
#           out/field_shots/f4_<width>x<height>/<tier>_<view>.png (RG_F4_OUT overrides the folder)
#   gpu     the GPU time of the root viewport with the low tier on and off (the shader global field_region_on, nothing else
#           changes), alternating blocks of RG_F4_FRAMES frames (default 40) three times per state, over the same views
# Every line it prints starts with RG_F4.
const DATE := [2026, 6, 21]
const VIEWS := {"high": [0.0, 0.0, 160.0, 900.0, 600.0], "low": [0.0, 0.0, 35.0, 260.0, 170.0]}
var main: Node
var camera: Camera3D
var view: Node
var sim: Node
var sky: Variant
var car: Vector3

func _initialize() -> void:
	_run.call_deferred()

func _godot(p: Vector3, origin: Vector3) -> Vector3:
	var d := p - origin
	return Vector3(-d.y, d.z, -d.x)

func _ground(p: Vector2, origin: Vector3) -> float:
	var h: Variant = sim.get_camera_ground_height(_godot(Vector3(p.x, p.y, 0.0), origin))
	if h == null:
		return NAN
	return float(h) + origin.z

func _wait_frames(n: int) -> void:
	for i in range(n):
		await process_frame

# Everything the screen shows is current: the terrain stream idle, the field colours swept, the low tier's pages and table
# layers built and installed (when it is on) and the soil array handed over.
func _settle(need_raster: bool) -> Dictionary:
	var began := Time.get_ticks_msec()
	var st: Dictionary = {}
	while Time.get_ticks_msec() - began < 120000:
		await process_frame
		st = view.get_field_stats()
		var board := int(st.get("board_version", 0))
		if int(st.get("tiles_resident", 0)) >= int(st.get("tiles_wanted", 1)) and not bool(st.get("sweeping", true)) \
				and int(st.get("swept_version", -1)) == board and view.is_stream_idle() \
				and (not need_raster or (view.is_field_raster_settled() and not bool(main._field_soil_pending))):
			await _wait_frames(3)
			return view.get_field_stats()
	push_warning("RG_F4 did not settle in 120 s (stream idle %s, uploaded %s, raster settled %s): %s" % [str(view.is_stream_idle()), str(view.is_fully_uploaded()), str(view.is_field_raster_settled()), str(st)])
	return st

func _set_detail(detail: String) -> void:
	main.get_shell().set_setting("graphics.field_detail", detail)
	main._apply_field_detail() # the shell UI applies a changed setting; here the script is the UI
	await _wait_frames(2)

func _place(eye_xy: Vector2, look_xy: Vector2, height: float) -> void:
	var origin: Vector3 = sim.get_render_origin_session()
	var g_eye := _ground(eye_xy, origin)
	var g_look := _ground(look_xy, origin)
	if is_nan(g_eye):
		g_eye = car.z
	if is_nan(g_look):
		g_look = g_eye
	var eye := Vector3(eye_xy.x, eye_xy.y, g_eye + height)
	var target := Vector3(look_xy.x, look_xy.y, g_look)
	camera.position = _godot(eye, origin)
	camera.look_at(_godot(target, origin), Vector3.UP)
	view.update_focus(eye_xy.x, eye_xy.y)

# name -> [eye_xy, look_xy, height]
func _views() -> Dictionary:
	var out := {}
	for name in VIEWS:
		var f: Array = VIEWS[name]
		var eye := Vector2(car.x + f[0], car.y + f[1])
		out[name] = [eye, eye + Vector2(f[3], f[4]), f[2]]
	var edges: Array = view.get_field_edge_views(6, 80.0, 2000.0, 150.0)
	if edges.size() > 0:
		var e: Dictionary = edges[0]
		var mid := Vector2(float(e["x"]), float(e["y"]))
		var inward := Vector2(float(e["in_x"]), float(e["in_y"]))
		print("RG_F4 edge id=%d mid=%s in=%s length=%.0f m (of %d candidates)" % [int(e["id"]), str(mid), str(inward), float(e["length"]), edges.size()])
		out["edge_near"] = [mid - inward * 8.0, mid + inward * 260.0, 3.0] # at the edge, eye height of a car
		out["edge_far"] = [mid - inward * 60.0, mid + inward * 400.0, 28.0] # the edge in the foreground, the fields beyond
	else:
		push_warning("RG_F4 no long field edge near the car")
	return out

func _shots(size: Vector2i) -> void:
	var default_dir := ProjectSettings.globalize_path("res://../out/field_shots").path_join("f4_%dx%d" % [size.x, size.y])
	var directory := OS.get_environment("RG_F4_OUT") if OS.get_environment("RG_F4_OUT") != "" else default_dir
	DirAccess.make_dir_recursive_absolute(directory)
	_place(Vector2(car.x, car.y), Vector2(car.x + 100.0, car.y), 60.0)
	await _wait_frames(4)
	await _settle(false)
	var views := _views() # one set of views for both tiers
	for tier in ["low", "colour"]:
		await _set_detail(tier)
		for name in views:
			var v: Array = views[name]
			_place(v[0], v[1], v[2])
			await _wait_frames(4)
			var st := await _settle(tier == "low")
			await _wait_frames(2)
			await RenderingServer.frame_post_draw
			var path := directory.path_join("%s_%s.png" % [tier, name])
			var result := root.get_texture().get_image().save_png(path)
			print("RG_F4 shot=%s result=%d raster_settled=%s" % [path, result, str(st.get("raster_settled", "?"))])

func _census() -> void:
	await _set_detail("low")
	var samples := int(OS.get_environment("RG_F4_CENSUS_SAMPLES")) if OS.get_environment("RG_F4_CENSUS_SAMPLES") != "" else 20000
	var sites := [Vector2(0, 0), Vector2(1500, 0), Vector2(-1500, 800), Vector2(300, -1800)]
	for i in range(sites.size()):
		var at: Vector2 = Vector2(car.x, car.y) + sites[i]
		_place(at, at + Vector2(100, 0), 60.0)
		await _wait_frames(4)
		await _settle(true)
		var c: Dictionary = view.get_field_raster_census(samples, 11 + i)
		print("RG_F4 census site=%d at=%s %s" % [i, str(at), str(c)])
		if i < 2:
			print("RG_F4 census6 site=%d corner_texels=6 %s" % [i, str(view.get_field_raster_census(samples, 11 + i, 6.0))])
	print("RG_F4 raster stats %s" % str(view.get_field_stats()))

func _gpu_ms(vp: RID, frames: int) -> float:
	var sum := 0.0
	for i in range(frames):
		await process_frame
		sum += RenderingServer.viewport_get_measured_render_time_gpu(vp)
	return sum / float(frames)

func _gpu(window_size: Vector2i) -> void:
	var size := window_size
	DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
	Engine.max_fps = 0
	await _set_detail("low")
	# The window cannot be larger than the screen: RG_F4_SCALE renders the 3D scene at that multiple of the window (the same pixel
	# work as a larger window; only the final blit differs), so 1920x1080 and 3840x2160 are reached by their height.
	var scale := float(OS.get_environment("RG_F4_SCALE")) if OS.get_environment("RG_F4_SCALE") != "" else 1.0
	root.scaling_3d_mode = Viewport.SCALING_3D_MODE_BILINEAR
	root.scaling_3d_scale = scale
	size = Vector2i(int(round(size.x * scale)), int(round(size.y * scale)))
	var frames := int(OS.get_environment("RG_F4_FRAMES")) if OS.get_environment("RG_F4_FRAMES") != "" else 40
	var vp := root.get_viewport_rid()
	RenderingServer.viewport_set_measure_render_time(vp, true)
	var views := _views()
	for name in views:
		var v: Array = views[name]
		_place(v[0], v[1], v[2])
		await _wait_frames(4)
		await _settle(true)
		var on_ms := 0.0
		var off_ms := 0.0
		var reps := 3
		for r in range(reps):
			for state in [1, 0]:
				RenderingServer.global_shader_parameter_set("field_region_on", state)
				await _wait_frames(12)
				var ms := await _gpu_ms(vp, frames)
				if state == 1:
					on_ms += ms
				else:
					off_ms += ms
		RenderingServer.global_shader_parameter_set("field_region_on", 1)
		on_ms /= float(reps)
		off_ms /= float(reps)
		print("RG_F4 gpu res=%dx%d view=%s low_on_ms=%.3f low_off_ms=%.3f delta_ms=%.3f frames=%d" % [size.x, size.y, name, on_ms, off_ms, on_ms - off_ms, frames * reps])

func _run() -> void:
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while main.world_state != "running":
		if main.world_state == "failed" or Time.get_ticks_msec() - began > 900000:
			push_error("RG_F4 world startup failed")
			quit(1)
			return
		await process_frame
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 1.0, "steer": 0.0}
	# A harness never owns the mouse: world input off (no capture on a stray click), the cursor free.
	main._input_map.set_world_input_active(false)
	Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
	main.get_director().set_process(false)
	view = main.get_world_view()
	sim = main.get_simulation()
	if not bool(view.get_field_stats().get("enabled", false)):
		push_error("RG_F4 the field layer is off (RG_WORLD_CONFIG must be the _fields config)")
		quit(1)
		return
	camera = Camera3D.new()
	camera.fov = 60
	camera.near = 0.5
	camera.far = 25000
	main.add_child(camera)
	camera.current = true
	main._set_world_ui_visible(false)
	for child in main.find_children("*", "CanvasLayer", true, false):
		child.visible = false
	sky = main._sky.sky
	sky.set_rate(0.0)
	sky.set_local_time_h(13.5)
	sky.set_date(DATE[0], DATE[1], DATE[2])
	main._sky.apply_now()
	car = main.chassis_session_position()
	var size := DisplayServer.window_get_size()
	print("RG_F4 start size=%s modes=%s" % [str(size), OS.get_environment("RG_F4_MODES")])
	await _settle(false)
	var modes := (OS.get_environment("RG_F4_MODES") if OS.get_environment("RG_F4_MODES") != "" else "census,shots").split(",")
	for m in modes:
		match m:
			"census":
				await _census()
			"shots":
				await _shots(size)
			"gpu":
				await _gpu(size)
	print("RG_F4 done")
	quit(0)
