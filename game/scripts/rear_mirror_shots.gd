extends SceneTree
# game/scripts/rear_mirror_shots.gd - cockpit screenshots of the live rear-view mirror, plus its cost:
#   godot --path game --script res://scripts/rear_mirror_shots.gd -- [--flat] --vehicle car_hyper --mirror-out DIR [--markers] [--drive-s 4]
# --markers puts a red box behind-left and a blue box behind-right of the car (the left/right check).
# Prints RG_MIRROR_SHOT lines: mirror found/size, frame time with the mirror on/off, the mirror viewport's own cost.
var main: Node
var _markers: Array = []

func _initialize() -> void:
	_run.call_deferred()

func _arg(name: String, fallback: String = "") -> String:
	var a := OS.get_cmdline_user_args()
	var i := a.find(name)
	return a[i + 1] if i >= 0 and i + 1 < a.size() else fallback

func _frames(n: int) -> void:
	for i in range(n):
		await process_frame

func _avg_frame_ms(n: int) -> float:
	var t0 := Time.get_ticks_usec()
	await _frames(n)
	return float(Time.get_ticks_usec() - t0) / 1000.0 / float(n)

func _save(path: String) -> void:
	root.get_viewport().get_texture().get_image().save_png(path)

func _place_markers(model: Node3D) -> void:
	if true:
		var rear := -(model.global_transform.basis * Vector3(0, 0, 1)).normalized()
		var left := (model.global_transform.basis * Vector3(1, 0, 0)).normalized()
		var base := model.global_position
		for spec in [[left * 2.5, Color(1, 0, 0)], [-left * 2.5, Color(0, 0.3, 1)]]:
			var box := MeshInstance3D.new()
			var bm := BoxMesh.new()
			bm.size = Vector3(2.0, 6.0, 2.0)
			box.mesh = bm
			var mat := StandardMaterial3D.new()
			mat.albedo_color = spec[1]
			mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
			box.material_override = mat
			main.add_child(box)
			box.global_position = base + rear * 40.0 + spec[0] * 1.6 + Vector3(0, 3.0, 0)
			_markers.append(box)

func _run() -> void:
	var out := _arg("--mirror-out")
	DirAccess.make_dir_recursive_absolute(out)
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	var visuals: Node = null
	while true:
		await process_frame
		if Time.get_ticks_msec() - began > 240000:
			push_error("RG_MIRROR_SHOT timeout")
			quit(1)
			return
		if main.get("world_state") != "running":
			continue
		visuals = main.get_body_visuals()
		if visuals != null and visuals.vehicle_model_ok():
			break
	var model: Node3D = visuals.get("_vehicle_visual").get("_model_root")
	var mirror: Node = model.get_node_or_null("RearMirror")
	print("RG_MIRROR_SHOT mirror_node=%s" % (mirror != null))
	if mirror == null:
		quit(2)
		return
	print("RG_MIRROR_SHOT glass_size=%s viewport=%s" % [mirror.glass_size(), mirror.viewport().size])
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 1.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0, "starter": 0.0}
	main.set_drive_view("cockpit")
	await _frames(90)
	if "--markers" in OS.get_cmdline_user_args():
		_place_markers(model)
		await _frames(10)
	var rid: RID = mirror.viewport().get_viewport_rid()
	RenderingServer.viewport_set_measure_render_time(rid, true)
	await _frames(30)
	var on_ms := await _avg_frame_ms(120)
	print("RG_MIRROR_SHOT active=%s renders=%d gpu_ms=%.3f cpu_ms=%.3f" % [mirror.is_active(), mirror.render_count,
		RenderingServer.viewport_get_measured_render_time_gpu(rid), RenderingServer.viewport_get_measured_render_time_cpu(rid)])
	var mc: Camera3D = mirror.get("_camera")
	var rear_dbg := -(model.global_transform.basis * Vector3(0, 0, 1)).normalized()
	print("RG_MIRROR_SHOT cam_pos=%s cam_fwd=%s car_rear=%s car_pos=%s near=%.3f size=%.4f off=%s" % [mc.global_position, -mc.global_transform.basis.z, rear_dbg, model.global_position, mc.near, mc.size, mc.frustum_offset])
	for bx in _markers:
		print("RG_MIRROR_SHOT marker pos=%s in_mirror_frustum=%s local=%s" % [bx.global_position, mc.is_position_in_frustum(bx.global_position), mc.global_transform.affine_inverse() * bx.global_position])
	_save(out.path_join("cockpit_still.png"))
	mirror.viewport().get_texture().get_image().save_png(out.path_join("mirror_texture_still.png"))
	mirror.set("enabled", false)
	await _frames(10)
	var off_ms := await _avg_frame_ms(120)
	print("RG_MIRROR_SHOT frame_ms_on=%.3f frame_ms_off=%.3f active_when_disabled=%s" % [on_ms, off_ms, mirror.is_active()])
	mirror.set("enabled", true)
	main.set_drive_view("chase")
	await _frames(20)
	print("RG_MIRROR_SHOT active_in_chase_view=%s" % mirror.is_active())
	main.set_drive_view("cockpit")
	await _frames(20)
	print("RG_MIRROR_SHOT active_in_cockpit_view=%s" % mirror.is_active())
	var drive_s := float(_arg("--drive-s", "0"))
	if drive_s > 0.0:
		main.scripted_controls = {"throttle": 0.8, "brake": 0.0, "handbrake": 0.0, "steer": 0.0, "clutch": 0.0, "ignition": 1.0, "starter": 0.0}
		await create_timer(drive_s).timeout
		_save(out.path_join("cockpit_driving.png"))
		mirror.viewport().get_texture().get_image().save_png(out.path_join("mirror_texture_driving.png"))
	quit(0)
