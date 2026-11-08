extends SceneTree
# Fields plan F6 check (docs/fields_plan.md 2.7): the map's field layer on the real world, headless (no window, no mouse).
#   RG_WORLD_CONFIG=data/world/world_config_rhein_main_hessen_fields.json RG_G2M_CACHE=... RG_G2M_HOME=...
#   godot --headless --path game --script res://scripts/field_f6_measure.gd -- --drive
# Starts the world, lets the field streamer and the HUD's map view run, then reads the minimap's field tiles and writes
# the stitched tiles to out/field_shots/f6_map.png (RG_F6_OUT overrides the folder). Every line it prints starts with RG_F6.
var main: Node

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while main.world_state != "running":
		if main.world_state == "failed" or Time.get_ticks_msec() - began > 900000:
			push_error("RG_F6 world startup failed")
			quit(1)
			return
		await process_frame
	main.scripted_controls = {"throttle": 0.0, "brake": 1.0, "handbrake": 1.0, "steer": 0.0}
	main.get_director().set_process(false)
	var view: Node = main.get_world_view()
	if not bool(view.get_field_stats().get("enabled", false)):
		push_error("RG_F6 the field layer is off (RG_WORLD_CONFIG must be the _fields config)")
		quit(1)
		return
	var hud: Node = main._navigation
	var minimap: Control = hud._minimap
	minimap.radius_m = float(OS.get_environment("RG_F6_RADIUS") if OS.get_environment("RG_F6_RADIUS") != "" else 3000)
	var tiles: Dictionary = {}
	began = Time.get_ticks_msec()
	var last_change := began
	var last_count := -1
	while Time.get_ticks_msec() - began < 240000:
		await process_frame
		tiles = minimap._field_tiles
		if tiles.size() != last_count:
			last_count = tiles.size()
			last_change = Time.get_ticks_msec()
		# done: tiles present and the set unchanged for 10 s of frames
		if tiles.size() > 0 and Time.get_ticks_msec() - last_change > 10000:
			break
	print("RG_F6 tiles=%d stats=%s" % [tiles.size(), str(view.get_field_stats())])
	var covered := 0
	var total := 0
	var min_x := INF
	var min_y := INF
	var max_x := -INF
	var max_y := -INF
	for t: Dictionary in tiles.values():
		min_x = minf(min_x, t.x)
		min_y = minf(min_y, t.y)
		max_x = maxf(max_x, t.x)
		max_y = maxf(max_y, t.y)
	if tiles.is_empty():
		print("RG_F6 FAIL no field tile reached the minimap")
		quit(1)
		return
	var per := 256
	var cols := int((max_x - min_x) / 1024.0) + 1
	var rows := int((max_y - min_y) / 1024.0) + 1
	var sheet := Image.create(cols * per, rows * per, false, Image.FORMAT_RGBA8)
	sheet.fill(Color(0.12, 0.13, 0.15, 1.0))
	for t: Dictionary in tiles.values():
		var image: Image = t.tex.get_image()
		if image.has_mipmaps():
			image.clear_mipmaps()
		image.convert(Image.FORMAT_RGBA8)
		var col := int((t.x - min_x) / 1024.0)
		var row := rows - 1 - int((t.y - min_y) / 1024.0) # north up
		sheet.blend_rect(image, Rect2i(0, 0, image.get_width(), image.get_height()), Vector2i(col * per, row * per))
		for y in image.get_height():
			for x in image.get_width():
				total += 1
				if image.get_pixel(x, y).a > 0.5:
					covered += 1
	var dir := OS.get_environment("RG_F6_OUT") if OS.get_environment("RG_F6_OUT") != "" else ProjectSettings.globalize_path("res://../out/field_shots")
	DirAccess.make_dir_recursive_absolute(dir)
	sheet.save_png(dir.path_join("f6_map.png"))
	print("RG_F6 tiles=%d grid=%dx%d field_texels=%d of %d (%.1f %%) png=%s" % [tiles.size(), cols, rows, covered, total, 100.0 * covered / maxi(total, 1), dir.path_join("f6_map.png")])
	print("RG_F6 done")
	quit(0)
