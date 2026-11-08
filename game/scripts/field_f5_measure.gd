extends SceneTree
# Fields plan F5 measurements (docs/fields_plan.md, merge gate of the medium, high and billboard tiers): the crop tiers on the real
# world, off screen.
#   RG_WORLD_CONFIG=data/world/world_config_rhein_main_hessen_fields.json RG_G2M_CACHE=... RG_G2M_HOME=...
#   godot --path game --resolution 1280x720 --position 30000,30000 --script res://scripts/field_f5_measure.gd -- --drive
# RG_F5_MODES is a comma list of
#   shots   2026-06-21 13:30 in the tiers billboard, medium and high, views seat / edge / low / drone, into
#           out/field_shots/f5_<width>x<height>/<tier>_<view>.png (RG_F5_OUT overrides the folder); tools/cropgen/contact_sheet.py
#           lays them out
#   checks  the farm's picture checks that need no pages (docs/farm/rendering.md stage 6), on the tier "high":
#             stands_on_ground  from low beside a field edge the plants' feet reach the ground line; control: tufts lifted 0.3 m
#             brown_at_feet     a young crop (2026-03-10, the first edge whose field shows a stand) from the seat: green's share 3 to 8 m
#                               out under that of 80 to 120 m out; control: billboards hidden and the lid's view path gain at 0 take the
#                               far green away
#             lid_on_terrain    the worst patch plane misfit against the config's max_patch_fit_m
#           (weedy needs a weedy field and racing_game's rows carry no weeds; the rest need pages)
#   band    the handover band (plan 2.6) in each tier with billboards and tufts: the camera walks slowly into a field at the
#           seat's height (BAND_FRAMES steps of BAND_STEP_M), the tuft wind held still so the only motion is the camera's. Each step
#           is rendered twice: as is, and with the band's distances read from the last step's eye (global field_band_eye), so the
#           pair differs by that step's swaps alone. tools/cropgen/band_metric.py bins every pixel by the band's distance on a plane
#           at the stand's height (fitted per walk), warps the last frame onto the current one through it (t: the change per bin
#           beyond the motion) and compares the band with the strips of BAND_STRIP_M beside it (nearer: tufts only, farther: clumps):
#             band_temporal  the band's peak of t over the motion-only change of the per-plant walk (bin by bin, 3-bin means) against
#                            the same ratio in the strips, at most BAND_TEMPORAL_MAX (band_metric.py's header: why the baseline)
#             no_lid_pop     the farm's bound 0.04 on the worst step of a centre box's mean RGB, here from one frame to the next
#                            (the farm's metre-apart samples read the near plants passing the box: up to 0.025 luma at 8 cm steps)
#           The swap-only change is printed, not checked (it overlaps between fields). Controls run in the same pass, scored
#           against the per-plant walk's baseline, and must FAIL band_temporal: the hard switch at the band's centre
#           (field_band_mode 1, all swaps in one bin) and the screen-fixed dither (field_band_mode 2, a pattern crawling over the
#           moving plants).
#   gpu     GPU time of the root viewport in each tier, all on against tufts off / lid off / billboards off / all off, alternating
#           blocks of RG_F5_FRAMES frames (default 40) three times per state, vsync off, against the ceilings
# Every line it prints starts with RG_F5; checks print "RG_F5 check <name> <ok|FAIL> <detail>"; the exit code is the number of FAILs.
const DATE := [2026, 6, 21]
const YOUNG_DATE := [2026, 3, 10]  # winter cereals tillering (BBCH ~22, cover ~0.4), the farm's young wheat
const TIERS := ["billboard", "medium", "high"]
# [AS] bounds, set from the measured clean runs and both sabotages (see the plan's "As built in F5").
const BROWN_MARGIN := 0.012
const BROWN_CONTROL := 0.005
const BROWN_STAND := 0.02     # far out, the crop must move green's share by this much to count as a stand
# Band temporal, 1280x720, 2026-11-04, medium / high: per plant 1.029 / 1.009, hard switch 1.328 / 1.202, screen dither 2.375 / 1.858
# (fields 16276907556875 / 16276907556873). Against the strips' raw change instead of the per-bin motion baseline the clean walk read
# 1.0-2.0 depending on the field, so no single bound held.
const BAND_TEMPORAL_MAX := 1.10
const BAND_STEP_M := 0.08
const BAND_FRAMES := 90
const BAND_STRIP_M := 8.0
const BAND_BIN_MAX := 120
# rendering.md section 11, desktop [P]; the billboard ceiling is new in F5 [AS].
const CEILING_TUFTS_MS := 1.1
const CEILING_LID_MS := 0.4
const CEILING_BILLBOARDS_MS := 0.4
const CEILING_TOTAL_MS := 2.0

var main: Node
var camera: Camera3D
var view: Node
var sim: Node
var sky: Variant
var car: Vector3
var fails := 0

func _initialize() -> void:
	_run.call_deferred()

func _check(name: String, ok: bool, detail := "") -> void:
	if not ok:
		fails += 1
	print("RG_F5 check %s %s %s" % [name, "ok" if ok else "FAIL", detail])

func _crops() -> Object:
	return main.get_field_crop_view()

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

func _image() -> Image:
	await RenderingServer.frame_post_draw
	return root.get_texture().get_image()

# Everything the screen shows is current: the terrain stream idle, the field colours swept, the raster settled, the crop art loaded
# and every patch placed.
func _settle() -> void:
	var began := Time.get_ticks_msec()
	while Time.get_ticks_msec() - began < 120000:
		await process_frame
		var st: Dictionary = view.get_field_stats()
		if int(st.get("tiles_resident", 0)) >= int(st.get("tiles_wanted", 1)) and not bool(st.get("sweeping", true)) \
				and view.is_stream_idle() and view.is_field_raster_settled() and not bool(main._field_soil_pending) \
				and (_crops() == null or bool(_crops().is_ready())):
			if _crops() != null:
				_crops().flush()
			await _wait_frames(3)
			return
	push_warning("RG_F5 did not settle in 120 s")

func _set_detail(detail: String) -> void:
	main.get_shell().set_setting("graphics.field_detail", detail)
	main._apply_field_detail() # the shell UI applies a changed setting; here the script is the UI
	await _wait_frames(2)

func _set_date(d: Array) -> void:
	sky.set_date(d[0], d[1], d[2])
	main._sky.apply_now()
	main._sync_field_date()
	await _wait_frames(2)

# eye: session xy; look: session xy the camera looks at, on the ground; height over the ground under the eye. Returns the eye's
# ground height.
func _place(eye_xy: Vector2, look_xy: Vector2, height: float, look_height := 0.0) -> float:
	var origin: Vector3 = sim.get_render_origin_session()
	var g_eye := _ground(eye_xy, origin)
	var g_look := _ground(look_xy, origin)
	if is_nan(g_eye):
		g_eye = car.z
	if is_nan(g_look):
		g_look = g_eye
	var eye := Vector3(eye_xy.x, eye_xy.y, g_eye + height)
	camera.position = _godot(eye, origin)
	camera.look_at(_godot(Vector3(look_xy.x, look_xy.y, g_look + look_height), origin), Vector3.UP)
	view.update_focus(eye_xy.x, eye_xy.y)
	return g_eye

# The longest field edges near the car (session metres, inward direction).
func _edges() -> Array:
	return view.get_field_edge_views(8, 40.0, 2000.0, 150.0)

# name -> [eye_xy, look_xy, height, look_height]
func _views(edge: Dictionary) -> Dictionary:
	var mid := Vector2(float(edge["x"]), float(edge["y"]))
	var inward := Vector2(float(edge["in_x"]), float(edge["in_y"]))
	var along := Vector2(-inward.y, inward.x)
	return {
		"seat": [mid + inward * 4.0, mid + inward * 60.0, 1.3, 0.0],
		"edge": [mid - inward * 6.0 + along * 10.0, mid + inward * 40.0 - along * 10.0, 1.6, 0.0],
		"low": [mid - inward * 30.0, mid + inward * 150.0, 8.0, 0.0],
		"drone": [mid - inward * 80.0, mid + inward * 250.0, 45.0, 0.0],
	}

func _shots(size: Vector2i) -> void:
	var default_dir := ProjectSettings.globalize_path("res://../out/field_shots").path_join("f5_%dx%d" % [size.x, size.y])
	var directory := OS.get_environment("RG_F5_OUT") if OS.get_environment("RG_F5_OUT") != "" else default_dir
	DirAccess.make_dir_recursive_absolute(directory)
	var edges := _edges()
	if edges.is_empty():
		_check("shots_edge", false, "no long field edge near the car")
		return
	var views := _views(edges[0])
	for tier in TIERS:
		await _set_detail(tier)
		for name in views:
			var v: Array = views[name]
			_place(v[0], v[1], v[2], v[3])
			await _wait_frames(4)
			await _settle()
			await _wait_frames(2)
			var img := await _image()
			var path := directory.path_join("%s_%s.png" % [tier, name])
			print("RG_F5 shot=%s result=%d stats=%s" % [path, img.save_png(path), str(_crops().stats())])

# ---- the band

# The walk: the camera steps BAND_STEP_M a frame along its own horizontal view (the basis held, so the frames differ by a pure
# translation) and the frames go as luminance to <dir>/frames.bin with walk.json beside them; tools/cropgen/band_metric.py reads
# them (warp, bins, scores; its header says how). Returns its scores plus pop, the worst frame-to-frame step of a centre box's mean colour.
func _walk(edge: Dictionary, mode: int, directory: String, base: Dictionary = {}) -> Dictionary:
	var mid := Vector2(float(edge["x"]), float(edge["y"]))
	var inward := Vector2(float(edge["in_x"]), float(edge["in_y"]))
	var height := 1.6
	RenderingServer.global_shader_parameter_set("field_band_mode", mode)
	var start := mid + inward * 3.0
	_place(start, start + inward * 200.0, height, height - 1.0)
	var p0 := camera.position
	var forward := Vector3(-inward.y, 0.0, -inward.x)   # _godot of the session direction
	await _wait_frames(4)
	await _settle()
	var full := await _image()
	var w := full.get_width()
	var h := full.get_height()
	# The bare picture: every crop part hidden (the metric's cover).
	var crops := _crops()
	crops.set_tufts_visible(false)
	crops.set_lid_visible(false)
	crops.set_billboards_visible(false)
	await _wait_frames(3)
	var bare := await _image()
	crops.set_tufts_visible(true)
	crops.set_lid_visible(true)
	crops.set_billboards_visible(true)
	await _wait_frames(3)
	DirAccess.make_dir_recursive_absolute(directory)
	bare.convert(Image.FORMAT_L8)
	var fb := FileAccess.open(directory.path_join("bare.bin"), FileAccess.WRITE)
	fb.store_buffer(bare.get_data())
	fb.close()
	var ff := FileAccess.open(directory.path_join("frames.bin"), FileAccess.WRITE)
	var fs := FileAccess.open(directory.path_join("swaps.bin"), FileAccess.WRITE)
	var pop := 0.0
	var last_box := Vector3(-1.0, 0.0, 0.0)
	for k in range(BAND_FRAMES + 1):
		var walked := BAND_STEP_M * float(k)
		camera.position = p0 + forward * walked
		var eye := start + inward * walked
		view.update_focus(eye.x, eye.y)
		# Every patch the new eye wants is placed before either render, so the frame and its swapped twin show the same patches.
		await process_frame
		crops.flush()
		var img := await _image()
		img.convert(Image.FORMAT_RGBA8)
		# The centre box's mean every frame: a pop is one frame's jump; over a metre the near plants passing the box move it as much.
		var data := img.get_data()
		var box := Vector3.ZERO
		var n := 0
		for y in range(h * 13 / 20, h * 15 / 20):
			for x in range(w * 2 / 5, w * 3 / 5):
				var i := (y * w + x) * 4
				box += Vector3(data[i], data[i + 1], data[i + 2]) / 255.0
				n += 1
		box /= float(maxi(n, 1))
		if last_box.x >= 0.0:
			pop = maxf(pop, (box - last_box).length())
		last_box = box
		img.convert(Image.FORMAT_L8)
		ff.store_buffer(img.get_data())
		if k > 0:
			# The same camera with the band read from the last frame's eye: the difference to this frame is the step's swaps.
			var last := p0 + forward * (walked - BAND_STEP_M)
			RenderingServer.global_shader_parameter_set("field_band_eye", Vector4(last.x, last.y, last.z, 1.0))
			var swapped := await _image()
			RenderingServer.global_shader_parameter_set("field_band_eye", Vector4.ZERO)
			swapped.convert(Image.FORMAT_L8)
			fs.store_buffer(swapped.get_data())
	ff.close()
	fs.close()
	RenderingServer.global_shader_parameter_set("field_band_mode", 0)
	var st: Dictionary = crops.stats()
	var b := camera.global_transform.basis
	var meta := {
		"width": w, "height": h, "frames": BAND_FRAMES + 1, "fov_v_deg": camera.fov,
		"basis": [[b.x.x, b.x.y, b.x.z], [b.y.x, b.y.y, b.y.z], [b.z.x, b.z.y, b.z.z]],
		"height_m": height, "forward": [forward.x, forward.y, forward.z], "step_m": BAND_STEP_M,
		"band": [float(st["band_start_m"]), float(st["band_end_m"])], "strip_m": BAND_STRIP_M, "far_gap_m": _band_far_gap(float(st["band_end_m"])), "bin_m": 1.0, "max_m": BAND_BIN_MAX,
		"frames_file": "frames.bin", "bare_file": "bare.bin", "swaps_file": "swaps.bin",
	}
	var meta_path := directory.path_join("walk.json")
	var fm := FileAccess.open(meta_path, FileAccess.WRITE)
	fm.store_string(JSON.stringify(meta))
	fm.close()
	var out: Array = []
	var script := ProjectSettings.globalize_path("res://../tools/cropgen/band_metric.py")
	# A control is scored against the per-plant walk's motion and plane (base), so the bins and the baseline are the same.
	var args := ["-I", script, meta_path]
	if not base.is_empty():
		args.append_array([str(base["plane_m"]), str(base["meta_path"])])
	var code := OS.execute("python", args, out, true)
	var text := "".join(out).strip_edges()
	var parsed: Variant = JSON.parse_string(text.get_slice("
", text.get_slice_count("
") - 1)) if code == 0 else null
	if not (parsed is Dictionary):
		push_error("RG_F5 band_metric.py failed (%d): %s" % [code, text])
		return {"temporal": INF, "swap": INF, "pop": INF, "cover_min": 0.0, "profile": []}
	var r: Dictionary = parsed
	r["pop"] = pop
	r["meta_path"] = meta_path
	return r

# A band that ends within 20 m of the eye: its clumps stand tall against the camera and hide ground out to 3 times their distance, so
# the far strip starts 2 x the band's end beyond it (band_metric.py, far_gap_m). Farther bands read their strips as before.
func _band_far_gap(band_end_m: float) -> float:
	return 2.0 * band_end_m if band_end_m < 20.0 else 0.0

# Whether a tier carries the lid (crops.tiers in data/world/field_render.json): the lid-pop check is about it.
func _tier_has_lid(tier: String) -> bool:
	var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/world/field_render.json")))
	for t: Dictionary in parsed["crops"]["tiers"]:
		if t["id"] == tier:
			return bool(t["lid"])
	return false

func _band() -> void:
	await _set_date(DATE)
	var root_dir := ProjectSettings.globalize_path("res://../out/field_band")
	for tier in (OS.get_environment("RG_F5_TIERS").split(",") if OS.get_environment("RG_F5_TIERS") != "" else ["billboard", "medium", "high"]):
		await _set_detail(tier)
		# Still air: opening a tier sets the look globals, the wind among them; the next tier opened sets it back.
		RenderingServer.global_shader_parameter_set("field_tuft_wind", Vector3.ZERO)
		var st: Dictionary = _crops().stats()
		var start := float(st["band_start_m"])
		var end := float(st["band_end_m"])
		# A field deep enough for the walk: the crop must cover every bin from the near strip to the far strip.
		var chosen: Dictionary = {}
		var s0: Dictionary = {}
		for edge in _edges():
			var r: Dictionary = await _walk(edge, 0, root_dir.path_join("%s_per_plant" % tier))
			print("RG_F5 band tier=%s edge=%d cover_min=%.2f" % [tier, int(edge["id"]), float(r["cover_min"])])
			if float(r["cover_min"]) >= 0.5:
				chosen = edge
				s0 = r
				break
		if chosen.is_empty():
			_check("band_field_%s" % tier, false, "no field near the car covers %.0f to %.0f m from its edge" % [start - BAND_STRIP_M, end + _band_far_gap(end) + BAND_STRIP_M])
			continue
		var s1 := await _walk(chosen, 1, root_dir.path_join("%s_hard_switch" % tier), s0)
		var s2 := await _walk(chosen, 2, root_dir.path_join("%s_screen_dither" % tier), s0)
		print("RG_F5 band tier=%s band=[%.0f, %.0f] profile per_plant (d, px, t, s, grain, cover, base) %s" % [tier, start, end, str(s0["profile"])])
		print("RG_F5 band tier=%s band=[%.0f, %.0f] profile hard_switch %s" % [tier, start, end, str(s1["profile"])])
		for pair in [["per_plant", s0], ["hard_switch", s1], ["screen_dither", s2]]:
			var sc: Dictionary = pair[1]
			print("RG_F5 band tier=%s mode=%s plane=%.1f temporal=%.3f (band r %.3f, strips r %.3f) swap=%.3f pop=%.4f" % [tier, pair[0],
					sc.get("plane_m", 0.0), sc["temporal"], sc.get("band_r", 0.0), sc.get("strips_r", 0.0), sc["swap"], sc["pop"]])
		_check("band_temporal_%s" % tier, float(s0["temporal"]) <= BAND_TEMPORAL_MAX, "%.3f (bound %.2f)" % [s0["temporal"], BAND_TEMPORAL_MAX])
		if _tier_has_lid(tier):
			_check("no_lid_pop_%s" % tier, float(s0["pop"]) < 0.04, "worst frame-to-frame step of the centre box's mean %.4f" % float(s0["pop"]))
		else:
			print("RG_F5 no_lid_pop_%s not applicable (no lid in this tier), reported only: the centre box's worst step is %.4f" % [tier, float(s0["pop"])])
		_check("band_control_hard_switch_%s" % tier, float(s1["temporal"]) > BAND_TEMPORAL_MAX, "temporal %.3f must exceed %.2f" % [s1["temporal"], BAND_TEMPORAL_MAX])
		_check("band_control_screen_dither_%s" % tier, float(s2["temporal"]) > BAND_TEMPORAL_MAX, "temporal %.3f must exceed %.2f" % [s2["temporal"], BAND_TEMPORAL_MAX])

# ---- the farm's picture checks without pages

func _green_share(img: Image, rect: Rect2i) -> float:
	var s := Vector3.ZERO
	for y in range(rect.position.y, rect.end.y, 2):
		for x in range(rect.position.x, rect.end.x, 2):
			var c := img.get_pixel(x, y)
			s += Vector3(c.r, c.g, c.b)
	return s.y / maxf(s.x + s.y + s.z, 1e-6)

func _px(s: Vector3, size: Vector2i) -> Vector2i:
	var origin: Vector3 = sim.get_render_origin_session()
	var stretch := Vector2(size) / root.get_visible_rect().size
	var p := camera.unproject_position(_godot(s, origin)) * stretch
	return Vector2i(int(p.x), int(p.y))

func _plant_bottom(on: Image, off: Image, x: int, y_top: int, y_bottom: int) -> int:
	for y in range(y_bottom, y_top, -1):
		var a := on.get_pixel(x, y)
		var b := off.get_pixel(x, y)
		if absf(a.r - b.r) + absf(a.g - b.g) + absf(a.b - b.b) > 0.06:
			return y
	return -1

# From low outside a field edge, looking at it: how far above the ground line the plants' feet are, the low eighth over columns, px.
func _feet_gap(edge: Dictionary) -> Dictionary:
	var mid := Vector2(float(edge["x"]), float(edge["y"]))
	var inward := Vector2(float(edge["in_x"]), float(edge["in_y"]))
	var g := _place(mid - inward * 1.6, mid, 0.35, 0.2)
	await _wait_frames(6)
	var img := await _image()
	_crops().set_tufts_visible(false)
	await _wait_frames(4)
	var bare := await _image()
	_crops().set_tufts_visible(true)
	var line := _px(Vector3(mid.x, mid.y, g), img.get_size()).y
	var gaps: Array = []
	for x in range(img.get_width() / 4, img.get_width() * 3 / 4, 16):
		var b := _plant_bottom(img, bare, x, 0, mini(line + 60, img.get_height() - 1))
		if b >= 0:
			gaps.append(line - b)
	gaps.sort()
	var low: int = gaps[gaps.size() / 8] if not gaps.is_empty() else 9999
	return {"low": low, "line": line, "image": img, "columns": gaps.size()}

func _checks(size: Vector2i) -> void:
	var edges := _edges()
	if edges.is_empty():
		_check("checks_edge", false, "no long field edge near the car")
		return
	var edge: Dictionary = edges[0]
	var mid := Vector2(float(edge["x"]), float(edge["y"]))
	var inward := Vector2(float(edge["in_x"]), float(edge["in_y"]))
	await _set_detail("high")
	await _set_date(DATE)
	_place(mid - inward * 1.6, mid, 0.35, 0.2)
	await _wait_frames(4)
	await _settle()
	# ---- stands_on_ground, with the lid hidden so only the tufts and the ground are in the picture
	var scale := float(size.y) / 1080.0
	var look: Vector4 = ProjectSettings.get_setting("shader_globals/field_tuft_look")["value"]
	_crops().set_lid_visible(false)
	await _wait_frames(4)
	var on_ground: Dictionary = await _feet_gap(edge)
	RenderingServer.global_shader_parameter_set("field_tuft_look", Vector4(look.x, look.y, -0.3, look.w))
	var lifted: Dictionary = await _feet_gap(edge)
	RenderingServer.global_shader_parameter_set("field_tuft_look", look)
	_crops().set_lid_visible(true)
	_check("stands_on_ground", int(on_ground["low"]) <= int(120.0 * scale), "plants' feet %d px over the ground line (%d columns)" % [int(on_ground["low"]), int(on_ground["columns"])])
	_check("stands_on_ground_control", int(lifted["low"]) > int(on_ground["low"]) + int(150.0 * scale), "lifted 0.3 m: %d px" % int(lifted["low"]))
	# ---- brown_at_feet: a young crop from the seat. racing_game's fields carry what the table grows there, so the check walks the edges
	# until one shows a stand on the young date: far out, taking the billboards and the lid's view path away must uncover soil.
	await _set_date(YOUNG_DATE)
	var measure := func(e: Dictionary) -> Dictionary:
		var m := Vector2(float(e["x"]), float(e["y"]))
		var inw := Vector2(float(e["in_x"]), float(e["in_y"]))
		var g: float = _place(m + inw * 2.0, m + inw * 140.0, 1.3)
		await _wait_frames(4)
		await _settle()
		var im: Image = await _image()
		var ax := m + inw * 2.0
		var near_a := _px(Vector3(ax.x + inw.x * 3.0, ax.y + inw.y * 3.0, g), im.get_size())
		var near_b := _px(Vector3(ax.x + inw.x * 8.0, ax.y + inw.y * 8.0, g), im.get_size())
		var far_a := _px(Vector3(ax.x + inw.x * 80.0, ax.y + inw.y * 80.0, g), im.get_size())
		var far_b := _px(Vector3(ax.x + inw.x * 120.0, ax.y + inw.y * 120.0, g), im.get_size())
		var half := im.get_width() / 10
		var near_r := Rect2i(im.get_width() / 2 - half, mini(near_a.y, near_b.y), 2 * half, absi(near_a.y - near_b.y)).intersection(Rect2i(Vector2i.ZERO, im.get_size()))
		var far_r := Rect2i(im.get_width() / 2 - half, mini(far_a.y, far_b.y), 2 * half, maxi(absi(far_a.y - far_b.y), 2)).intersection(Rect2i(Vector2i.ZERO, im.get_size()))
		return {"near": _green_share(im, near_r), "far": _green_share(im, far_r), "image": im}
	# Far out the crop is the billboards over the lid: both close the stand at a low view (the clumps cover the soil between them, the
	# lid's view path lets less of it through), so the control takes both away.
	var saved: Vector3 = ProjectSettings.get_setting("shader_globals/field_view_cover")["value"]
	var variant := func(e: Dictionary, billboards: bool, gain: float) -> Dictionary:
		_crops().set_billboards_visible(billboards)
		RenderingServer.global_shader_parameter_set("field_view_cover", Vector3(saved.x, gain, saved.z))
		var r: Dictionary = await measure.call(e)
		_crops().set_billboards_visible(true)
		RenderingServer.global_shader_parameter_set("field_view_cover", saved)
		return r
	var with_view: Dictionary = {}
	var without: Dictionary = {}
	for e in edges.slice(0, 6):
		var r_all: Dictionary = await variant.call(e, true, saved.y)
		var r_ctl: Dictionary = await variant.call(e, false, 0.0)
		print("RG_F5 brown_at_feet edge=%d all near=%.4f far=%.4f, control near=%.4f far=%.4f" % [int(e["id"]), r_all["near"], r_all["far"], r_ctl["near"], r_ctl["far"]])
		if float(r_all["far"]) - float(r_ctl["far"]) > BROWN_STAND:
			with_view = r_all
			without = r_ctl
			for v in [["no_billboards", false, saved.y], ["no_view_path", true, 0.0]]:
				var r: Dictionary = await variant.call(e, v[1], v[2])
				print("RG_F5 brown_at_feet edge=%d %s near=%.4f far=%.4f" % [int(e["id"]), v[0], r["near"], r["far"]])
			var shot_dir := ProjectSettings.globalize_path("res://../out/field_shots")
			DirAccess.make_dir_recursive_absolute(shot_dir)
			(r_all["image"] as Image).save_png(shot_dir.path_join("f5_young_seat_%dx%d.png" % [size.x, size.y]))
			(r_ctl["image"] as Image).save_png(shot_dir.path_join("f5_young_seat_control_%dx%d.png" % [size.x, size.y]))
			break
	if with_view.is_empty():
		_check("brown_at_feet", false, "no field at the first six edges shows a young stand on %s" % str(YOUNG_DATE))
	else:
		_check("brown_at_feet", float(with_view["far"]) > float(with_view["near"]) + BROWN_MARGIN, "green's share at the feet %.4f, far out %.4f" % [with_view["near"], with_view["far"]])
		_check("brown_at_feet_control", float(without["far"]) < float(with_view["far"]) - BROWN_CONTROL, "far without billboards and view path %.4f against %.4f" % [without["far"], with_view["far"]])
	await _set_date(DATE)
	# ---- lid_on_terrain: the worst patch plane against the config
	# The plants stand on their patch's plane and the lid on the terrain: every drawn tuft patch's plane within max_patch_fit_m of the
	# terrain at its points in a field; the patches a bump puts over it are withheld (the lid alone), and they must stay rare.
	var st: Dictionary = _crops().stats()
	var placed := int(st.get("tuft_patches_full", 0)) + int(st.get("tuft_patches_quarter", 0)) + int(st.get("withheld", 0))
	_check("lid_on_terrain", float(st.get("misfit_max_m", 1e9)) <= 0.25 and int(st.get("withheld", 0)) <= maxi(1, placed / 20), "worst drawn tuft patch %.3f m, withheld %d of %d (worst %.2f m); billboards worst drawn %.3f m, withheld %d (worst %.2f m)" % [float(st.get("misfit_max_m", -1.0)), int(st.get("withheld", -1)), placed, float(st.get("withheld_misfit_max_m", 0.0)), float(st.get("billboard_misfit_max_m", -1.0)), int(st.get("billboard_withheld", -1)), float(st.get("billboard_withheld_misfit_max_m", 0.0))])

# ---- GPU

func _gpu_ms(vp: RID, frames: int) -> float:
	var sum := 0.0
	for i in range(frames):
		await process_frame
		sum += RenderingServer.viewport_get_measured_render_time_gpu(vp)
	return sum / float(frames)

func _show(tufts: bool, lid: bool, billboards: bool) -> void:
	_crops().set_tufts_visible(tufts)
	_crops().set_lid_visible(lid)
	_crops().set_billboards_visible(billboards)

func _gpu(size: Vector2i) -> void:
	DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
	Engine.max_fps = 0
	var frames := int(OS.get_environment("RG_F5_FRAMES")) if OS.get_environment("RG_F5_FRAMES") != "" else 40
	var vp := root.get_viewport_rid()
	RenderingServer.viewport_set_measure_render_time(vp, true)
	await _set_date(DATE)
	var edges := _edges()
	if edges.is_empty():
		_check("gpu_edge", false, "no long field edge near the car")
		return
	var views := _views(edges[0])
	var states := {"all": [true, true, true], "no_tufts": [false, true, true], "no_lid": [true, false, true], "no_billboards": [true, true, false], "none": [false, false, false]}
	for tier in TIERS:
		await _set_detail(tier)
		for name in ["seat", "low"]:
			var v: Array = views[name]
			_place(v[0], v[1], v[2], v[3])
			await _wait_frames(4)
			await _settle()
			var ms := {}
			for s in states:
				ms[s] = 0.0
			for r in range(3):
				for s in states:
					var f: Array = states[s]
					_show(f[0], f[1], f[2])
					await _wait_frames(12)
					ms[s] += await _gpu_ms(vp, frames) / 3.0
			_show(true, true, true)
			var tufts: float = ms["all"] - ms["no_tufts"]
			var lid: float = ms["all"] - ms["no_lid"]
			var bb: float = ms["all"] - ms["no_billboards"]
			var total: float = ms["all"] - ms["none"]
			print("RG_F5 gpu res=%dx%d tier=%s view=%s all=%.3f tufts=%+.3f lid=%+.3f billboards=%+.3f total=%+.3f stats=%s" % [size.x, size.y, tier, name, ms["all"], tufts, lid, bb, total, str(_crops().stats())])
			_check("ceiling_tufts_%s_%s" % [tier, name], tufts <= CEILING_TUFTS_MS, "%.3f ms (ceiling %.1f)" % [tufts, CEILING_TUFTS_MS])
			_check("ceiling_lid_%s_%s" % [tier, name], lid <= CEILING_LID_MS, "%.3f ms (ceiling %.1f)" % [lid, CEILING_LID_MS])
			_check("ceiling_billboards_%s_%s" % [tier, name], bb <= CEILING_BILLBOARDS_MS, "%.3f ms (ceiling %.1f)" % [bb, CEILING_BILLBOARDS_MS])
			_check("ceiling_total_%s_%s" % [tier, name], total <= CEILING_TOTAL_MS, "%.3f ms (ceiling %.1f)" % [total, CEILING_TOTAL_MS])

func _run() -> void:
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	var began := Time.get_ticks_msec()
	while main.world_state != "running":
		if main.world_state == "failed" or Time.get_ticks_msec() - began > 900000:
			push_error("RG_F5 world startup failed")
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
		push_error("RG_F5 the field layer is off (RG_WORLD_CONFIG must be the _fields config)")
		quit(1)
		return
	camera = Camera3D.new()
	camera.fov = 60
	camera.near = 0.1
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
	print("RG_F5 start size=%s modes=%s" % [str(size), OS.get_environment("RG_F5_MODES")])
	await _set_detail("high")
	await _settle()
	var modes := (OS.get_environment("RG_F5_MODES") if OS.get_environment("RG_F5_MODES") != "" else "shots,checks,band").split(",")
	for m in modes:
		match m:
			"shots":
				await _shots(size)
			"checks":
				await _checks(size)
			"band":
				await _band()
			"gpu":
				await _gpu(size)
	print("RG_F5 done, %d FAIL" % fails)
	quit(fails)
