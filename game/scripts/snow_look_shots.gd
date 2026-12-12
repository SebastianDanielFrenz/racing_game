extends Node
# game/scripts/snow_look_shots.gd - `--snow-look-shots <dir>` (needs a real window; run it off screen): for each snow pack
# (RG_SNOW_MM_LIST, default 0,2,20,100 mm) pins the snow look shader globals to core rg/snow_look.h's value for that pack
# (RgSimulation.get_snow_look_at, the same mapping the game applies) and saves a road view and a field view as
# snow_<mm>mm_<road|field>.png. Weather particles/physics are untouched; only the ground look is pinned. process_priority
# is above weather_fx's so the pinned values win every frame.
const SurfaceMaterials := preload("res://scripts/surface_materials.gd")
const TIMEOUT_S := 300.0
var main: Node
var out_dir: String = ""

func _ready() -> void:
	process_priority = 200
	_run.call_deferred()

var _pin := PackedFloat32Array()
func _process(_d: float) -> void:
	if _pin.size() > 0:
		SurfaceMaterials.set_snow_look(_pin)

func _frames(n: int) -> void:
	for _i in range(n):
		await get_tree().process_frame

func _shot(name: String) -> void:
	await _frames(10)
	await RenderingServer.frame_post_draw
	var path := out_dir.path_join(name + ".png")
	print("RG_SNOW_SHOT %s err=%d" % [path, get_viewport().get_texture().get_image().save_png(path)])

func _run() -> void:
	var guard := get_tree().create_timer(TIMEOUT_S)
	guard.timeout.connect(func():
		print("RG_SNOW_SHOT FAIL timeout")
		get_tree().quit(1))
	DirAccess.make_dir_recursive_absolute(out_dir)
	var simulation: Node = main.get_simulation()
	while not (simulation.is_running() and simulation.get_step_count() > 240 * 25):
		await _frames(2)
	var cam: Camera3D = get_viewport().get_camera_3d()
	var list := OS.get_environment("RG_SNOW_MM_LIST")
	var mms: PackedStringArray = (list if list != "" else "0,2,20,100").split(",")
	var views := {}
	for entry in mms:
		# "mm" or "mm:water_mm:air_c" (a slush case: e.g. 2:1:1)
		var parts := entry.split(":")
		var mm_s: String = parts[0]
		var water := float(parts[1]) if parts.size() > 1 else 0.0
		var air := float(parts[2]) if parts.size() > 2 else -4.0
		var tag: String = mm_s + "mm" + ("_slush" if water > 0.0 else "")
		_pin = simulation.get_snow_look_at(float(mm_s), water, air)
		if _pin.size() == 0:
			print("RG_SNOW_SHOT FAIL no snow look loaded")
			get_tree().quit(1)
			return
		SurfaceMaterials.set_snow_look(_pin)
		SurfaceMaterials.set_wet(0.0, 0.0, 0.0)
		await _shot("snow_%s_road" % tag)
		var t0 := cam.global_transform
		cam.global_transform = Transform3D(t0.basis.rotated(t0.basis.x, deg_to_rad(-12.0)), t0.origin + Vector3(0, -1.2, 0))
		await _shot("snow_%s_roadclose" % tag)
		cam.global_transform = t0
		# Field: look steeply down at the verge/terrain off the road side (camera yawed 90 deg, pitched down).
		var t := cam.global_transform
		var saved := t
		cam.global_transform = Transform3D(t.basis.rotated(Vector3.UP, deg_to_rad(90.0)).rotated(t.basis.rotated(Vector3.UP, deg_to_rad(90.0)).x, deg_to_rad(-40.0)), t.origin + Vector3(0, 2.5, 0))
		await _shot("snow_%s_field" % tag)
		cam.global_transform = saved
	print("RG_SNOW_SHOT DONE")
	get_tree().quit(0)
