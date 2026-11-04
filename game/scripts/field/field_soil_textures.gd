extends RefCounted
# game/scripts/field/field_soil_textures.gd - the soil colour array of the low field tier (fields plan F4, field_ground.gdshaderinc):
# layers 0 plough soil, 1 fine soil, 2 stubble, 3 straw, the colour maps of data/textures/field_* (CC0, data/credits.json
# texture_farm_soil, texture_dry_mud_field_001, texture_withered_grass, texture_reed_roof_04). The farm's field_ground_textures.gd
# without the normal maps: the low tier only modulates the colour. The load (decode, resize, mips, S3TC) runs on a worker thread
# (begin); poll() finishes on the main thread with the Texture2DArray creation and returns 1 when the array is ready. The caller
# hands get_rid() to RgTerrainView.set_field_soil_texture.

const SIZE := 1024
const LAYERS := [
	"field_soil/farm_soil_1K_Color.jpg",
	"field_fine_soil/dry_mud_field_001_1K_Color.jpg",
	"field_stubble/withered_grass_1K_Color.jpg",
	"field_straw/reed_roof_04_1K_Color.jpg",
]

static var albedo: Texture2DArray = null
static var compressed := false
static var vram_bytes := 0
static var load_ms := 0.0
static var error := ""

static var _task := -1
static var _t_begin := 0
static var _result := {}
static var _mutex := Mutex.new()

# Starts the load on a worker thread and returns at once.
static func begin() -> void:
	if albedo != null or _task >= 0:
		return
	error = ""
	_t_begin = Time.get_ticks_usec()
	_result = {}
	var dir := ProjectSettings.globalize_path("res://../data/textures")
	var files: Array = []
	for l in LAYERS:
		files.append(dir.path_join(str(l)))
	_task = WorkerThreadPool.add_task(_work.bind(files), false, "field soil textures")

# 0 still loading, 1 ready (albedo is set), -1 failed (error says why).
static func poll() -> int:
	if albedo != null:
		return 1
	if _task < 0:
		return -1 if error != "" else 0
	if not WorkerThreadPool.is_task_completed(_task):
		return 0
	WorkerThreadPool.wait_for_task_completion(_task)
	_task = -1
	_mutex.lock()
	var res := _result
	_mutex.unlock()
	if res.has("error"):
		error = str(res["error"])
		return -1
	var arr := Texture2DArray.new()
	var typed: Array[Image] = []
	for img in res["images"]:
		typed.append(img)
	if arr.create_from_images(typed) != OK:
		error = "field soil: Texture2DArray.create_from_images failed"
		return -1
	albedo = arr
	vram_bytes = int(res["bytes"])
	compressed = bool(res["compressed"])
	load_ms = (Time.get_ticks_usec() - _t_begin) / 1000.0
	print("FIELD_SOIL_TEXTURES %d layers, %.1f MB, compressed %s, begin to applied %.0f ms" % [LAYERS.size(), vram_bytes / 1048576.0, compressed, load_ms])
	return 1

static func _work(files: Array) -> void:
	var images: Array[Image] = []
	var out := {}
	for f in files:
		var img := Image.load_from_file(str(f))
		if img == null or img.is_empty():
			out = {"error": "field soil: cannot load %s" % f}
			break
		img.convert(Image.FORMAT_RGBA8)
		if img.get_width() != SIZE or img.get_height() != SIZE:
			img.resize(SIZE, SIZE, Image.INTERPOLATE_LANCZOS)
		img.generate_mipmaps()
		images.append(img)
	if out.is_empty():
		var use_compression := true
		for img in images:
			if use_compression and img.compress(Image.COMPRESS_S3TC, Image.COMPRESS_SOURCE_SRGB) != OK:
				use_compression = false
		if not use_compression:
			for img in images:
				if img.is_compressed():
					img.decompress()
		var bytes := 0
		for img in images:
			bytes += img.get_data_size()
		out = {"images": images, "compressed": use_compression, "bytes": bytes}
	_mutex.lock()
	_result = out
	_mutex.unlock()
