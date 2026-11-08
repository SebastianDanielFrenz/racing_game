extends RefCounted
# game/scripts/field/field_crop_textures.gd - the three Texture2DArrays of the medium and high field tiers (fields plan F5,
# docs/fields_plan.md 2.2): the ribbon layers of the tufts (global field_crop_art), the canopy tiles of the lid (field_canopy) and the
# impostor atlases of the billboards (field_impostors), from data/textures/crop_art (tools/cropgen). The file lists come from
# RgFieldCropView.get_art_files(), in the layer order the look table's layer numbers count in (rg/crop_art_layers.h); the view takes
# the arrays' RIDs (set_art_textures) and turns field_crop_on on. As field_soil_textures.gd: decode, mips and compression run on a
# worker thread (begin), the array creation on the main thread (poll). Linear data: a ribbon's or canopy tile's RGB is detail around
# 0.5, a canopy tile's alpha is a height, an impostor's RGB is straight colour with its coverage in A; none is sRGB, so they are
# compressed from the generic source.

static var ribbons: Texture2DArray = null
static var canopy: Texture2DArray = null
static var impostors: Texture2DArray = null
static var vram_bytes := 0
static var load_ms := 0.0
static var error := ""

static var _task := -1
static var _key := ""
static var _t_begin := 0
static var _result := {}
static var _mutex := Mutex.new()

# Starts the load on a worker thread and returns at once. art: RgFieldCropView.get_art_files(). A second call with the same files
# while loading or loaded does nothing; other files replace what was loaded.
static func begin(art: Dictionary) -> void:
	var key := str(art.get("dir", "")) + "|" + ",".join(art.get("ribbons", PackedStringArray())) + "|" + ",".join(art.get("canopy", PackedStringArray())) + "|" + ",".join(art.get("impostors", PackedStringArray()))
	if key == _key and (_task >= 0 or impostors != null):
		return
	if _task >= 0:
		WorkerThreadPool.wait_for_task_completion(_task)
		_task = -1
	ribbons = null
	canopy = null
	impostors = null
	error = ""
	_key = key
	_t_begin = Time.get_ticks_usec()
	_result = {}
	if art.is_empty():
		error = "field crop textures: no art file lists (RgFieldCropView is not open)"
		return
	var dir := str(art["dir"])
	var groups: Array = []
	for name in ["ribbons", "canopy", "impostors"]:
		var files: Array = []
		for f in art[name]:
			files.append(dir.path_join(str(f)))
		groups.append(files)
	_task = WorkerThreadPool.add_task(_work.bind(groups), false, "field crop textures")

# 0 still loading, 1 ready (the three arrays are set), -1 failed (error says why).
static func poll() -> int:
	if impostors != null:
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
	var arrays: Array = []
	for name in ["ribbons", "canopy", "impostors"]:
		var typed: Array[Image] = []
		for img in res[name]:
			typed.append(img)
		var arr := Texture2DArray.new()
		if arr.create_from_images(typed) != OK:
			error = "field crop textures: Texture2DArray.create_from_images failed for %s" % name
			return -1
		arrays.append(arr)
	ribbons = arrays[0]
	canopy = arrays[1]
	impostors = arrays[2]
	vram_bytes = int(res["bytes"])
	load_ms = (Time.get_ticks_usec() - _t_begin) / 1000.0
	print("FIELD_CROP_TEXTURES %d ribbon layers, %d canopy tiles, %d impostors, %.1f MB, compressed %s, begin to applied %.0f ms" % [
		ribbons.get_layers(), canopy.get_layers(), impostors.get_layers(), vram_bytes / 1048576.0, bool(res["compressed"]), load_ms])
	return 1

# Worker thread: touches nothing of the scene.
static func _work(groups: Array) -> void:
	var out := {}
	var all: Array = []
	for g in range(groups.size()):
		var images: Array[Image] = []
		for path in groups[g]:
			var img := Image.load_from_file(str(path))
			if img == null or img.is_empty():
				out = {"error": "field crop textures: cannot load %s" % path}
				break
			img.convert(Image.FORMAT_RGBA8)
			img.generate_mipmaps()
			images.append(img)
		if not out.is_empty():
			break
		all.append(images)
	if out.is_empty():
		var use_compression := true
		for images in all:
			for img in images:
				if use_compression and img.compress(Image.COMPRESS_S3TC, Image.COMPRESS_SOURCE_GENERIC) != OK:
					use_compression = false
		if not use_compression:
			for images in all:
				for img in images:
					if img.is_compressed():
						img.decompress()
		var bytes := 0
		for images in all:
			for img in images:
				bytes += img.get_data_size()
		out = {"ribbons": all[0], "canopy": all[1], "impostors": all[2], "bytes": bytes, "compressed": use_compression}
	_mutex.lock()
	_result = out
	_mutex.unlock()
