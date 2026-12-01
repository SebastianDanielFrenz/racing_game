extends Node3D
const SurfaceMaterials := preload("res://scripts/surface_materials.gd")
# CPU road geometry on a worker; rendering resources on the main thread.
var view: Node
var simulation: Node
var director: Node
var settings: Dictionary = {}
var utm_origin := Vector2.ZERO
var _threads: Array[Thread] = [] # view_stream.road_threads workers; all take jobs under _mutex
var _refining: Dictionary = {} # Vector2i -> true: refine jobs in flight (two workers never take the same one)
var _mutex := Mutex.new()
var _wake := Semaphore.new()
var _stop := false
var _results: Array = []
var _tiles: Dictionary = {}
# Which tiles to build, show and drop: geo2map's RingStreamer (one tier: built
# within distance_m + 725 m, dropped beyond + 2048 m, nearest first, behind a
# moving car last; a tile built empty stays known).
var _ring := RgRingStreamer.new()
var _material := ShaderMaterial.new()
# Streaming statistics (RG_ROAD_STREAM): the focus/velocity of the last frame.
var _velocity := Vector2.ZERO
var _camera_abs := Vector2.ZERO
var _tiles_built_total := 0
var _placed_origin := Vector3.ZERO # the render origin every resident tile is placed against
# Ribbon LOD (world_config "view_stream.road_lod", RgTerrainView.get_road_lod): a new tile is built at the step its focus
# distance asks for; an idle worker refines a resident tile once it is closer than that step's distance minus hysteresis.
# _focus_abs and _built_step are shared with the worker under _mutex.
var _lod_distances: PackedFloat64Array = PackedFloat64Array()
var _lod_hysteresis_m := 0.0
var _focus_abs := Vector2.ZERO
var _built_step: Dictionary = {} # Vector2i -> LOD step of the resident mesh
var _tiles_refined_total := 0
# Worker timing (RG_ROAD_STREAM): get_road_visual_tile (engine build + array conversion) vs _make_mesh, and tiles per step.
var _call_us_total := 0
var _mesh_us_total := 0
var _jobs_total := 0
var _jobs_by_step: Dictionary = {}
# Per-tile split (us totals and maxima, summed under _mutex). queue = the ring's oldest wanted job age at the moment a
# worker takes a new tile (RgRingStreamer has no per-key wanted time; this is an upper bound of that tile's wait).
# fetch/build/convert come from get_road_visual_tile (C++: road_geometry_at / ribbon build / Godot arrays; 0 on a cache hit),
# mesh = _make_mesh, result = queued -> picked up by _upload (main thread), upload = _upload itself.
var _new_jobs_total := 0
var _split_us := {"queue":0,"fetch":0,"build":0,"convert":0,"mesh":0,"result":0,"upload":0}
var _split_max_us := {"queue":0,"fetch":0,"build":0,"convert":0,"mesh":0,"result":0,"upload":0}
var _uploaded_total := 0
func _split_add(name: String, us: int) -> void: # caller holds _mutex
	_split_us[name] = int(_split_us[name]) + us
	if us > int(_split_max_us[name]):
		_split_max_us[name] = us
func _ready() -> void:
	process_priority = 101
	settings["distance_m"] = clampf(float(settings.get("distance_m",2500.0)),512.0,6000.0)
	settings["surface_lift_m"] = clampf(float(settings.get("surface_lift_m",.018)),.005,.04)
	_ring.configure({"full_m":float(settings.distance_m),"empty_keeps_resident":true})
	_material.shader = preload("res://shaders/road.gdshader")
	SurfaceMaterials.shared().apply_road(_material)
	_material.set_shader_parameter("line_width_m",clampf(float(settings.get("line_width_m",.15)),.08,.3))
	if view.has_method("get_road_lod"):
		var lod: Dictionary = view.get_road_lod()
		_lod_distances = lod.get("step_distance_m",PackedFloat64Array())
		_lod_hysteresis_m = float(lod.get("hysteresis_m",0.0))
	var count := 1
	if view.has_method("get_road_lod"):
		count = clampi(int(view.get_road_lod().get("road_threads",1)),1,8)
	for i in count:
		var thread := Thread.new()
		_threads.append(thread)
		thread.start(_worker)
# The LOD step for a tile whose centre is `d` metres from the focus: the number of step distances at or below d.
func _lod_step_for(d: float) -> int:
	var step := 0
	for limit: float in _lod_distances:
		if d >= limit:
			step += 1
	return step
func _tile_distance(key: Vector2i, focus: Vector2) -> float:
	return focus.distance_to(Vector2((float(key.x)+.5)*1024.0,(float(key.y)+.5)*1024.0))
# Worker side, under _mutex: the nearest resident tile whose mesh is coarser than its distance (less hysteresis) asks for.
func _next_refine_job() -> Dictionary:
	if _lod_distances.is_empty():
		return {}
	var best := {}
	var best_d := INF
	for key: Vector2i in _built_step:
		var d := _tile_distance(key,_focus_abs)
		var target := _lod_step_for(d + _lod_hysteresis_m)
		if target < int(_built_step[key]) and d < best_d and not _refining.has(key):
			best_d = d
			best = {"x":key.x,"y":key.y,"refine":true,"step":_lod_step_for(d)}
	return best
func shutdown() -> void:
	_mutex.lock()
	_stop = true
	_mutex.unlock()
	for _i in _threads:
		_wake.post() # every worker must see _stop
	for thread in _threads:
		if thread.is_started():
			thread.wait_to_finish()
	_threads.clear()
	set_process(false)
func _exit_tree() -> void:
	shutdown()
const FrameProbe := preload("res://scripts/frame_probe.gd")
func _process(_delta: float) -> void:
	var probe_t0 := Time.get_ticks_usec()
	_process_body(_delta)
	FrameProbe.add("road_stream", Time.get_ticks_usec() - probe_t0)
func _process_body(_delta: float) -> void:
	var rig: Node = director.active_rig()
	if rig==null:
		return
	# The streaming focus is led by the car's velocity while the rig follows the
	# car (camera_director.gd, rg/render_focus.h); the drop-off distances below
	# stay relative to it.
	var cam: Vector3 = view.godot_to_session(rig.camera.global_position)
	var led: Vector2 = director.render_focus_session() if director.render_focus_valid() else Vector2(cam.x,cam.y)
	var focus := Vector3(led.x,led.y,cam.z)
	_velocity = director.render_velocity_session() if director.render_focus_valid() else Vector2.ZERO
	_camera_abs = Vector2(cam.x,cam.y)+utm_origin
	var absolute := Vector2(focus.x,focus.y)+utm_origin
	if _ring.update(absolute.x,absolute.y,_velocity.x,_velocity.y):
		_wake.post()
	if not _lod_distances.is_empty():
		_mutex.lock()
		_focus_abs = absolute
		_mutex.unlock()
		_wake.post() # an idle worker re-checks for a tile to refine
	_mutex.lock()
	var result: Dictionary = {}
	if not _results.is_empty():
		result = _results.pop_front()
	_mutex.unlock()
	if not result.is_empty():
		_upload(result)
		_wake.post()
	for change: Dictionary in _ring.frame(absolute.x,absolute.y):
		var key := Vector2i(int(change.x),int(change.y))
		if not _tiles.has(key):
			continue
		if change.evicted:
			_tiles[key].node.queue_free()
			_tiles.erase(key)
			_mutex.lock()
			_built_step.erase(key)
			_mutex.unlock()
		else:
			_tiles[key].node.visible = change.near
	# A new tile is placed in _upload; every tile moves only when the render origin changes (no per-frame tile loop).
	var origin: Vector3 = simulation.get_render_origin_session()
	if origin != _placed_origin:
		_placed_origin = origin
		for tile: Dictionary in _tiles.values():
			_place(tile)
func _place(tile: Dictionary) -> void:
	var s: Vector3 = tile.origin-_placed_origin
	tile.node.position = Vector3(-s.y,s.z,-s.x)
func _worker() -> void:
	while true:
		_mutex.lock()
		var stop := _stop
		var job: Dictionary = {}
		var step := 0
		var queue_age_us := 0
		if not stop and _results.size()<2*_threads.size():
			var age_s := _ring.oldest_wanted_age_s()
			job = _ring.next_job()
			if not job.is_empty():
				queue_age_us = int(age_s*1000000.0)
			else:
				job = _next_refine_job()
				if not job.is_empty():
					_refining[Vector2i(int(job.x),int(job.y))] = true
			if not job.is_empty():
				step = int(job.step) if job.has("refine") else _lod_step_for(_tile_distance(Vector2i(int(job.x),int(job.y)),_focus_abs))
		_mutex.unlock()
		if stop:
			return
		if job.is_empty():
			_wake.wait()
			continue
		var t0 := Time.get_ticks_usec()
		var data: Dictionary = view.get_road_visual_tile(int(job.x),int(job.y),float(settings.surface_lift_m),float(settings.line_width_m),step)
		var t1 := Time.get_ticks_usec()
		data["key"] = Vector2i(int(job.x),int(job.y))
		data["refine"] = job.has("refine")
		# Packing the arrays into a mesh (format, compression, AABB) is the 20-50 ms part of a tile: here, not in the
		# main thread's _process (RenderingServer queues the GPU part for the main thread). Attaching it there is cheap.
		data["mesh"] = _make_mesh(data)
		var t2 := Time.get_ticks_usec()
		_mutex.lock()
		data["t_queued_us"] = Time.get_ticks_usec()
		_results.append(data)
		if not job.has("refine"):
			_new_jobs_total += 1
			_split_add("queue",queue_age_us)
		_split_add("fetch",int(data.get("t_fetch_us",0)))
		_split_add("build",int(data.get("t_build_us",0)))
		_split_add("convert",int(data.get("t_convert_us",0)))
		_split_add("mesh",t2 - t1)
		_call_us_total += t1 - t0
		_mesh_us_total += t2 - t1
		_jobs_total += 1
		var built_step := int(data.get("lod_step",step))
		_jobs_by_step[built_step] = int(_jobs_by_step.get(built_step,0)) + 1
		_mutex.unlock()
func _upload(data: Dictionary) -> void:
	var up_t0 := Time.get_ticks_usec()
	_upload_body(data)
	var up_t1 := Time.get_ticks_usec()
	_mutex.lock()
	_uploaded_total += 1
	_split_add("result",up_t1 - int(data.get("t_queued_us",up_t0)))
	_split_add("upload",up_t1 - up_t0)
	_mutex.unlock()
func _upload_body(data: Dictionary) -> void:
	var key: Vector2i = data.key
	_mutex.lock()
	_refining.erase(key)
	_mutex.unlock()
	if bool(data.get("refine",false)):
		# A finer mesh for a resident tile: swap the mesh in place (the ring already holds the tile).
		if _tiles.has(key):
			_tiles[key].node.mesh = data.mesh
			_tiles_refined_total += 1
			_mutex.lock()
			_built_step[key] = int(data.get("lod_step",0))
			_mutex.unlock()
		return
	_tiles_built_total += 1
	var has_content: bool = not data.get("vertices",PackedVector3Array()).is_empty()
	if _ring.accept(key.x,key.y,true,has_content)!=2:
		return
	if _tiles.has(key):
		_tiles[key].node.queue_free()
	var node := MeshInstance3D.new()
	node.mesh = data.mesh # built on the worker (_make_mesh)
	node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(node)
	_tiles[key] = {"node":node,"origin":data.origin_session}
	_place(_tiles[key])
	if not _lod_distances.is_empty():
		_mutex.lock()
		_built_step[key] = int(data.get("lod_step",0))
		_mutex.unlock()
func _make_mesh(data: Dictionary) -> ArrayMesh:
	if data.get("vertices",PackedVector3Array()).is_empty():
		return null
	var arrays: Array = []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = data.vertices
	arrays[Mesh.ARRAY_NORMAL] = data.normals
	arrays[Mesh.ARRAY_TEX_UV] = data.uv
	arrays[Mesh.ARRAY_TEX_UV2] = data.uv2
	arrays[Mesh.ARRAY_COLOR] = data.colours
	arrays[Mesh.ARRAY_INDEX] = data.indices
	# Road clearing tier (core rg/road_tiers.h) per vertex = tier + 1, 0 = none: one float in ARRAY_CUSTOM0, read by
	# shaders/road.gdshader as CUSTOM0.x (every other vertex channel of a ribbon is taken, see rg_terrain_view.cpp).
	var tiers: PackedFloat32Array = data.get("tiers",PackedFloat32Array())
	var format_flags := 0
	if tiers.size()==data.vertices.size():
		arrays[Mesh.ARRAY_CUSTOM0] = tiers
		format_flags = Mesh.ARRAY_CUSTOM_R_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM0_SHIFT
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES,arrays,[],{},format_flags)
	mesh.surface_set_material(0,_material)
	return mesh

# {pending (queued + built but not yet uploaded), oldest_age_s (longest a wanted
# tile has waited), ribbon_ahead_m (distance along `direction` - session XY, any
# length - from the car until the first ribbon tile that is neither built nor
# known empty), tiles (resident), built_total}. Meant for a 1 Hz log line.
func get_stats(car_session: Vector2,direction: Vector2) -> Dictionary:
	_mutex.lock()
	var pending := _ring.pending_jobs()+_results.size()
	var jobs := _jobs_total
	var call_ms := float(_call_us_total)/1000.0/maxf(1.0,float(jobs))
	var mesh_ms := float(_mesh_us_total)/1000.0/maxf(1.0,float(jobs))
	var by_step := str(_jobs_by_step)
	var split := {}
	var n_new := float(maxi(1,_new_jobs_total))
	var n_up := float(maxi(1,_uploaded_total))
	for name: String in _split_us:
		var n := n_new if name == "queue" else (n_up if (name == "result" or name == "upload") else float(maxi(1,jobs)))
		split[name+"_ms_avg"] = float(_split_us[name])/1000.0/n
		split[name+"_ms_max"] = float(_split_max_us[name])/1000.0
	_mutex.unlock()
	var oldest := _ring.oldest_wanted_age_s()
	var known := _ring.known_tiles()
	var absolute := car_session+utm_origin
	var ahead := RgRenderFocus.grid_coverage_ahead(known,1024.0,absolute.x,absolute.y,direction.x,direction.y,float(settings.distance_m),64.0)
	return {"pending":pending,"oldest_age_s":oldest,"ribbon_ahead_m":ahead,"tiles":_tiles.size(),"built_total":_tiles_built_total,"refined_total":_tiles_refined_total,"jobs":jobs,"call_ms_avg":call_ms,"mesh_ms_avg":mesh_ms,"jobs_by_step":by_step,"split":split,"threads":_threads.size()}
