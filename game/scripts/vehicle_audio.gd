extends Node3D
# Same tyre model, live engine voice and Windows object backend as physics_sim.
# Each source is relative to the active camera, including the tracked VR head.
const RATE := 48000
var simulation: Node
var director: Node
var vehicle_name := "car_hyper"
var tyre_bank: RgTyreSound # native tyre voices (rg/tyre_sound.h)
var wind_noise: RgWindNoise # native wind layer driven by the airspeed (rg/wind_noise.h), mixed into the tyre channels
var _wheel_count := 0
var tyre_points := PackedVector3Array()
# Cabin insulation of THIS car (RgGarage.prepare_drive()["cabin"], rg/cabin_acoustics.h): wind_db / tyre_db = how much louder
# than the reference saloon the wind and tyre layers are, wind_gain / tyre_gain the linear multipliers. Set by main.gd before
# the node enters the tree; {} = the reference saloon (1.0).
var cabin: Dictionary = {}
var _param_log: FileAccess # RG_AUDIO_PARAM_LOG=<csv>: one row per frame of the sound-source parameters (measurement runs)
var _param_log_t := 0.0
var tyre_spatial: RefCounted
var engine_spatial: RefCounted
var fallback_players: Array[AudioStreamPlayer3D] = []
var engine_players: Array[AudioStreamPlayer3D] = []
var engine_points := PackedVector3Array()
var engine_rate := 0
var _capacity := 0
var _engine_capacity := 0
var _initialized := false
var _shutdown := false
var _engine_gain: float = db_to_linear(-12.0)
# Gain multipliers from the audio settings (0..1, set by main.gd). The engine
# and tyre sound go through the native spatial backend, which bypasses Godot's
# audio buses, so the volumes are applied to the samples / the backend gain here.
var master_volume: float = 1.0
var engine_volume: float = 1.0
var tyre_volume: float = 1.0
var wind_volume: float = 1.0
# True while the world is paused: the simulation stands still, and so must its
# sound (the engine voice would otherwise keep playing the last rpm).
var muted: bool = false
var _view_levels: Dictionary = {}
var _engine_native := false
var _diagnostic_elapsed := 0.0

var _motor_sound: RgElectricMotorSound
var _motor_spatial: RefCounted
var _motor_players: Array[AudioStreamPlayer3D] = []
var _motor_points := PackedVector3Array([Vector3(0.0, 0.0, 0.3)])
var _motor_capacity := 0

var _horn: AudioStreamPlayer3D

func _ready() -> void:
	_create_horn()
	var parsed = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/controls/presentation.json")))
	if parsed is Dictionary:
		_view_levels = parsed

func _open_spatial(rate: int, channels: int) -> RefCounted:
	if "--audio=godot" in OS.get_cmdline_user_args() or "--m1-audio=godot" in OS.get_cmdline_user_args():
		return null
	var backend: RefCounted = ClassDB.instantiate("PsSpatialAudio")
	backend.set_reference_distance_m(8.0)
	backend.set_reflections_gain(0.15)
	var t0 := Time.get_ticks_usec()
	var opened: bool = backend.open(rate, channels)
	print("RG_AUDIO ", backend.get_status(), " open_ms=%.1f" % ((Time.get_ticks_usec() - t0) / 1000.0))
	if not opened:
		backend.close()
		return null
	return backend

func _player(rate: int, point: Vector3) -> AudioStreamPlayer3D:
	var stream := AudioStreamGenerator.new()
	stream.mix_rate = rate
	stream.buffer_length = 0.25
	var player := AudioStreamPlayer3D.new()
	player.stream = stream
	player.position = point
	player.unit_size = 8.0
	player.max_distance = 100.0
	add_child(player)
	player.play()
	return player

func _initialize_audio() -> void:
	_initialized = true
	var init_t0 := Time.get_ticks_usec()
	if not "--no-tyre-audio" in OS.get_cmdline_user_args():
		_wheel_count = simulation.get_vehicle_wheel_count(vehicle_name)
		tyre_bank = RgTyreSound.new()
		var squeal_pcm := PackedByteArray()
		var wav := AudioStreamWAV.load_from_file(ProjectSettings.globalize_path("res://../external/physics_sim/adapters/godot/demo/audio/tyres/asphalt_squeal.wav"))
		if wav != null:
			squeal_pcm = wav.data
		# Owner's recorded rolling layer on sealed surfaces (data/controls/tyre_sound.json); missing file = procedural hiss.
		var roll_pcm := PackedByteArray()
		var roll_channels := 1
		# The whole config (level law, pitch law, surfaces) is parsed natively by rg::parse_tyre_roll_config; only the file name is read here.
		var tyre_json := FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/controls/tyre_sound.json"))
		var tyre_cfg = JSON.parse_string(tyre_json)
		var roll_cfg: Dictionary = tyre_cfg.get("roll", {}) if tyre_cfg is Dictionary else {}
		if roll_cfg.has("file"):
			var roll_wav := AudioStreamWAV.load_from_file(ProjectSettings.globalize_path("res://../" + String(roll_cfg["file"])))
			if roll_wav != null and roll_wav.format == AudioStreamWAV.FORMAT_16_BITS:
				roll_pcm = roll_wav.data
				roll_channels = 2 if roll_wav.stereo else 1
		var tyre_error: String = tyre_bank.setup(_wheel_count, 1234, squeal_pcm, roll_pcm, roll_channels, tyre_json)
		if tyre_error != "":
			push_warning("tyre_sound.json: " + tyre_error + " (defaults used)")
		tyre_bank.set_cabin_gain(float(cabin.get("tyre_gain", 1.0)))
		wind_noise = RgWindNoise.new()
		var wind_error: String = wind_noise.setup(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/controls/wind_noise.json")))
		if wind_error != "":
			push_warning("wind_noise.json: " + wind_error + " (defaults used)")
		wind_noise.set_cabin_gain(float(cabin.get("wind_gain", 1.0)))
		print("RG_AUDIO cabin: wind %+.1f dB tyre %+.1f dB re the reference saloon (gain wind %.3f tyre %.3f, shell %s)%s" % [
			float(cabin.get("wind_db", 0.0)), float(cabin.get("tyre_db", 0.0)), float(cabin.get("wind_gain", 1.0)),
			float(cabin.get("tyre_gain", 1.0)), str(cabin.get("shell", "")),
			(" ERROR " + str(cabin.get("error", ""))) if str(cabin.get("error", "")) != "" else ""])
		var log_path := OS.get_environment("RG_AUDIO_PARAM_LOG")
		if log_path != "":
			_param_log = FileAccess.open(log_path, FileAccess.WRITE)
			if _param_log != null:
				_param_log.store_line("t_s,speed_kmh,airspeed_kmh,tyre_gain,tyre_rate,tyre_hiss_hz,tyre_tone_hz,wind_amp,wind_centre_hz,wheel_tread_kmh")
		for wheel in range(_wheel_count):
			var point: Vector3 = simulation.get_wheel_attachment_local(vehicle_name, wheel)
			point.z -= simulation.get_wheel_radius(vehicle_name, wheel)
			tyre_points.append(point)
		if _wheel_count > 0:
			tyre_spatial = _open_spatial(RATE, _wheel_count)
			if tyre_spatial == null:
				for point in tyre_points:
					fallback_players.append(_player(RATE, point))
	var tyres_ms := (Time.get_ticks_usec() - init_t0) / 1000.0
	var voice_t0 := Time.get_ticks_usec()
	var powertrain: Dictionary = simulation.get_vehicle_powertrain(vehicle_name)
	if bool(powertrain.get("electric_fitted", false)):
		_motor_sound = RgElectricMotorSound.new()
		var motor_levels = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/controls/electric_motor_sound.json")))
		if motor_levels is Dictionary:
			_motor_sound.configure(motor_levels)
		_motor_spatial = _open_spatial(RATE, 1)
		if _motor_spatial == null:
			_motor_players.append(_player(RATE, _motor_points[0]))
		print("RG_AUDIO electric motor voice active")
	var voice: Dictionary = simulation.start_engine_audio()
	print("RG_AUDIO engine voice: ", voice.get("reason", "unknown"), " start_ms=%.1f tyres_ms=%.1f" % [(Time.get_ticks_usec() - voice_t0) / 1000.0, tyres_ms])
	if voice.get("active", false):
		engine_rate = int(voice.rate)
		engine_points = simulation.get_engine_audio_positions()
		engine_spatial = _open_spatial(engine_rate, int(voice.channels))
		if engine_spatial != null:
			_engine_native = simulation.connect_engine_audio_spatial(engine_spatial, int(clampf(float(_view_levels.get("audio_native_latency_ms", 12.0)), 5.0, 50.0)))
			if _engine_native:
				engine_spatial.set_native_gain(_applied_engine_gain() / 15.0)
			print("RG_AUDIO engine native pump: ", _engine_native)

		if engine_spatial == null:
			for point in engine_points:
				engine_players.append(_player(engine_rate, point))

func _applied_engine_gain() -> float:
	return 0.0 if muted else _engine_gain * master_volume * engine_volume

func _applied_tyre_gain() -> float:
	return 0.0 if muted else master_volume * tyre_volume

func _applied_wind_gain() -> float:
	return 0.0 if muted else master_volume * wind_volume

func _relative(points: PackedVector3Array) -> PackedVector3Array:
	var result := PackedVector3Array()
	var listener: Camera3D = director.active_camera()
	if listener == null:
		return result
	var inverse := listener.global_transform.affine_inverse()
	for point in points:
		result.append(inverse * (global_transform * point))
	return result

func _fallback_needed(players: Array[AudioStreamPlayer3D], rate: int, engine: bool) -> int:
	if players.is_empty():
		return 0
	var playback := players[0].get_stream_playback() as AudioStreamGeneratorPlayback
	if playback == null:
		return 0
	var available := playback.get_frames_available()
	if engine:
		_engine_capacity = maxi(_engine_capacity, available)
		return mini(available, maxi(0, int(rate * clampf(float(_view_levels.get("audio_fallback_buffer_ms", 100.0)), 20.0, 200.0) / 1000.0) - (_engine_capacity - available)))
	_capacity = maxi(_capacity, available)
	return mini(available, maxi(0, int(rate * clampf(float(_view_levels.get("audio_fallback_buffer_ms", 100.0)), 20.0, 200.0) / 1000.0) - (_capacity - available)))

func _output(samples: PackedFloat32Array, channels: int, backend: RefCounted, players: Array[AudioStreamPlayer3D]) -> void:
	if backend != null:
		backend.push_audio(samples)
		return
	for channel in range(players.size()):
		var playback := players[channel].get_stream_playback() as AudioStreamGeneratorPlayback
		if playback == null:
			continue
		playback.push_buffer(RgTyreSound.channel_to_stereo(samples, channels, channel))

const FrameProbe := preload("res://scripts/frame_probe.gd")
func _process(delta: float) -> void:
	var probe_t0 := Time.get_ticks_usec()
	_process_body(delta)
	FrameProbe.add("audio", Time.get_ticks_usec() - probe_t0)
func _process_body(delta: float) -> void:
	if _horn != null:
		var sounding: bool = not muted and simulation.is_running() and simulation.get_control("cabin.horn") != 0
		_horn.volume_db = float(_horn.get_meta("gain_db")) + linear_to_db(maxf(master_volume,0.0001))
		if sounding and not _horn.playing: _horn.play()
		elif not sounding and _horn.playing: _horn.stop()
	if not simulation.is_running() or simulation.get_step_count() == 0:
		return
	if not _initialized:
		_initialize_audio()
	global_transform = simulation.get_body_transform("chassis")
	# An endpoint failure falls back once, preserving a single consumer.
	if tyre_spatial != null and not tyre_spatial.is_active():
		print("RG_AUDIO tyre fallback: ", tyre_spatial.get_status())
		tyre_spatial.close()
		tyre_spatial = null
		for point in tyre_points:
			fallback_players.append(_player(RATE, point))
	if engine_spatial != null and not engine_spatial.is_active():
		print("RG_AUDIO engine fallback: ", engine_spatial.get_status())
		engine_spatial.close()
		engine_spatial = null
		_engine_native = false
		for point in engine_points:
			engine_players.append(_player(engine_rate, point))
	var frozen: bool = simulation.get_streaming_status().get("frozen", false)
	var tyre_speed: float = simulation.get_body_speed_mps("chassis")
	var airspeed: float = simulation.get_airspeed_mps() # relative to the air (wind, gusts, slipstream), NOT the ground speed
	if wind_noise != null:
		wind_noise.set_airspeed(0.0 if frozen else airspeed)
	for wheel in range(_wheel_count):
		var radius: float = simulation.get_wheel_radius(vehicle_name, wheel)
		tyre_bank.update_wheel(wheel, tyre_speed, simulation.get_wheel_omega(vehicle_name, wheel) * radius,
			simulation.get_wheel_slip_ratio(vehicle_name, wheel), simulation.get_wheel_slip_angle(vehicle_name, wheel),
			0.0 if frozen else simulation.get_wheel_load_n(vehicle_name, wheel), simulation.get_wheel_fx(vehicle_name, wheel),
			simulation.get_wheel_fy(vehicle_name, wheel), 0.0,
			simulation.get_wheel_surface_name(vehicle_name, wheel))
	var needed := 0
	if tyre_spatial != null:
		tyre_spatial.set_positions(_relative(tyre_points))
		needed = tyre_spatial.get_frames_needed()
	else:
		needed = _fallback_needed(fallback_players, RATE, false)
	if _wheel_count > 0:
		var tyre_pcm: PackedFloat32Array = tyre_bank.render(needed, _applied_tyre_gain())
		# Wind rides on the tyre channels (the same spatial objects at the wheels) with its own volume setting.
		if wind_noise != null:
			tyre_pcm = wind_noise.mix_into(tyre_pcm, _wheel_count, _applied_wind_gain())
		_output(tyre_pcm, _wheel_count, tyre_spatial, fallback_players)
		_log_params(delta, tyre_speed, airspeed)
	var view: String = str(director.active_name)
	var level: float = float(_view_levels.get("engine_chase_db", -12.0))
	if view in ["cockpit", "xr_cockpit"]:
		level = float(_view_levels.get("engine_cockpit_db", -8.0))
	elif view in ["free", "xr_free"]:
		level = float(_view_levels.get("engine_free_db", -6.0))
	_engine_gain = lerpf(_engine_gain,db_to_linear(clampf(level,-60.0,0.0)),1.0-exp(-8.0*delta))
	if engine_rate > 0:
		simulation.update_engine_audio()
		if engine_spatial != null:
			engine_spatial.set_positions(_relative(engine_points))
			needed = engine_spatial.get_frames_needed()
		else:
			needed = _fallback_needed(engine_players, engine_rate, true)

		if _engine_native:
			engine_spatial.set_native_gain(_applied_engine_gain() / 15.0)
		else:
			var engine_pcm: PackedFloat32Array = RgTyreSound.scaled(simulation.read_engine_audio(needed), _applied_engine_gain())
			_output(engine_pcm, engine_points.size(), engine_spatial, engine_players)
	_update_motor_audio(frozen)
	_diagnostic_elapsed += delta
	if _diagnostic_elapsed >= 5.0:
		print("RG_AUDIO_STATS ", JSON.stringify(get_audio_diagnostics()))
		_diagnostic_elapsed = 0.0

func _update_motor_audio(frozen: bool) -> void:
	if _motor_sound == null:
		return
	if _motor_spatial != null and not _motor_spatial.is_active():
		print("RG_AUDIO electric motor fallback: ", _motor_spatial.get_status())
		_motor_spatial.close()
		_motor_spatial = null
		_motor_players.append(_player(RATE, _motor_points[0]))
	var pt: Dictionary = simulation.get_vehicle_powertrain(vehicle_name)
	_motor_sound.set_state(float(pt.get("motor_rpm", 0.0)), float(pt.get("motor_torque_nm", 0.0)),
		1000.0 * float(pt.get("electric_power_kw", 0.0)), bool(pt.get("electric_ready", false)) and not frozen)
	var needed := 0
	if _motor_spatial != null:
		_motor_spatial.set_positions(_relative(_motor_points))
		needed = _motor_spatial.get_frames_needed()
	elif not _motor_players.is_empty():
		var playback := _motor_players[0].get_stream_playback() as AudioStreamGeneratorPlayback
		if playback != null:
			var available := playback.get_frames_available()
			_motor_capacity = maxi(_motor_capacity, available)
			var target := int(RATE * clampf(float(_view_levels.get("audio_fallback_buffer_ms", 100.0)), 20.0, 200.0) / 1000.0)
			needed = mini(available, maxi(0, target - (_motor_capacity - available)))
	_output(_motor_sound.render(needed, _applied_engine_gain()), 1, _motor_spatial, _motor_players)

func _log_params(delta: float, ground_speed: float, airspeed: float) -> void:
	if _param_log == null or tyre_bank == null or wind_noise == null:
		return
	_param_log_t += delta
	var roll: Dictionary = tyre_bank.get_roll_state()
	var wind: Dictionary = wind_noise.get_state()
	var tread := 0.0
	for wheel in range(_wheel_count):
		tread = maxf(tread, absf(simulation.get_wheel_omega(vehicle_name, wheel) * simulation.get_wheel_radius(vehicle_name, wheel)))
	_param_log.store_line("%.3f,%.2f,%.2f,%.5f,%.3f,%.1f,%.1f,%.5f,%.1f,%.2f" % [_param_log_t, ground_speed * 3.6, airspeed * 3.6,
		float(roll.get("gain", 0.0)), float(roll.get("rate", 0.0)), float(roll.get("hiss_hz", 0.0)), float(roll.get("tone_hz", 0.0)),
		float(wind.get("amplitude", 0.0)), float(wind.get("centre_hz", 0.0)), tread * 3.6])

func get_audio_diagnostics() -> Dictionary:
	var result := {"engine_native": _engine_native, "electric_motor": _motor_sound != null,
		"cabin_wind_db": float(cabin.get("wind_db", 0.0)), "cabin_tyre_db": float(cabin.get("tyre_db", 0.0))}
	if tyre_bank != null and wind_noise != null:
		result["tyre_roll"] = tyre_bank.get_roll_state()
		result["wind"] = wind_noise.get_state()
	if engine_spatial != null:
		result["engine"] = engine_spatial.get_output_diagnostics()
	if tyre_spatial != null:
		result["tyres"] = tyre_spatial.get_output_diagnostics()
	if _motor_spatial != null:
		result["motor"] = _motor_spatial.get_output_diagnostics()
	return result

func shutdown() -> void:
	if _shutdown:
		return
	_shutdown = true
	set_process(false)
	for backend in [tyre_spatial, engine_spatial, _motor_spatial]:
		if backend != null:
			backend.close()
	for player in fallback_players + engine_players + _motor_players:
		player.stop()
	if is_instance_valid(simulation):
		simulation.stop_engine_audio()
	tyre_bank = null
	wind_noise = null
	_param_log = null
	fallback_players.clear()
	engine_players.clear()
	tyre_spatial = null
	engine_spatial = null
	_motor_spatial = null
	_motor_sound = null
	_motor_players.clear()

func _exit_tree() -> void:
	# Reached with players still alive only when the tree is torn down without going
	# through main.gd (`--quit-after`): stop them and give the audio thread ~0.1 s to
	# release the generator playbacks, or Godot reports them leaked at exit.
	var had_players := not _shutdown and not (fallback_players.is_empty() and engine_players.is_empty() and _motor_players.is_empty())
	shutdown()
	if had_players:
		OS.delay_msec(100)

func _create_horn() -> void:
	var cfg = JSON.parse_string(FileAccess.get_file_as_string(ProjectSettings.globalize_path("res://../data/controls/cabin.json")))
	if not cfg is Dictionary: return
	var rate: int = int(cfg["horn_rate_hz"])
	var frames: int = int(rate * float(cfg["horn_loop_s"]))
	var frequencies: Array = cfg["horn_frequency_hz"]
	var pcm := PackedByteArray()
	pcm.resize(frames*2)
	for i in range(frames):
		var amplitude := 0.0
		for hz in frequencies: amplitude += sin(TAU * float(hz) * i / rate)
		pcm.encode_s16(i*2,int(amplitude/frequencies.size()*32767))
	var sound := AudioStreamWAV.new()
	sound.format = AudioStreamWAV.FORMAT_16_BITS
	sound.mix_rate = rate
	sound.data = pcm
	sound.loop_mode = AudioStreamWAV.LOOP_FORWARD
	sound.loop_begin = 0
	sound.loop_end = frames
	_horn = AudioStreamPlayer3D.new()
	_horn.stream = sound
	_horn.set_meta("gain_db",float(cfg["horn_gain_db"]))
	add_child(_horn)
