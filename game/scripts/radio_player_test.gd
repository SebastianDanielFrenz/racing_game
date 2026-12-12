extends SceneTree
# Headless check of the in-car radio's Godot side (no map store, no simulation):
#   godot --headless --path game --script res://scripts/radio_player_test.gd
# Generates two small WAV files in a temp music folder, points the radio at it, switches it on and checks that a track
# starts, the HUD line is announced, stations switch, the mix follows the camera, and that credentials never reach a log.
var _player: Node
var _frames := 0
var _announced := ""
var _failures := 0
var _dir := ""
var _stage1 := false
var _stage1_frame := 0

func _check(ok: bool, what: String) -> void:
	print("%s  %s" % ["ok  " if ok else "FAIL", what])
	if not ok:
		_failures += 1

func _wav_file(seconds: float, hz: float) -> PackedByteArray:
	var rate := 8000
	var n := int(seconds * rate)
	var out := PackedByteArray()
	var pcm := PackedByteArray(); pcm.resize(n * 2)
	for i in range(n):
		pcm.encode_s16(i * 2, int(sin(TAU * hz * i / rate) * 8000.0))
	var head := PackedByteArray(); head.resize(44)
	head.encode_u32(0, 0x46464952)   # RIFF
	head.encode_u32(4, 36 + pcm.size())
	head.encode_u32(8, 0x45564157)   # WAVE
	head.encode_u32(12, 0x20746d66)  # fmt
	head.encode_u32(16, 16)
	head.encode_u16(20, 1); head.encode_u16(22, 1)
	head.encode_u32(24, rate); head.encode_u32(28, rate * 2)
	head.encode_u16(32, 2); head.encode_u16(34, 16)
	head.encode_u32(36, 0x61746164)  # data
	head.encode_u32(40, pcm.size())
	out.append_array(head); out.append_array(pcm)
	return out

func _initialize() -> void:
	_dir = OS.get_user_data_dir().path_join("radio_test_music")
	DirAccess.make_dir_recursive_absolute(_dir.path_join("night"))
	for spec in [["night/Moon - Drive.wav", 440.0], ["night/Star - Road.wav", 330.0], ["Plain - Song.wav", 220.0]]:
		var f := FileAccess.open(_dir.path_join(spec[0]), FileAccess.WRITE)
		f.store_buffer(_wav_file(30.0, spec[1]))
		f.close()
	_check(ClassDB.class_exists("RgRadio"), "RgRadio is registered")
	var wav = load("res://scripts/radio_player.gd").decode_audio(_wav_file(1.0, 440.0), "x.wav")
	_check(wav != null and wav.get_length() > 0.9, "wav decodes (%s s)" % (str(wav.get_length()) if wav else "null"))
	_check(load("res://scripts/radio_player.gd").decode_audio(PackedByteArray([1, 2, 3]), "x.flac") == null, "unknown format is refused")
	var creds: Dictionary = RgRadio.parse_credentials("api_key = abc123secret\n")
	_check(bool(creds["has_key"]), "credentials parse")
	var safe: String = RgRadio.log_safe("GET /x?path=a failed abc123secret", "abc123secret")
	_check(safe.find("abc123") < 0 and safe.find("path=a") < 0, "log line is clean: " + safe)
	# Static guard (a garage car change renames VEHICLE_NAME; the radio must follow or its telemetry is never valid and Auto stays
	# "parked"): every place main.gd assigns the telemetry's vehicle_name must also assign the radio's, in the same function.
	var src := FileAccess.get_file_as_string("res://scripts/main.gd")
	var fn_start := src.find("func _apply_vehicle(")
	var fn_end := src.find("\nfunc ", fn_start + 10)
	var body := src.substr(fn_start, fn_end - fn_start)
	_check(fn_start >= 0 and body.find("_telemetry.vehicle_name = VEHICLE_NAME") >= 0 and body.find("_radio.vehicle_name = VEHICLE_NAME") >= 0, "_apply_vehicle updates the radio's vehicle name")
	_player = load("res://scripts/radio_player.gd").new()
	root.add_child(_player)
	_player.now_playing.connect(func(text: String, _s: float): _announced = text)

func _process(_delta: float) -> bool:
	_frames += 1
	if _frames == 2:
		_player.configure({"source": "folder", "folder": _dir, "volume": 0.5, "station": 0, "power": true})
	if _frames >= 90 and not _stage1 and ((bool(_player.get_state().get("playing", false)) and (_player._players[0].playing or _player._players[1].playing)) or _frames > 1500): # the track starts once its loudness is measured
		_stage1 = true
		_stage1_frame = _frames
		var st: Dictionary = _player.get_state()
		_check(str(st.get("source_status", "")) == "ready", "folder library loaded (" + str(st.get("source_status", "")) + ")")
		_check(bool(st.get("playing", false)), "a track is playing")
		_check(_announced.begins_with("AUTO"), "HUD line announced: " + _announced)
		var any_playing := false
		for p in _player._players:
			if p.playing:
				any_playing = true
		_check(any_playing, "an AudioStreamPlayer plays")
		_player.control("radio_next_station")
	elif _stage1 and _frames >= _stage1_frame + 120:
		var st2: Dictionary = _player.get_state()
		_check(int(st2.get("station", -1)) == 1, "next station = " + str(st2.get("station_name", "")))
		_check(bool(st2.get("playing", false)), "playing on the new station")
		_check(_announced.find("Apex") >= 0 or _announced.find("·") >= 0, "announced: " + _announced)
		var inside: Dictionary = _player.radio.get_mix({"inside_cabin": true}, false, 1.0)
		var outside: Dictionary = _player.radio.get_mix({"inside_cabin": false}, false, 1.0)
		_check(float(outside["gain"]) < float(inside["gain"]) and float(outside["lowpass_hz"]) > 0.0, "outside is quieter and low-passed")
		_player.shutdown_world()
		_check(not bool(_player.get_state().get("power", true)), "world shutdown switches the radio off")
		print("RADIO_TEST failures=%d" % _failures)
		quit(1 if _failures > 0 else 0)
		return true
	return false
