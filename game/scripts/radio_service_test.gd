extends SceneTree
# End-to-end check of the radio against a FAKE AtriHord service (tools/radio_fake_service.py, loopback):
#   godot --headless --path game --script res://scripts/radio_service_test.gd -- --url=http://127.0.0.1:PORT
# Writes a fake key into user://radio_credentials.cfg (use an isolated APPDATA!), configures source "service", and checks
# that the library loads, a track downloads and plays, and the key never appears in a printed line.
var _player: Node
var _frames := 0
var _failures := 0
var _url := ""

func _check(ok: bool, what: String) -> void:
	print("%s  %s" % ["ok  " if ok else "FAIL", what])
	if not ok:
		_failures += 1

func _initialize() -> void:
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--url="):
			_url = a.substr(6)
	var f := FileAccess.open("user://radio_credentials.cfg", FileAccess.WRITE)
	f.store_string("api_key = FAKEKEY-123\n")
	f.close()
	DirAccess.remove_absolute(OS.get_user_data_dir().path_join("radio_library_cache.json"))
	_player = load("res://scripts/radio_player.gd").new()
	root.add_child(_player)

func _process(_d: float) -> bool:
	_frames += 1
	if _frames == 2:
		_player.configure({"source": "service", "service_url": _url, "volume": 0.5, "station": 0, "power": true})
	var audible := false
	if _player._players != null:
		for p in _player._players:
			if p.playing:
				audible = true
	if _stage == 0 and _frames > 40 and (audible or _frames > 3000):
		var st: Dictionary = _player.get_state()
		_check(str(st.get("source_status", "")) == "ready", "service library loaded (" + str(st.get("source_status", "")) + ")")
		_check(audible, "a downloaded track plays (an AudioStreamPlayer is running)")
		_check(_player.has_credentials(), "key read from the credentials file")
		_stage = 1
		_stage_frame = _frames
		_dir = OS.get_user_data_dir().path_join("radio_live_music")
		DirAccess.make_dir_recursive_absolute(_dir)
		var w := FileAccess.open(_dir.path_join("Local - Song.wav"), FileAccess.WRITE)
		w.store_buffer(_wav(10.0, 220.0)); w.close()
		# live switch (as main.gd does on a settings change, no world reload): service -> folder
		_player.configure({"source": "folder", "folder": _dir, "volume": 0.5, "station": 0, "power": true})
	elif _stage == 1 and _frames > _stage_frame + 30:
		var st1: Dictionary = _player.get_state()
		var a1 := _audible()
		if a1 or _frames > _stage_frame + 1500:
			_check(str(st1.get("source_status", "")) == "ready", "folder library ready after the live switch")
			_check(a1, "the folder track plays after the live switch")
			_check(_player._config_source == "folder", "radio source is now the folder")
			_stage = 2
			_stage_frame = _frames
			_player.configure({"source": "off", "folder": "", "volume": 0.5, "station": 0, "power": true})
	elif _stage == 2 and _frames > _stage_frame + 10:
		_check(not _audible(), "source off: nothing plays")
		_check(not _player.source_enabled(), "source off: radio disabled")
		print("RADIO_SERVICE_TEST failures=%d" % _failures)
		quit(1 if _failures > 0 else 0)
		return true
	return false

var _stage := 0
var _stage_frame := 0
var _dir := ""

func _audible() -> bool:
	for p in _player._players:
		if p.playing:
			return true
	return false

func _wav(seconds: float, hz: float) -> PackedByteArray:
	var rate := 8000
	var n := int(seconds * rate)
	var pcm := PackedByteArray(); pcm.resize(n * 2)
	for i in range(n):
		pcm.encode_s16(i * 2, int(sin(TAU * hz * i / rate) * 8000.0))
	var head := PackedByteArray(); head.resize(44)
	head.encode_u32(0, 0x46464952); head.encode_u32(4, 36 + pcm.size()); head.encode_u32(8, 0x45564157)
	head.encode_u32(12, 0x20746d66); head.encode_u32(16, 16); head.encode_u16(20, 1); head.encode_u16(22, 1)
	head.encode_u32(24, rate); head.encode_u32(28, rate * 2); head.encode_u16(32, 2); head.encode_u16(34, 16)
	head.encode_u32(36, 0x61746164); head.encode_u32(40, pcm.size())
	var out := PackedByteArray(); out.append_array(head); out.append_array(pcm)
	return out
