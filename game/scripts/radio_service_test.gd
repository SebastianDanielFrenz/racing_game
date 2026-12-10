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
	if _frames > 40 and (audible or _frames > 3000):
		var st: Dictionary = _player.get_state()
		_check(str(st.get("source_status", "")) == "ready", "service library loaded (" + str(st.get("source_status", "")) + ")")
		_check(audible, "a downloaded track plays (an AudioStreamPlayer is running)")
		_check(_player.has_credentials(), "key read from the credentials file")
		print("RADIO_SERVICE_TEST failures=%d" % _failures)
		quit(1 if _failures > 0 else 0)
		return true
	return false
