extends SceneTree
# Headless audibility check of the radio against real audio files (owner report 2026-12-11: titles flashed, nothing played):
#   godot --headless --path game --script res://scripts/radio_audible_test.gd -- --mode=folder --dir=<media dir>
#   godot --headless --path game --script res://scripts/radio_audible_test.gd -- --mode=service --url=http://127.0.0.1:PORT [--expect=gate]
# Passes when the "Radio" bus peak meter rises above silence (folder / service with real files) or, with --expect=gate (the
# service answers file requests with a login page), when the radio gives up with the "key rejected" hint after at most 3 tries.
var _player: Node
var _frames := 0
var _failures := 0
var _mode := "folder"
var _dir := ""
var _url := ""
var _expect := ""
var _wait := 0.0 # --wait=S: keep running S seconds and require that the radio moved on to a second track (end-of-track path)
var _peak := -200.0
var _hints: Array = []
var _t0 := 0.0

func _check(ok: bool, what: String) -> void:
	print("%s  %s" % ["ok  " if ok else "FAIL", what])
	if not ok:
		_failures += 1

func _initialize() -> void:
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--mode="): _mode = a.substr(7)
		elif a.begins_with("--dir="): _dir = a.substr(6)
		elif a.begins_with("--url="): _url = a.substr(6)
		elif a.begins_with("--expect="): _expect = a.substr(9)
		elif a.begins_with("--wait="): _wait = float(a.substr(7))
	var f := FileAccess.open("user://radio_credentials.cfg", FileAccess.WRITE)
	f.store_string("api_key = FAKEKEY-123\n")
	f.close()
	DirAccess.remove_absolute(OS.get_user_data_dir().path_join("radio_library_cache.json"))
	_player = load("res://scripts/radio_player.gd").new()
	root.add_child(_player)
	_player.now_playing.connect(func(text: String, _s: float): _hints.append(text))

func _process(delta: float) -> bool:
	_frames += 1
	_t0 += delta
	if _frames == 2:
		_player.configure({"source": _mode, "folder": _dir, "service_url": _url, "volume": 1.0, "station": 0, "power": true})
	var bus := AudioServer.get_bus_index("Radio")
	if bus >= 0:
		_peak = maxf(_peak, maxf(AudioServer.get_bus_peak_volume_left_db(bus, 0), AudioServer.get_bus_peak_volume_right_db(bus, 0)))
	var started: int = int(_player.get_state().get("tracks_started", 0))
	if _expect == "gate":
		if _hints.has("Radio: key rejected") or _t0 > 25.0:
			_check(_hints.has("Radio: key rejected"), "the radio gives up with the 'key rejected' hint (hints: %s)" % str(_hints))
			_check(started <= 3, "no skip storm: %d tracks picked" % started)
			_check(_peak < -60.0, "silent (peak %.1f dB)" % _peak)
			print("RADIO_AUDIBLE failures=%d" % _failures)
			quit(1 if _failures > 0 else 0)
			return true
	elif _wait > 0.0:
		if _t0 > _wait:
			_check(_peak > -50.0, "audible (peak %.1f dB)" % _peak)
			_check(started >= 2, "moved on to a second track after the first ended (%d picked)" % started)
			print("RADIO_AUDIBLE failures=%d" % _failures)
			quit(1 if _failures > 0 else 0)
			return true
	elif _peak > -50.0 or _t0 > 25.0:
		_check(_peak > -50.0, "the Radio bus is audible (peak %.1f dB, %d tracks picked, hints %s)" % [_peak, started, str(_hints)])
		_check(started <= 4, "no skip storm: %d tracks picked in %.1f s" % [started, _t0])
		print("RADIO_AUDIBLE failures=%d" % _failures)
		quit(1 if _failures > 0 else 0)
		return true
	return false
