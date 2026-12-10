extends SceneTree
# Headless check of the radio's inside / outside mix on the real audio bus (owner 2026-12-11: "the outside sounds pretty much the
# same as inside"). White noise plays on the Radio bus; a spectrum analyzer on the bus end compares the band above 2 kHz and the total
# level with the camera in cockpit vs chase: outside must lose > 20 dB above 2 kHz.
#   godot --headless --path game --script res://scripts/radio_mix_test.gd -- --dir=<folder with a long noise .wav>
var _player: Node
var _frames := 0
var _failures := 0
var _dir := ""
var _stub: Object
var _an: AudioEffectSpectrumAnalyzerInstance
var _phase := 0
var _t := 0.0
var _res := {}

func _check(ok: bool, what: String) -> void:
	print("%s  %s" % ["ok  " if ok else "FAIL", what])
	if not ok:
		_failures += 1

func _initialize() -> void:
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--dir="): _dir = a.substr(6)
	var f := FileAccess.open("user://radio_credentials.cfg", FileAccess.WRITE)
	f.store_string("api_key = x\n")
	f.close()
	var gs := GDScript.new()
	gs.source_code = "extends Node\nvar active_name := \"cockpit\"\n"
	gs.reload()
	_stub = gs.new()
	root.add_child(_stub)
	_player = load("res://scripts/radio_player.gd").new()
	_player.camera_director = _stub
	root.add_child(_player)

func _band(lo: float, hi: float) -> float:
	var m: Vector2 = _an.get_magnitude_for_frequency_range(lo, hi)
	return linear_to_db(maxf((m.x + m.y) * 0.5, 1e-9))

func _process(delta: float) -> bool:
	_frames += 1
	_t += delta
	if _frames == 2:
		_player.configure({"source": "folder", "folder": _dir, "volume": 1.0, "station": 0, "power": true})
	if _frames == 3:
		var bus := AudioServer.get_bus_index("Radio")
		var an := AudioEffectSpectrumAnalyzer.new()
		an.buffer_length = 0.3
		AudioServer.add_bus_effect(bus, an)
		_an = AudioServer.get_bus_effect_instance(bus, AudioServer.get_bus_effect_count(bus) - 1)
	var bus_i := AudioServer.get_bus_index("Radio")
	if _phase == 0 and _t > 4.0:
		# cockpit (inside): settle then measure
		_phase = 1
		_t = 0.0
		_stub.active_name = "cockpit"
	elif _phase == 1 and _t > 1.5:
		_res["in_hi"] = _band(2000, 8000); _res["in_lo"] = _band(100, 500)
		_res["in_vol"] = AudioServer.get_bus_volume_db(bus_i)
		_res["in_cut"] = [_player._hp.cutoff_hz, _player._lp.cutoff_hz]
		_phase = 2; _t = 0.0
		_stub.active_name = "chase"
	elif _phase == 2 and _t > 1.5:
		_res["out_hi"] = _band(2000, 8000); _res["out_lo"] = _band(100, 500)
		_res["out_vol"] = AudioServer.get_bus_volume_db(bus_i)
		_res["out_cut"] = [_player._hp.cutoff_hz, _player._lp.cutoff_hz]
		print("RADIO_MIX ", _res)
		# the analyzer sits before the bus fader: add the bus volume to get what is heard
		var hi_loss: float = (float(_res["in_hi"]) + float(_res["in_vol"])) - (float(_res["out_hi"]) + float(_res["out_vol"]))
		var lo_loss: float = (float(_res["in_lo"]) + float(_res["in_vol"])) - (float(_res["out_lo"]) + float(_res["out_vol"]))
		_check(hi_loss > 60.0, "outside loses > 60 dB above 2 kHz (%.1f dB; the old 6 dB/oct filter gave ~35)" % hi_loss)
		_check(lo_loss > 10.0, "outside is clearly quieter in the 100-500 Hz band too (%.1f dB)" % lo_loss)
		_check(float(_res["out_cut"][1]) < 1000.0 and float(_res["in_cut"][1]) > 15000.0, "low-pass on outside only")
		print("RADIO_MIX_TEST failures=%d" % _failures)
		quit(1 if _failures > 0 else 0)
		return true
	if _t > 40.0:
		print("RADIO_MIX_TEST timeout"); quit(2); return true
	return false
