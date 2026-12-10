extends SceneTree
# Headless check of the radio's speaker profiles on the real Radio bus (owner 2026-12-11: "HiFi should be 1:1 the sound file inside the
# cockpit"): with the HiFi profile every filter effect is DISABLED and a known signal pushed into the bus comes out sample-exact; with
# another profile it does not (the sabotage that proves the comparison can fail); swapping the part changes the bus EQ; outside the
# cockpit the muffling low-pass is on, the car's profile off; "Car speaker sound" off = flat.
#   godot --headless --path game --script res://scripts/radio_hifi_test.gd
var _player: Node
var _stub: Object
var _gen: AudioStreamGeneratorPlayback
var _cap: AudioEffectCapture
var _frames := 0
var _failures := 0
var _profiles: Dictionary = {}
var _signal: PackedVector2Array
var _stage := 0
var _wait := 0

func _check(ok: bool, what: String) -> void:
	print("%s  %s" % ["ok  " if ok else "FAIL", what])
	if not ok:
		_failures += 1

func _initialize() -> void:
	var f := FileAccess.open("user://radio_credentials.cfg", FileAccess.WRITE)
	f.store_string("api_key = x\n")
	f.close()
	var d = JSON.parse_string(FileAccess.get_file_as_string("res://../data/vehicles/car_speakers.json"))
	_profiles = d["profiles"]
	var gs := GDScript.new()
	gs.source_code = "extends Node\nvar active_name := \"cockpit\"\n"
	gs.reload()
	_stub = gs.new()
	root.add_child(_stub)
	_player = load("res://scripts/radio_player.gd").new()
	_player.camera_director = _stub
	root.add_child(_player)

func _profile(key: String) -> Dictionary:
	var p: Dictionary = _profiles[key]
	return {"highpass_hz": float(p.get("highpass_hz", 0.0)), "lowpass_hz": float(p.get("lowpass_hz", 0.0)), "gain_db": float(p.get("gain_db", 0.0)),
		"eq_db": PackedFloat32Array(p.get("eq_db", [0, 0, 0, 0, 0, 0])), "muted": false}

func _effects() -> Array:
	var bus: int = _player._bus
	return [AudioServer.is_bus_effect_enabled(bus, 0), AudioServer.is_bus_effect_enabled(bus, 1), AudioServer.is_bus_effect_enabled(bus, 2)]

# pushes the known signal, returns the captured copy aligned to it (or an empty array)
func _begin_capture() -> void:
	_signal = PackedVector2Array()
	var rng := RandomNumberGenerator.new()
	rng.seed = 7
	for i in range(6000):
		_signal.append(Vector2(rng.randf_range(-0.5, 0.5), rng.randf_range(-0.5, 0.5)))
	_cap.clear_buffer()
	_gen.push_buffer(_signal)

func _captured() -> PackedVector2Array:
	return _cap.get_buffer(_cap.get_frames_available())

func _compare(got: PackedVector2Array) -> float:
	# the capture may start a few frames late: find the first sample that matches the signal's start
	var best := 1e9
	print("captured frames ", got.size())
	for off in range(0, maxi(0, mini(got.size() - 2100, 4000))):
		var e := 0.0
		for k in range(0, 2000):
			e = maxf(e, (got[off + k] - _signal[k]).abs().x)
			e = maxf(e, (got[off + k] - _signal[k]).abs().y)
		best = minf(best, e)
	return best

func _process(_delta: float) -> bool:
	_frames += 1
	if _frames == 2:
		# a generator player on the Radio bus (the radio itself stays silent), a capture effect at the end of the bus
		var bus: int = _player._bus
		var cap := AudioEffectCapture.new()
		cap.buffer_length = 0.5
		AudioServer.add_bus_effect(bus, cap)
		_cap = cap
		var gp := AudioStreamPlayer.new()
		var gen := AudioStreamGenerator.new()
		gen.mix_rate = AudioServer.get_mix_rate()
		gen.buffer_length = 0.5
		gp.stream = gen
		gp.bus = "Radio"
		root.add_child(gp)
		gp.play()
		_gen = gp.get_stream_playback()
		_player.speakers = _profile("audio_hifi")
		_player._apply_mix()
		_check(_effects() == [false, false, false], "HiFi inside the cockpit: every filter effect is disabled %s" % str(_effects()))
		_begin_capture()
		_wait = 0
		return false
	if _frames < 3:
		return false
	_wait += 1
	if _wait < 12:
		return false
	if _stage == 0:
		var got := _captured()
		var err := _compare(got)
		_check(got.size() > 4000 and err < 1e-6, "HiFi: the bus output equals the input sample for sample (%d frames, max error %f)" % [got.size(), err])
		_stage = 1
		_wait = 0
		_player.speakers = _profile("audio_boomy")
		_player._apply_mix()
		_check(_effects() == [true, true, true], "bass-heavy profile: high-pass, low-pass and EQ are on %s" % str(_effects()))
		_check(is_equal_approx(_player._eq.get_band_gain_db(0), 9.0) and is_equal_approx(_player._hp.cutoff_hz, 24.0), "its EQ and cut-off reached the bus effects")
		_begin_capture()
	elif _stage == 1:
		var err2 := _compare(_captured())
		_check(err2 > 0.01, "sabotage: another profile changes the signal (error %.3f), so the HiFi comparison can fail" % err2)
		_stage = 2
		# part swap: the premium set differs from the basic one on the bus
		_player.speakers = _profile("audio_basic")
		_player._apply_mix()
		var basic_hp: float = _player._hp.cutoff_hz
		var basic_eq4: float = _player._eq.get_band_gain_db(4)
		_player.speakers = _profile("audio_premium")
		_player._apply_mix()
		_check(_player._hp.cutoff_hz < basic_hp and _player._eq.get_band_gain_db(4) != basic_eq4, "swapping the audio part changes the bus EQ and the cut-off")
		# outside the cockpit: the muffling only
		_stub.active_name = "chase"
		_player._apply_mix()
		_check(_effects() == [false, true, false] and is_equal_approx(_player._lp.cutoff_hz, 800.0), "outside: only the 800 Hz muffling low-pass %s" % str(_effects()))
		_stub.active_name = "cockpit"
		# "Car speaker sound" off: flat
		_player.car_speakers_on = false
		_player._apply_mix()
		_check(_effects() == [false, false, false], "Car speaker sound off: flat")
		# no speakers: silent
		_player.car_speakers_on = true
		var none := _profile("audio_basic")
		none["muted"] = true
		_player.speakers = none
		_player._apply_mix()
		_check(AudioServer.is_bus_mute(_player._bus), "no audio system fitted: the radio bus is muted")
		print("RADIO_HIFI_TEST failures=%d" % _failures)
		quit(1 if _failures > 0 else 0)
		return true
	return false
