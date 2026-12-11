extends Node
# In-car radio, Godot side (docs/radio_plan.md). Everything that DECIDES lives in rg_core (rg::Radio via RgRadio): mood, stations,
# track choice, crossfade and duck decisions, the cabin mix. This node only
#   - fills the telemetry each frame and hands the returned commands to the players,
#   - fetches (service: HTTPRequest with the X-API-Key header; folder: FileAccess) and decodes mp3 / ogg / wav,
#   - runs two AudioStreamPlayers for the crossfade and an audio bus "Radio" with the high-/low-pass the core asks for.
# The music source comes from settings only (radio.source / radio.folder / radio.service_url) and is applied by
# configure() when a world loads, never while driving. Nothing is ever reported to the music service (owner 2026-12-10).
# The API key is read from <user dir>/radio_credentials.cfg ("api_key=..."), kept in memory, sent only as a header and
# never printed: every log line goes through _log() (RgRadio.log_safe).

signal now_playing(text: String, seconds: float)

const BUS_NAME := "Radio"
const CACHE_FILE := "user://radio_library_cache.json"
const CREDENTIALS_FILE := "user://radio_credentials.cfg"
const CONNECT_TIMEOUT_S := 5.0
const MAX_TRACK_BYTES := 96 * 1024 * 1024

var simulation: Node           # RgSimulation
var sky_controller: Node       # sky_controller.gd (sky.get_state())
var camera_director: Node      # camera_director.gd (active_name)
var vehicle_name := "car_hyper"
var speakers: Dictionary = {}          # the car's speaker character (RgGarage.prepare_drive()["speakers"]; {} = flat)
var car_speakers_on := true            # setting audio.radio_car_speakers
var speed_volume_on := false           # setting audio.radio_speed_volume
var speed_volume_amount := 0.5         # setting audio.radio_speed_volume_amount: 1 = 15 dB quieter at a standstill
const SPEED_VOLUME_FULL_MPS := 160.0 / 3.6  # the radio reaches its set volume here
const SPEED_VOLUME_RANGE_DB := 15.0
const SPEED_VOLUME_TAU_S := 1.5        # smoothing of the speed the ramp follows (no pumping on bumps or shifts)
var _speed_volume_mps := 0.0
var master_volume := 1.0       # audio.master_volume
var paused := false

var radio: RefCounted          # RgRadio
var _data_dir := ""
var _api_key := ""
var _base_url := ""
var _bus := -1
var _eq: AudioEffectEQ6
var _hp: AudioEffectHighPassFilter
var _lp: AudioEffectLowPassFilter
var _players: Array[AudioStreamPlayer] = []
var _fades: Array[float] = [0.0, 0.0]      # per player: current fade 0..1
var _fade_targets: Array[float] = [0.0, 0.0]
var _fade_rates: Array[float] = [1.0, 1.0]  # per second
var _track_gain: Array[float] = [1.0, 1.0]  # linear
var _active := 0
var _http_library: HTTPRequest
var _http_track: HTTPRequest
var _pending_play := {}
var _clock := 0.0
var _last_yaw := 0.0
var _have_yaw := false
var _yaw_rate := 0.0
var _redline_rpm := 7000.0
var _config_source := "off"
var _last_end_check := 0.0

var _last_settings: Dictionary = {}
var _key_mtime := 0
var _key_check := 0.0

func _ready() -> void:
	process_mode = Node.PROCESS_MODE_ALWAYS   # keeps playing in the pause menu (the core lowers it by 10 dB)
	process_priority = -500
	_load_loudness_cache()
	radio = ClassDB.instantiate("RgRadio") if ClassDB.class_exists("RgRadio") else null
	if radio == null:
		push_warning("radio: RgRadio is not in this build")
		set_process(false)
		return
	_data_dir = ProjectSettings.globalize_path("res://../data").simplify_path()
	var err: String = radio.initialize(_data_dir)
	if err != "":
		push_warning("radio: %s" % err)
		radio = null
		set_process(false)
		return
	_load_history()
	_setup_audio()
	_http_library = HTTPRequest.new()
	_http_library.timeout = 30.0
	_http_library.accept_gzip = true
	add_child(_http_library)
	_http_library.request_completed.connect(_on_library_response)
	_http_track = HTTPRequest.new()
	_http_track.timeout = 60.0
	_http_track.body_size_limit = MAX_TRACK_BYTES
	add_child(_http_track)
	_http_track.request_completed.connect(_on_track_response)

func _setup_audio() -> void:
	_bus = AudioServer.get_bus_index(BUS_NAME)
	if _bus < 0:
		AudioServer.add_bus()
		_bus = AudioServer.bus_count - 1
		AudioServer.set_bus_name(_bus, BUS_NAME)
		AudioServer.set_bus_send(_bus, "Master")
		_hp = AudioEffectHighPassFilter.new()
		_lp = AudioEffectLowPassFilter.new()
		# the filters default to 6 dB per octave, which hardly muffles music: the car speaker character (high-pass) 12 dB, the
		# outside muffling (low-pass) 24 dB per octave
		_hp.db = AudioEffectFilter.FILTER_12DB
		_lp.db = AudioEffectFilter.FILTER_24DB
		_hp.cutoff_hz = 20.0
		_lp.cutoff_hz = 20000.0
		_eq = AudioEffectEQ6.new()
		AudioServer.add_bus_effect(_bus, _hp)
		AudioServer.add_bus_effect(_bus, _lp)
		AudioServer.add_bus_effect(_bus, _eq)
	else:
		_hp = AudioServer.get_bus_effect(_bus, 0)
		_lp = AudioServer.get_bus_effect(_bus, 1)
		_eq = AudioServer.get_bus_effect(_bus, 2)
	# every effect starts bypassed: a profile that changes nothing (HiFi, "Car speaker sound" off) must leave the signal untouched
	for i in range(3):
		AudioServer.set_bus_effect_enabled(_bus, i, false)
	for i in range(2):
		var p := AudioStreamPlayer.new()
		p.bus = BUS_NAME
		p.process_mode = Node.PROCESS_MODE_ALWAYS
		add_child(p)
		p.finished.connect(_on_player_finished.bind(i))
		_players.append(p)

# --- world lifecycle -------------------------------------------------------------------------------------------------------
# Called when a world has loaded: reads the settings (source, folder, service URL, volume, last station, power).
# Also called again while the world runs when the source / folder / URL setting changes (live, no reload): the current track
# stops, the library is rebuilt in the background (folder scan: worker thread in RgRadio; service: HTTPRequest) and the radio
# resumes on the station and power state it had.
func configure(settings: Dictionary) -> void:
	if radio == null:
		return
	_last_settings = settings.duplicate()
	stop_all()
	_config_source = str(settings.get("source", "off"))
	radio.set_volume(float(settings.get("volume", 0.7)))
	_api_key = _read_key()
	_key_mtime = _key_file_mtime()
	_base_url = str(settings.get("service_url", "")).strip_edges().rstrip("/")
	match _config_source:
		"folder":
			var folder := str(settings.get("folder", "")).strip_edges()
			if folder == "":
				radio.set_source_unavailable()
			else:
				radio.set_source_folder(folder)
		"service":
			if _base_url == "" or _api_key == "":
				radio.set_source_unavailable()
				_log("radio: service needs a URL and a key in radio_credentials.cfg")
			else:
				_load_cached_library()
				_fetch_library()
		_:
			radio.set_source_off()
	radio.select_station(int(settings.get("station", 0)))
	radio.set_power(bool(settings.get("power", false)) and _config_source != "off")

func shutdown_world() -> void:
	stop_all()
	if radio != null:
		radio.set_power(false)
		radio.set_source_off()

func stop_all() -> void:
	if _http_track != null:
		_http_track.cancel_request()
	if _http_library != null:
		_http_library.cancel_request()
	for p in _players:
		p.stop()
		p.stream = null
	_fades = [0.0, 0.0]
	_fade_targets = [0.0, 0.0]
	_pending_play = {}
	_opus = [null, null]
	_measuring = {}

func source_enabled() -> bool:
	return radio != null and _config_source != "off"

func _key_file_mtime() -> int:
	return FileAccess.get_modified_time(CREDENTIALS_FILE) if FileAccess.file_exists(CREDENTIALS_FILE) else 0

# The credentials file is re-read when it changes (checked twice a second while the service is the source).
func _watch_credentials(delta: float) -> void:
	if _config_source != "service":
		return
	_key_check -= delta
	if _key_check > 0.0:
		return
	_key_check = 0.5
	var m := _key_file_mtime()
	if m != _key_mtime:
		_key_mtime = m
		if _read_key() != _api_key and not _last_settings.is_empty():
			_log("radio: credentials changed, reloading the service")
			configure(_last_settings)

func _read_key() -> String:
	if not FileAccess.file_exists(CREDENTIALS_FILE):
		return ""
	var creds: Dictionary = RgRadio.parse_credentials(FileAccess.get_file_as_string(CREDENTIALS_FILE))
	return str(creds.get("api_key", "")) if bool(creds.get("has_key", false)) else ""

func has_credentials() -> bool:
	return _read_key() != ""

func _log(line: String) -> void:
	print(RgRadio.log_safe(line, _api_key))

# --- service library -------------------------------------------------------------------------------------------------------
func _headers() -> PackedStringArray:
	return PackedStringArray(["X-API-Key: %s" % _api_key, "Accept: application/json"])

func _load_cached_library() -> void:
	# a cached copy makes the start fast; the fetch below replaces it
	if FileAccess.file_exists(CACHE_FILE):
		radio.set_source_service_library(FileAccess.get_file_as_string(CACHE_FILE))
	else:
		radio.set_source_service_pending()

func _fetch_library() -> void:
	_http_library.timeout = CONNECT_TIMEOUT_S * 6.0
	var rc := _http_library.request(_base_url + "/api/music/library", _headers())
	if rc != OK:
		_log("radio: library request failed (%d)" % rc)

func _on_library_response(result: int, code: int, _headers_in: PackedStringArray, body: PackedByteArray) -> void:
	if result != HTTPRequest.RESULT_SUCCESS or code != 200:
		_log("radio: library %s (http %d)" % ["failed" if result != HTTPRequest.RESULT_SUCCESS else "refused", code])
		if str(radio.get_state(_clock).get("source_status", "")) != "ready":
			radio.set_source_unavailable()
		return
	var text := body.get_string_from_utf8()
	radio.set_source_service_library(text)
	var st: Dictionary = radio.get_state(_clock)
	if str(st.get("source_status", "")) == "ready":
		var f := FileAccess.open(CACHE_FILE, FileAccess.WRITE)
		if f != null:
			f.store_string(text)
		_log("radio: library loaded")
	else:
		_log("radio: library unusable (%s)" % str(st.get("source_error", "")))

# --- frame -----------------------------------------------------------------------------------------------------------------
var _logged_mood := ""
# Owner 2026-12-10 ("make sure you can extract them easily"): every mood event also goes to user://radio_mood_log.csv, one
# row per event, flushed at once, appended across runs (session = the start time of this run). Read it with
# tools/radio_mood_log.ps1 or any spreadsheet. Rows: a "switch" changed the mood; a "candidate" row is the rules pointing
# somewhere new while the entry/hold times still hold the old mood.
const MOOD_CSV := "user://radio_mood_log.csv"
const MOOD_CSV_HEADER := "time,event,t_s,mood,candidate,speed_kph,speed_rel,aggression,drift_share,drift_linked,road,limit_kph,urban,night,weather,idle,station,track,session"
var _mood_csv: FileAccess
var _logged_session := Time.get_datetime_string_from_system()
var _now_playing_text := ""
var _pick_meta := ""   # genre and bpm of the track picked last, for the mood CSV

# Played-recently memory across restarts (owner 2026-12-11: the same song every start). Local file only, never sent anywhere.
const HISTORY_PATH := "user://radio_history.json"
func _load_history() -> void:
	var entries: Array = []
	if FileAccess.file_exists(HISTORY_PATH):
		var parsed = JSON.parse_string(FileAccess.get_file_as_string(HISTORY_PATH))
		if parsed is Array:
			for e in parsed:
				if e is Dictionary and e.has("ref") and e.has("t"):
					entries.append({"ref": str(e["ref"]), "t": float(e["t"])})
	radio.set_history(entries, Time.get_unix_time_from_system())

func _save_history() -> void:
	var f := FileAccess.open(HISTORY_PATH, FileAccess.WRITE)
	if f != null:
		f.store_string(JSON.stringify(radio.get_history()))
		f.close()

func _mood_csv_row(fields: Array) -> void:
	if _mood_csv == null:
		var fresh := not FileAccess.file_exists(MOOD_CSV)
		_mood_csv = FileAccess.open(MOOD_CSV, FileAccess.READ_WRITE if not fresh else FileAccess.WRITE)
		if _mood_csv == null:
			return
		_mood_csv.seek_end()
		if fresh:
			_mood_csv.store_line(MOOD_CSV_HEADER)
	var cells := PackedStringArray()
	for f in fields:
		var v := str(f)
		if v.contains(",") or v.contains("\"") or v.contains("\n"):
			v = "\"" + v.replace("\"", "\"\"").replace("\n", " ") + "\""
		cells.append(v)
	_mood_csv.store_line(",".join(cells))
	_mood_csv.flush()
var _logged_candidate := ""

# Owner 2026-12-10: Auto's mood switches go to the log, with the inputs behind them. A changed candidate (the rules' choice
# before the entry/hold times allow a switch) is logged too, so a switch that is held back is visible.
func _log_mood(t: Dictionary) -> void:
	var s: Dictionary = radio.get_state(_clock)
	var mood := str(s.get("mood", ""))
	var cand := str(s.get("mood_candidate", ""))
	if mood == _logged_mood and cand == _logged_candidate:
		return
	var what := "switch" if mood != _logged_mood else "candidate"
	_logged_mood = mood
	_logged_candidate = cand
	_mood_csv_row([Time.get_datetime_string_from_system(), what, "%.1f" % _clock, mood, cand, "%.1f" % float(s.get("speed_kph", 0.0)),
		"%.3f" % float(s.get("speed_rel", 0.0)), "%.3f" % float(s.get("aggression", 0.0)), "%.3f" % float(s.get("drift_share", 0.0)),
		str(int(s.get("drift_linked", 0))), ["unknown", "urban", "rural", "motorway"][clampi(int(t.get("road", 0)), 0, 3)],
		str(t.get("limit_kph", "")) + ("/" + str(t.get("highway", "")) if str(t.get("highway", "")) != "" else ""), str(s.get("urban", false)), str(s.get("night", false)), str(s.get("weather", false)),
		str(s.get("idle", false)), str(s.get("station_name", "")), _now_playing_text + (" [" + _pick_meta + "]" if _pick_meta != "" else ""), str(_logged_session)])
	print("RG_RADIO_MOOD %s t=%.1f mood=%s candidate=%s speed=%.0f km/h rel=%.2f aggr=%.2f drift=%.2f/%d road=%s urban=%s night=%s weather=%s idle=%s" % [
		what, _clock, mood, cand, float(s.get("speed_kph", 0.0)), float(s.get("speed_rel", 0.0)), float(s.get("aggression", 0.0)),
		float(s.get("drift_share", 0.0)), int(s.get("drift_linked", 0)), ["unknown", "urban", "rural", "motorway"][clampi(int(t.get("road", 0)), 0, 3)], str(s.get("urban", false)),
		str(s.get("night", false)), str(s.get("weather", false)), str(s.get("idle", false))])

func _process(delta: float) -> void:
	if radio == null:
		return
	_clock += delta
	_watch_credentials(delta)
	var tel_now: Dictionary = _telemetry(delta)
	var commands: Array = radio.tick(tel_now, _drive_input())
	_log_mood(tel_now)
	for c in commands:
		_run_command(c)
	_poll_measure()
	_pump_opus(0)
	_pump_opus(1)
	_update_fades(delta)
	_apply_mix()
	_watch_track_end()

func _telemetry(delta: float) -> Dictionary:
	var t := {"t": _clock}
	if simulation == null or not simulation.has_method("get_telemetry"):
		return t
	var tel: Dictionary = simulation.get_telemetry(vehicle_name)
	if not bool(tel.get("valid", false)):
		return t
	t["speed_mps"] = float(tel.get("speedo_mps", 0.0))
	_speed_volume_mps += (absf(float(t["speed_mps"])) - _speed_volume_mps) * clampf(delta / SPEED_VOLUME_TAU_S, 0.0, 1.0)
	t["lat_g"] = float(tel.get("accel_lat_g", 0.0))
	t["long_g"] = float(tel.get("accel_long_g", 0.0))
	var raw: Dictionary = tel.get("raw", {})
	t["throttle"] = float(raw.get("throttle", 0.0))
	t["brake"] = float(raw.get("brake", 0.0))
	var slip := 0.0
	var count := 0
	for w in tel.get("wheels", []):
		var wn := str(w.get("name", "")).to_lower()
		if wn.begins_with("r") or wn.contains("rear"):
			slip += absf(float(w.get("slip_angle_deg", 0.0)))
			count += 1
	t["rear_slip_deg"] = slip / float(count) if count > 0 else 0.0
	t["yaw_rate"] = _read_yaw_rate(delta)
	if simulation.has_method("get_vehicle_speed_limit"):
		var limit: Dictionary = simulation.get_vehicle_speed_limit(vehicle_name)
		var kind := 0
		match str(limit.get("kind", "unknown")):
			"numeric": kind = 1
			"unrestricted": kind = 2
		var info: Dictionary = radio.road_from_osm(int(limit.get("highway_rank", -1)), kind, float(limit.get("kph", 0.0)))
		t["road"] = int(info.get("road", 0))
		t["urban"] = bool(info.get("urban", false))
		t["limit_kph"] = ("none" if kind == 2 else ("%.0f" % float(limit.get("kph", 0.0)) if kind == 1 else "?"))
		t["highway"] = str(limit.get("highway", ""))
	if sky_controller != null and sky_controller.get("sky") != null:
		t["sun_deg"] = float(sky_controller.sky.get_state().get("sun_elevation_deg", 45.0))
	if simulation.has_method("get_weather_state"):
		var w: Dictionary = simulation.get_weather_state()
		t["rain"] = float(w.get("precip_mm_h", 0.0)) > 0.1
		t["fog"] = float(w.get("visibility_m", 20000.0)) < 1000.0
	var g: Dictionary = {}
	if simulation.has_method("get_vehicle_gauge_info"):
		g = simulation.get_vehicle_gauge_info(vehicle_name)
	if float(g.get("limiter_rpm", 0.0)) > 0.0:
		_redline_rpm = float(g["limiter_rpm"])
	t["rpm"] = float(tel.get("rpm", 0.0))
	t["engine_load"] = float(tel.get("engine_load", 0.0))
	return t

func _read_yaw_rate(delta: float) -> float:
	# the heading change of the chassis between two frames (the pose is the one the camera rigs use)
	var pose: Dictionary = simulation.get_chassis_session_pose() if simulation.has_method("get_chassis_session_pose") else {}
	if not pose.has("yaw_deg"):
		return _yaw_rate
	var yaw := deg_to_rad(float(pose["yaw_deg"]))
	if _have_yaw and delta > 0.0001:
		_yaw_rate = wrapf(yaw - _last_yaw, -PI, PI) / delta
	_last_yaw = yaw
	_have_yaw = true
	return _yaw_rate

func _drive_input() -> Dictionary:
	var load_v := 0.0
	var rpm_frac := 0.0
	if simulation != null and simulation.has_method("get_telemetry"):
		var tel: Dictionary = simulation.get_telemetry(vehicle_name)
		load_v = float(tel.get("engine_load", 0.0))
		rpm_frac = float(tel.get("rpm", 0.0)) / maxf(_redline_rpm, 1.0)
	var horn := false
	if simulation != null and simulation.has_method("get_control"):
		horn = float(simulation.get_control("cabin.horn")) > 0.5
	return {"engine_load": load_v, "rpm_frac": rpm_frac, "horn": horn, "paused": paused}

# --- commands --------------------------------------------------------------------------------------------------------------
func _run_command(c: Dictionary) -> void:
	match str(c.get("kind", "")):
		"play":
			_log("RG_RADIO_PICK " + str(c.get("pick_log", "")))
			_pick_meta = "%s %d bpm" % [str(c.get("genre", "?")), int(c.get("bpm", 0.0))]
			_save_history()
			_start_track(c)
		"fade_out":
			_fade_out_active(float(c.get("fade_s", 2.5)))
		"show":
			pass # the title is shown when the track really starts (_play_bytes), not when it is picked
		"stop":
			stop_all()

func _fade_out_active(seconds: float) -> void:
	_fade_targets[_active] = 0.0
	_fade_rates[_active] = 1.0 / maxf(seconds, 0.05)

func _start_track(c: Dictionary) -> void:
	_measuring = {}
	_pending_play = c
	var ref := str(c.get("ref", ""))
	if _config_source == "service":
		_http_track.cancel_request()
		var rc := _http_track.request(_base_url + ref, _headers())
		if rc != OK:
			_pending_play = {}
			_track_failed(FAIL_FETCH, "request error %d" % rc, 0, 0, "")
	else:
		var bytes := FileAccess.get_file_as_bytes(ref)
		if bytes.is_empty():
			_pending_play = {}
			_track_failed(FAIL_FETCH, "cannot read the file", 0, 0, ref.get_extension().to_lower())
			return
		_play_bytes(bytes, ref, c)

func _on_track_response(result: int, code: int, _h: PackedStringArray, body: PackedByteArray) -> void:
	var c := _pending_play
	_pending_play = {}
	if c.is_empty():
		return
	var fmt := _guess_name(str(c.get("ref", ""))).get_extension().to_lower()
	if result != HTTPRequest.RESULT_SUCCESS or code != 200 or body.is_empty():
		var reason := FAIL_AUTH if code == 401 or code == 403 else FAIL_FETCH
		_track_failed(reason, "http result %d" % result, code, body.size(), fmt)
		return
	_play_bytes(body, _guess_name(str(c.get("ref", ""))), c)

# "/api/media/file?root=a&path=b%2Fsong.mp3" -> "b/song.mp3"; a plain path stays as it is
func _guess_name(ref: String) -> String:
	var q := ref.find("path=")
	if q >= 0:
		var rest := ref.substr(q + 5)
		var amp := rest.find("&")
		if amp >= 0:
			rest = rest.substr(0, amp)
		return rest.uri_decode()
	return ref

func _play_bytes(bytes: PackedByteArray, name: String, c: Dictionary) -> void:
	var fmt := name.get_extension().to_lower()
	# an HTML page instead of audio = the login page of the gate (key rejected / redirected)
	if looks_like_html(bytes):
		_track_failed(FAIL_AUTH, "got a web page, not audio", 200, bytes.size(), fmt)
		return
	# the container is read from the bytes, never from the extension (a service .mka is an Ogg Opus remux)
	var sniffed := RgOpusDecoder.sniff(bytes)
	var opus: RgOpusDecoder = null
	var stream: AudioStream = null
	if sniffed == "opus":
		opus = RgOpusDecoder.new()
		var oerr := opus.open(bytes)
		if oerr != "":
			_track_failed(FAIL_FORMAT, oerr, 200, bytes.size(), sniffed)
			return
		var gen := AudioStreamGenerator.new()
		gen.mix_rate = float(opus.get_sample_rate())
		gen.buffer_length = 0.5
		stream = gen
	elif sniffed == "html":
		_track_failed(FAIL_AUTH, "got a web page, not audio", 200, bytes.size(), sniffed)
		return
	elif RgOpusDecoder.is_playable_format(sniffed) or sniffed == "unknown":
		# unknown leading bytes (e.g. an MP3 without a tag): fall back to the extension
		stream = decode_audio(bytes, "x." + {"ogg_vorbis": "ogg", "mp3": "mp3", "wav": "wav"}.get(sniffed, fmt))
	if stream == null:
		_track_failed(FAIL_FORMAT, "cannot decode", 200, bytes.size(), sniffed)
		return
	fmt = sniffed
	_log("RG_RADIO track ok bytes=%d format=%s length_s=%.1f" % [bytes.size(), fmt, opus.get_length() if opus != null else stream.get_length()])
	# Levelling to the target loudness (data/radio/mood_queries.json): the service's measurement came with the pick; otherwise the
	# gain comes from the measurement cache, else the track is measured here (Opus and 16-bit WAV; the decoder of mp3 / ogg gives no
	# PCM, so those play at unity until measured - never a guessed gain).
	var key := _loudness_key(str(c.get("ref", "")), bytes.size())
	_measuring = {}
	if bool(c.get("gain_known", false)):
		_begin_playback(stream, opus, c, float(c.get("gain_db", 0.0)), fmt)
		return
	if _loud_cache.has(key):
		var e: Array = _loud_cache[key]
		_begin_playback(stream, opus, c, radio.loudness_gain_db(float(e[0]), float(e[1])), fmt)
		return
	var meter: RgLoudness = null
	if opus != null:
		meter = RgLoudness.new()
		meter.begin_opus(bytes)
	elif stream is AudioStreamWAV and stream.format == AudioStreamWAV.FORMAT_16_BITS:
		meter = RgLoudness.new()
		meter.begin_pcm16(stream.data, stream.mix_rate, stream.stereo)
	if meter == null:
		_log("RG_RADIO loudness not measurable for %s: unity gain" % fmt)
		_begin_playback(stream, opus, c, 0.0, fmt)
		return
	_measuring = {"meter": meter, "stream": stream, "opus": opus, "c": c, "key": key, "fmt": fmt, "t": _clock}

func _loudness_key(ref: String, size: int) -> String:
	var path := _guess_name(ref)
	var stamp := size
	if _config_source == "folder" and FileAccess.file_exists(path):
		stamp = FileAccess.get_modified_time(path)
	return "%s|%d" % [path, stamp]

var _measuring: Dictionary = {}
var _loud_cache: Dictionary = {}
const LOUD_CACHE_FILE := "user://radio_loudness_cache.json"

func _load_loudness_cache() -> void:
	if not FileAccess.file_exists(LOUD_CACHE_FILE):
		return
	var d = JSON.parse_string(FileAccess.get_file_as_string(LOUD_CACHE_FILE))
	if d is Dictionary:
		_loud_cache = d

func _save_loudness_cache() -> void:
	var f := FileAccess.open(LOUD_CACHE_FILE, FileAccess.WRITE)
	if f != null:
		f.store_string(JSON.stringify(_loud_cache))

func _poll_measure() -> void:
	if _measuring.is_empty():
		return
	var m: RgLoudness = _measuring["meter"]
	if not m.is_done():
		return
	var info := _measuring
	_measuring = {}
	var gain := 0.0
	if m.is_valid():
		gain = radio.loudness_gain_db(m.get_lufs(), m.get_headroom_db())
		_loud_cache[info["key"]] = [m.get_lufs(), m.get_headroom_db()]
		_save_loudness_cache()
		_log("RG_RADIO loudness %.1f LUFS, peak %.1f dBFS -> gain %.1f dB (%.2f s)" % [m.get_lufs(), -m.get_headroom_db(), gain, _clock - float(info["t"])])
	else:
		_log("RG_RADIO loudness not measurable (silence?): unity gain")
	_begin_playback(info["stream"], info["opus"], info["c"], gain, str(info["fmt"]))

func _begin_playback(stream: AudioStream, opus: RgOpusDecoder, c: Dictionary, gain_db: float, fmt: String) -> void:
	_started_at = _clock
	var text := str(c.get("now_playing", ""))
	_now_playing_text = text
	if text != "":
		now_playing.emit(text, 4.0)
	var next := 1 - _active
	_active = next
	var p := _players[next]
	p.stop()
	p.stream = stream
	_track_gain[next] = db_to_linear(gain_db)
	_fades[next] = 0.0
	_fade_targets[next] = 1.0
	_fade_rates[next] = 1.0 / maxf(float(c.get("fade_s", 2.5)), 0.05)
	p.volume_db = -80.0
	_opus[next] = opus
	p.play()
	if opus != null:
		_pump_opus(next)

const FAIL_FETCH := 0
const FAIL_AUTH := 1
const FAIL_FORMAT := 2
const FAIL_NO_AUDIO := 3
const FAIL_NAMES := ["fetch", "auth", "format", "no_audio"]
var _started_at := -100.0

# One RG_RADIO line per failed attempt (never the key or a query string: _log goes through RgRadio.log_safe); the core backs
# off (gap between attempts, give up after 3 in a row) and returns the short HUD hint when it gives up.
func _track_failed(reason: int, why: String, http: int, bytes: int, fmt: String) -> void:
	_log("RG_RADIO track failed reason=%s (%s) http=%d bytes=%d format=%s" % [FAIL_NAMES[reason], why, http, bytes, fmt])
	var hint: String = radio.on_track_failed(reason)
	if hint != "":
		now_playing.emit(hint, 4.0)

static func looks_like_html(bytes: PackedByteArray) -> bool:
	var head := bytes.slice(0, mini(bytes.size(), 64)).get_string_from_utf8().strip_edges().to_lower()
	return head.begins_with("<!doctype") or head.begins_with("<html") or head.begins_with("<?xml") or head.begins_with("{")

# mp3 / ogg / wav bytes -> AudioStream (null when the format is unknown or broken)
static func decode_audio(bytes: PackedByteArray, name: String) -> AudioStream:
	match name.get_extension().to_lower():
		"mp3":
			var s := AudioStreamMP3.new()
			s.data = bytes
			# an MP3 stream accepts any bytes; garbage has no length (and would finish at once)
			return s if s.get_length() > 0.2 else null
		"ogg":
			return AudioStreamOggVorbis.load_from_buffer(bytes)
		"wav":
			return _decode_wav(bytes)
	return null

# PCM 8/16 bit WAV
static func _decode_wav(b: PackedByteArray) -> AudioStreamWAV:
	if b.size() < 44 or b.slice(0, 4).get_string_from_ascii() != "RIFF" or b.slice(8, 12).get_string_from_ascii() != "WAVE":
		return null
	var pos := 12
	var channels := 2
	var rate := 44100
	var bits := 16
	var data := PackedByteArray()
	var fmt_ok := false
	while pos + 8 <= b.size():
		var id := b.slice(pos, pos + 4).get_string_from_ascii()
		var size := b.decode_u32(pos + 4)
		var body := pos + 8
		if id == "fmt " and body + 16 <= b.size():
			if b.decode_u16(body) != 1:
				return null
			channels = b.decode_u16(body + 2)
			rate = b.decode_u32(body + 4)
			bits = b.decode_u16(body + 14)
			fmt_ok = true
		elif id == "data":
			data = b.slice(body, mini(body + size, b.size()))
		pos = body + size + (size & 1)
	if not fmt_ok or data.is_empty() or (bits != 8 and bits != 16) or channels < 1 or channels > 2:
		return null
	var w := AudioStreamWAV.new()
	w.format = AudioStreamWAV.FORMAT_16_BITS if bits == 16 else AudioStreamWAV.FORMAT_8_BITS
	w.stereo = channels == 2
	w.mix_rate = rate
	w.data = data
	return w

# Opus tracks are decoded a few frames at a time into the player's AudioStreamGenerator (a 3-minute track never exists as PCM).
var _opus: Array = [null, null]

func _pump_opus(i: int) -> void:
	var dec: RgOpusDecoder = _opus[i]
	var p := _players[i]
	if dec == null or not p.playing:
		return
	var pb := p.get_stream_playback() as AudioStreamGeneratorPlayback
	if pb == null:
		return
	var n := pb.get_frames_available()
	if n > 0 and not dec.is_finished():
		pb.push_buffer(dec.read(n))
	elif dec.is_finished() and n >= int(p.stream.mix_rate * p.stream.buffer_length) - 64:
		# decoder done and the generator buffer drained: the track has ended
		_opus[i] = null
		p.stop()
		_on_player_finished(i)

func _opus_remaining(i: int) -> float:
	var dec: RgOpusDecoder = _opus[i]
	return dec.get_length() - dec.get_position() if dec != null else -1.0

func _on_player_finished(index: int) -> void:
	if index == _active and radio != null and _pending_play.is_empty():
		if _clock - _started_at < 1.5:
			# a stream that ends the moment it starts is not a track that was played
			_track_failed(FAIL_NO_AUDIO, "stream ended at once", 0, 0, "")
			return
		radio.on_track_ended()

# Folder tracks carry no duration: start the next one so that it crossfades over the tail of this one.
func _watch_track_end() -> void:
	var p := _players[_active]
	if not p.playing or p.stream == null:
		return
	var left := _opus_remaining(_active)
	var length := p.stream.get_length() if left < 0.0 else 1.0
	var remaining := length - p.get_playback_position() if left < 0.0 else left
	if length > 0.0 and remaining < 2.5 and _clock - _last_end_check > 1.0:
		_last_end_check = _clock
		if _config_source == "folder" and bool(radio.get_state(_clock).get("playing", false)):
			radio.on_track_ended()

func _update_fades(delta: float) -> void:
	for i in range(2):
		var target := _fade_targets[i]
		if _fades[i] < target:
			_fades[i] = minf(target, _fades[i] + _fade_rates[i] * delta)
		elif _fades[i] > target:
			_fades[i] = maxf(target, _fades[i] - _fade_rates[i] * delta)
		var p := _players[i]
		if p.playing:
			# equal power crossfade
			var amp := sin(_fades[i] * PI * 0.5) * _track_gain[i]
			p.volume_db = linear_to_db(maxf(amp, 0.0001))
			if _fades[i] <= 0.0 and target <= 0.0:
				p.stop()

func _apply_mix() -> void:
	if _bus < 0:
		return
	var listener := {"inside_cabin": _inside_cabin()}
	if car_speakers_on and not speakers.is_empty():
		listener["car_highpass_hz"] = float(speakers.get("highpass_hz", 0.0))
		listener["car_lowpass_hz"] = float(speakers.get("lowpass_hz", 0.0))
		listener["car_gain_db"] = float(speakers.get("gain_db", 0.0))
		listener["car_eq_db"] = speakers.get("eq_db", PackedFloat32Array())
		listener["car_muted"] = bool(speakers.get("muted", false))
	var m: Dictionary = radio.get_mix(listener, paused, master_volume)
	var gain := float(m.get("gain", 0.0)) * speed_volume_factor(_speed_volume_mps)
	AudioServer.set_bus_volume_db(_bus, linear_to_db(maxf(gain, 0.0001)))
	AudioServer.set_bus_mute(_bus, gain <= 0.0)
	var hp := float(m.get("highpass_hz", 0.0))
	var lp := float(m.get("lowpass_hz", 0.0))
	# A stage that has nothing to do is DISABLED on the bus, not set to 20 Hz / 20 kHz: with the HiFi profile (all zero) the signal
	# passes untouched. Enabling is only changed on a change (set_bus_effect_enabled resets the effect's state).
	var eq: PackedFloat32Array = m.get("eq_db", PackedFloat32Array())
	var eq_on := false
	for i in range(mini(eq.size(), 6)):
		_eq.set_band_gain_db(i, eq[i])
		eq_on = eq_on or absf(eq[i]) > 0.0
	_set_effect(0, hp > 0.0)
	_set_effect(1, lp > 0.0)
	_set_effect(2, eq_on)
	if hp > 0.0:
		_hp.cutoff_hz = hp
	if lp > 0.0:
		_lp.cutoff_hz = lp

# Speed-dependent volume: 1 at or above SPEED_VOLUME_FULL_MPS, down to -amount*15 dB at a standstill, linear in dB with speed.
func speed_volume_factor(speed_mps: float) -> float:
	if not speed_volume_on or speed_volume_amount <= 0.0:
		return 1.0
	var below := 1.0 - clampf(speed_mps / SPEED_VOLUME_FULL_MPS, 0.0, 1.0)
	return db_to_linear(-SPEED_VOLUME_RANGE_DB * clampf(speed_volume_amount, 0.0, 1.0) * below)

func _set_effect(index: int, on: bool) -> void:
	if AudioServer.is_bus_effect_enabled(_bus, index) != on:
		AudioServer.set_bus_effect_enabled(_bus, index, on)

func _inside_cabin() -> bool:
	if camera_director == null:
		return true
	var name := str(camera_director.get("active_name"))
	return name == "cockpit" or name == "xr_cockpit"

# --- controls (called by main.gd / cockpit_controls.gd) -------------------------------------------------------------------
func control(action: String, count: int = 1) -> void:
	if radio == null:
		return
	# first use: a press the radio cannot serve (no source, no key, no tracks) shows a short hint instead of silence
	var hint: String = radio.availability_hint(_config_source, _api_key != "")
	if hint != "":
		now_playing.emit(hint, 3.0)
		return
	for _i in range(count):
		match action:
			"radio_power": radio.toggle_power()
			"radio_next_station": radio.next_or_power_on() # off -> on (the pad has no power button), then next
			"radio_prev_station": radio.prev_station()
			"radio_auto": radio.toggle_auto()
			"radio_skip": radio.skip()
			"radio_volume_up": radio.set_volume(float(radio.get_state(_clock).get("volume", 0.7)) + 0.1)
			"radio_volume_down": radio.set_volume(float(radio.get_state(_clock).get("volume", 0.7)) - 0.1)

func get_state() -> Dictionary:
	return radio.get_state(_clock) if radio != null else {"ready": false}
