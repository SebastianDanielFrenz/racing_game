# Headless end-to-end probe of the real game call sequence (owner try 13): terrain world, cheat -30 C, then a
# respawn / Change car (initialize_terrain again with a spawn override). Run with RG_LOG_CHEAT_SOAK=1:
#   godot --headless --path game --script res://scripts/cheat_soak_probe.gd
extends SceneTree
var _sky = null
var _sim = null
func _process(delta):
    if _sky != null:
        _sky.advance(delta)
        if _sim != null: _sim.sync_weather()
    return false
func _initialize():
    run.call_deferred()
func _wait_ready(sim, label: String) -> bool:
    var began := Time.get_ticks_msec()
    while true:
        var status = sim.get_init_status()
        if status.state == "ready":
            print("PROBE %s ready after %d ms" % [label, Time.get_ticks_msec() - began]); return true
        if status.state == "error" or Time.get_ticks_msec() - began > 120000:
            print("PROBE %s FAILED %s" % [label, JSON.stringify(status)]); return false
        await process_frame
    return false
func _report(sim, label: String) -> void:
    var names = sim.get_vehicle_names()
    var th: Dictionary = sim.get_vehicle_thermal(names[0]) if names.size() > 0 else {}
    var w: Dictionary = sim.get_weather_state()
    print("PROBE %s thermal=%s air=%s cheat_active=%s" % [label, JSON.stringify([th.get("coolant_c"), th.get("oil_c")]), str(w.get("air_temp_c")), str(w.get("cheat_active"))])
func _init_world(sim, flat: bool, config, car, surf) -> void:
    if flat: sim.initialize(car, surf)
    else: sim.initialize_terrain(config, car, surf)
func _wait_s(secs: float) -> void:
    var t0 := Time.get_ticks_msec()
    while Time.get_ticks_msec() - t0 < secs * 1000.0:
        await process_frame
func run():
    var sim = ClassDB.instantiate("RgSimulation")
    root.add_child(sim)
    var sky = ClassDB.instantiate("RgSky") # the game's sky controller: clock + weather source, synced every frame
    var args0 = OS.get_cmdline_user_args()
    var wc0 = args0[0] if args0.size() > 0 else ProjectSettings.globalize_path("res://../data/world/world_config.json")
    if not sky.initialize(ProjectSettings.globalize_path("res://../data/world/sky.json"), wc0):
        print("PROBE sky init failed ", sky.get_error()); quit(1); return
    sim.set_weather_source(sky)
    _sky = sky
    _sim = sim
    var args = OS.get_cmdline_user_args()
    var config = args[0] if args.size() > 0 else ProjectSettings.globalize_path("res://../data/world/world_config.json")
    var car = args0[3] if args0.size() > 3 else ProjectSettings.globalize_path("res://../data/vehicles/car_hyper.json")
    var surf = ProjectSettings.globalize_path("res://../data/surfaces/surfaces.json")
    var flat: bool = args0.size() > 1 and args0[1] == "flat"
    _init_world(sim, flat, config, car, surf)
    if not await _wait_ready(sim, "first spawn"): quit(1); return
    sim.start()
    await _wait_s(4.0)
    _report(sim, "natural")
    print("PROBE cheat -> ", sim.apply_weather_cheat({"type": "auto", "rain_mm_h": 0.0, "air_temp_c": -30.0, "visibility_m": 0.0, "wind_m_s": 0.0, "cloud_pct": 50.0, "rh_pct": 60.0}))
    await _wait_s(3.0)
    _report(sim, "cheat set")
    if args0.size() > 2 and args0[2] == "reset":
        sim.reset_vehicle_to_spawn() # the in-session Reset car key
        await _wait_s(4.0)
        _report(sim, "after reset car")
        sim.queue_free(); await process_frame; quit(0); return
    var pose: Dictionary = sim.get_chassis_session_pose()
    if not pose.is_empty(): sim.set_spawn_override(float(pose["x"]), float(pose["y"]), float(pose["yaw_deg"]))
    if args0.size() > 2 and args0[2] == "unload":
        sim.unload() # main menu -> new game, or the shell's unload_world before a load
        await _wait_s(1.0)
    _init_world(sim, flat, config, car, surf) # Change car / garage respawn
    if not await _wait_ready(sim, "respawn"): quit(1); return
    sim.start()
    await _wait_s(4.0)
    _report(sim, "after respawn")
    sim.queue_free()
    await process_frame
    quit(0)
