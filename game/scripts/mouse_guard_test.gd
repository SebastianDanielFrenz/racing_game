extends SceneTree
# game/scripts/mouse_guard_test.gd - a harness run never moves, captures or confines the real OS cursor (owner 2026-11-04).
#   godot --path game --position 30000,30000 --script res://scripts/mouse_guard_test.gd      (a window, off screen: the cursor position is compared)
#   godot --headless --path game --script res://scripts/mouse_guard_test.gd                  (also fine: the capture counter is compared)
# Drives the three paths that ask for MOUSE_MODE_CAPTURED: the input map's cockpit mode and world input (driving), and the free camera's
# right click. Checks: the mouse mode stays VISIBLE, MouseGuard.captures_applied stays 0, and DisplayServer.mouse_get_position() is unchanged.
# Prints "MOUSE_GUARD check <name> <ok|FAIL> <detail>"; the exit code is the number of FAILs.
# Recorded sabotage: MouseGuard.harness() returning false (run headless, so no real cursor moves) -> all three checks FAIL.

const MouseGuard := preload("res://scripts/mouse_guard.gd")
const InputMapScript := preload("res://scripts/input_map.gd")
const FlyCamScript := preload("res://scripts/fly_cam.gd")
var fails := 0

func _check(name: String, ok: bool, detail := "") -> void:
	if not ok:
		fails += 1
	print("MOUSE_GUARD check %s %s %s" % [name, "ok" if ok else "FAIL", detail])

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var before := DisplayServer.mouse_get_position()
	var controls := RgControls.new()   # the input map needs its controls before it joins the tree (main.gd sets them)
	var directory := OS.get_cache_dir().path_join("rg_mouse_guard_%d" % OS.get_process_id())
	DirAccess.make_dir_recursive_absolute(directory)
	controls.initialize(ProjectSettings.globalize_path("res://../data"), directory)
	var im := InputMapScript.new()
	im.controls = controls
	root.add_child(im)
	var cam := FlyCamScript.new()
	root.add_child(cam)
	cam.current = true
	for i in 5:
		await process_frame
	im.call("set_cockpit_mode", true)           # cockpit
	im.call("capture_mouse")                    # driving: world input takes the mouse
	await process_frame
	var e := InputEventMouseButton.new()        # fly cam: right click
	e.button_index = MOUSE_BUTTON_RIGHT
	e.pressed = true
	Input.parse_input_event(e)
	cam._unhandled_input(e)
	for i in 5:
		await process_frame
	var after := DisplayServer.mouse_get_position()
	_check("mouse_mode_stays_visible", Input.mouse_mode == Input.MOUSE_MODE_VISIBLE, str(Input.mouse_mode))
	_check("no_capture_reached_the_os", MouseGuard.captures_applied == 0, "captures applied %d" % MouseGuard.captures_applied)
	_check("os_cursor_unchanged", before == after, "%s -> %s" % [str(before), str(after)])
	print("MOUSE_GUARD done fails=%d" % fails)
	quit(fails)
