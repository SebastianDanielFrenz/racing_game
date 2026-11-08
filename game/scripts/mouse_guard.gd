extends RefCounted
# game/scripts/mouse_guard.gd - the one place the game asks for MOUSE_MODE_CAPTURED / CONFINED (owner 2026-11-04: harness runs, even off
# screen at --position 30000,30000, centred and clipped the REAL OS cursor, which moved it on the owner's desktop).
# A harness run keeps every such request at MOUSE_MODE_VISIBLE and never warps the mouse. A harness run is one started with the user
# argument --harness, with RG_HARNESS=1 in the environment, or with --script (every shot and test script of this repo runs that way).
# Every launcher under out/ and tools/ also sets RG_HARNESS=1. Do not call Input.mouse_mode = CAPTURED/CONFINED or Input.warp_mouse anywhere else.

static func harness() -> bool:
	if OS.get_environment("RG_HARNESS") == "1":
		return true
	var a := OS.get_cmdline_args()
	return a.has("--harness") or a.has("--script") or OS.get_cmdline_user_args().has("--harness")

# How many capturing requests were really handed to the OS (the harness test requires 0).
static var captures_applied := 0

# Sets the mouse mode; in a harness run a capturing mode stays VISIBLE.
static func set_mode(mode: int) -> void:
	if (mode == Input.MOUSE_MODE_CAPTURED or mode == Input.MOUSE_MODE_CONFINED or mode == Input.MOUSE_MODE_CONFINED_HIDDEN) and harness():
		mode = Input.MOUSE_MODE_VISIBLE
	if mode == Input.MOUSE_MODE_CAPTURED or mode == Input.MOUSE_MODE_CONFINED or mode == Input.MOUSE_MODE_CONFINED_HIDDEN:
		captures_applied += 1
	Input.mouse_mode = mode as Input.MouseMode

# The mouse warp, refused in a harness run.
static func warp(position: Vector2) -> void:
	if not harness():
		captures_applied += 1
		Input.warp_mouse(position)
