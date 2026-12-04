extends CanvasLayer
# R4 navigation HUD (thin): the minimap and the next manoeuvres. rg_core's
# RgNavigation (rg/route_planner.h, rg/map_view.h) builds the routing graph,
# plans routes, tracks progress and serves the map geometry; this layer only
# forwards the car pose, draws and prints. It follows the world itself: it
# attaches while a real world runs and releases as soon as it does not, so
# main.gd only creates it. A destination comes from the F10 address search
# ("Set as route destination") or set_destination().
# FARM-8 look: a round minimap top-right (188 layout units at 720p, scaled by the farm curve), a thin white ring with a red
# north tick, and the guidance as a caption under it: thin white text with the HUD shadow, no box.

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const MAP_UNITS := 188.0
const MARGIN_RIGHT := 24.0
const MARGIN_TOP := 20.0
const CAPTION_PX := 14.0

# The frame: a white ring (82 %) just outside the clip and the north tick at its edge.
class _MapRing extends Control:
	var map: Control
	func _ready() -> void:
		mouse_filter = Control.MOUSE_FILTER_IGNORE
		UiTheme.follow(self)
	func _draw() -> void:
		var c := size * 0.5
		var r := minf(size.x, size.y) * 0.5
		var w := maxf(1.9, size.x / 200.0 * 2.0)
		draw_arc(c + Vector2(0, 1), r - w * 0.5, 0.0, TAU, 96, UiTheme.role(&"hud_shadow"), w + 2.0, true)
		draw_arc(c, r - w * 0.5, 0.0, TAU, 96, UiTheme.faded(&"text_on_scene", 0.82), w, true)
		var north := deg_to_rad(map.north_screen_deg() if map != null else 0.0)
		var dir := Vector2(sin(north), -cos(north))
		draw_line(c + dir * (r - size.x / 200.0 * 9.0), c + dir * r, UiTheme.role(&"danger"), maxf(2.0, size.x / 200.0 * 3.0), true)

var main: Node
var config_path := ""
var _nav: Node
var _minimap: Control
var _ring: Control
var _label: Label
var _attached := false
var _failed := false
var _lod_choice: Dictionary = {}
var _destination: Variant = null
var _destination_label := ""
var _k := 0.0

func _ready() -> void:
	layer = 15
	_nav = ClassDB.instantiate("RgNavigation")
	_nav.name = "RgNavigation"
	add_child(_nav)
	_minimap = Control.new()
	_minimap.set_script(load("res://scripts/minimap.gd"))
	add_child(_minimap)
	_ring = _MapRing.new()
	_ring.map = _minimap
	add_child(_ring)
	_label = Label.new()
	_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	UiTheme.text(_label, &"text_on_scene")
	_label.add_theme_color_override(&"font_shadow_color", UiTheme.role(&"hud_shadow"))
	_label.add_theme_constant_override(&"shadow_offset_x", 0)
	_label.add_theme_constant_override(&"shadow_offset_y", 1)
	_label.add_theme_constant_override(&"shadow_outline_size", 3)
	_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(_label)
	_layout()
	_set_shown(false)
	if main != null and main.get("_teleport_dialog") != null and main._teleport_dialog.has_signal("destination_chosen"):
		main._teleport_dialog.destination_chosen.connect(set_destination)

# Sizes and places from the viewport: the farm curve turns the 720p units into pixels.
func _layout() -> void:
	var size := get_viewport().get_visible_rect().size
	var k := UiTheme.screen_scale(size.y)
	if is_equal_approx(k, _k) and _minimap.size.x > 0.0:
		return
	_k = k
	var d := MAP_UNITS * k
	var left := size.x - MARGIN_RIGHT * k - d
	var top := MARGIN_TOP * k
	for control: Control in [_minimap, _ring]:
		control.position = Vector2(left, top)
		control.size = Vector2(d, d)
	_label.add_theme_font_size_override(&"font_size", int(round(CAPTION_PX * k)))
	_label.position = Vector2(left - 60.0 * k, top + d + 4.0 * k)
	_label.size = Vector2(d + 60.0 * k, 0.0)

func set_view_lod(choice: Dictionary) -> void:
	_lod_choice = choice
	_nav.set_view_lod(choice)

func set_destination(point: Vector2, label: String = "") -> void:
	_destination = point
	_destination_label = label
	_nav.clear_route()
	_minimap.set_route(PackedVector2Array())
	_plan()

func _set_shown(shown: bool) -> void:
	_minimap.visible = shown
	_ring.visible = shown
	_label.visible = shown

func _plan() -> void:
	if not _attached or _destination == null:
		return
	var pose: Dictionary = main._simulation.get_chassis_session_pose()
	if pose.is_empty():
		return
	var yaw := deg_to_rad(float(pose.yaw_deg))
	var serial: int = _nav.plan_route(float(pose.x), float(pose.y), cos(yaw), sin(yaw), _destination.x, _destination.y)
	print("RG_ROUTE request serial=%d to=%s (%s)" % [serial, _destination, _destination_label])

var _guidance_wait_s := 0.0 # guidance text and map requests at 10 Hz (perf, 2026-10-15); the car marker every frame

func _process(delta: float) -> void:
	_layout()
	_ring.queue_redraw()
	var running: bool = main != null and main.world_state == "running" and main.world_kind == "real_world"
	if not running:
		if _attached or _failed:
			_nav.release()
			_attached = false
			_failed = false
			_set_shown(false)
		return
	if _failed:
		return
	var pose: Dictionary = main._simulation.get_chassis_session_pose()
	if pose.is_empty():
		return
	var car := Vector2(float(pose.x), float(pose.y))
	if not _attached:
		if not _nav.initialize_shared(main._simulation, config_path, car.x, car.y):
			push_warning("Navigation: %s" % _nav.get_last_error())
			_failed = true
			return
		_attached = true
		_nav.set_view_lod(_lod_choice)
		_minimap.radius_m = float(_nav.get_minimap_radius_m())
		_set_shown(true)
		_plan()
	var focus := car
	var drone: Dictionary = main._simulation.get_fpv_state()
	if drone.is_empty():
		_minimap.set_car(car, float(pose.yaw_deg))
	else:
		focus = _drone_session_xy(drone)
		_minimap.set_drone(focus, rad_to_deg(float(drone.yaw_rad)), car, float(pose.yaw_deg))
	_guidance_wait_s -= delta
	if _guidance_wait_s > 0.0:
		return
	_guidance_wait_s = 0.1
	_nav.request_map(focus.x, focus.y, _minimap.radius_m)
	if _nav.poll_map():
		_minimap.set_map(_nav.get_map())
	if _nav.poll_field_map():
		_minimap.set_field_map(_nav.get_field_map())
	if _nav.poll_route():
		var route: Dictionary = _nav.get_route()
		_minimap.set_route(route.get("polyline", PackedVector2Array()))
		print("RG_ROUTE %s length_m=%.0f duration_s=%.0f maneuvers=%d %s" % [route.status, float(route.length_m), float(route.duration_s), route.maneuvers.size(), route.message])
	_label.text = _guidance_text(_nav.get_progress(car.x, car.y))

# get_fpv_state's position is relative to the render origin, in Godot axes: session x = -z, session y = -x.
func _drone_session_xy(drone: Dictionary) -> Vector2:
	var origin: Vector3 = main._simulation.get_render_origin_session()
	var position: Vector3 = drone.position
	return Vector2(origin.x - position.z, origin.y - position.x)

func _guidance_text(progress: Dictionary) -> String:
	if not bool(progress.get("valid", false)):
		var graph: Dictionary = _nav.get_graph_status()
		if str(graph.get("state", "")) == "building":
			return "Map: loading roads..."
		return "" if _destination == null else "No route"
	if bool(progress.off_route):
		return "Off route (%.0f m)" % float(progress.off_route_m)
	var lines: Array = []
	for m in progress.next:
		var road: String = str(m.ref) if str(m.name).is_empty() else str(m.name)
		var text := "%s %.0f m: %s" % ["In" if lines.is_empty() else "then", float(m.distance_m), str(m.kind).replace("_", " ")]
		if int(m.exit_number) > 0:
			text += " (exit %d)" % int(m.exit_number)
		if not road.is_empty():
			text += " - " + road
		lines.append(text)
	lines.append("%.1f km to go" % (float(progress.remaining_m) / 1000.0))
	return "\n".join(lines)
