extends Control
# game/scripts/radio_logo.gd - the station / mood logo on the left screen edge, vertically centred (owner 2026-12-11). It only
# draws: which logo, how visible and where all come from rg::Radio through radio_player.get_state() (logo_id, logo_alpha,
# logo_left_px / logo_size_px / logo_center_y, data/radio/stations.json). The art is generated from primitives, one glyph per
# logo (data/radio/logos.json), in the UI theme's roles. Sizes are at 720p logical and scale with the viewport height.

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const LOGOS_PATH := "res://../data/radio/logos.json"
const REF_HEIGHT := 720.0

var player: Node # radio_player.gd
var logos_path: String = LOGOS_PATH
var _logos: Dictionary = {}
var _id := ""
var _alpha := 0.0
var _size := 88.0
var _left := 28.0
var _center_y := 0.5

func _ready() -> void:
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	set_anchors_preset(Control.PRESET_FULL_RECT)
	var parsed = JSON.parse_string(FileAccess.get_file_as_string(logos_path)) if FileAccess.file_exists(logos_path) else null
	if parsed is Dictionary:
		_logos = parsed.get("logos", {})
	else:
		push_warning("radio_logo: cannot read %s" % logos_path)
	visible = false

func _process(_delta: float) -> void:
	if player == null or player.radio == null:
		visible = false
		return
	var st: Dictionary = player.get_state()
	_alpha = float(st.get("logo_alpha", 0.0)) if bool(st.get("power", false)) else 0.0
	if _alpha <= 0.0:
		if visible:
			visible = false
		return
	_id = str(st.get("logo_id", ""))
	_size = float(st.get("logo_size_px", 88.0))
	_left = float(st.get("logo_left_px", 28.0))
	_center_y = float(st.get("logo_center_y", 0.5))
	visible = true
	queue_redraw()

func _draw() -> void:
	var view := get_viewport_rect().size
	if view.y < 8.0:
		return
	var entry: Dictionary = _logos.get(_id, {})
	var s := view.y / REF_HEIGHT
	var side := _size * s
	var label_h := 20.0 * s
	var origin := Vector2(_left * s, view.y * _center_y - (side + label_h) * 0.5)
	var box := Rect2(origin, Vector2(side, side))
	var fill := UiTheme.role(&"surface_panel")
	var edge := UiTheme.role(&"accent")
	var ink := UiTheme.role(&"text")
	fill.a *= _alpha * 0.9
	edge.a *= _alpha
	ink.a *= _alpha
	var circle := str(entry.get("frame", "square")) == "circle"
	if circle:
		draw_circle(box.get_center(), side * 0.5, fill)
		draw_arc(box.get_center(), side * 0.5, 0.0, TAU, 48, edge, 3.0 * s, true)
	else:
		var sb := StyleBoxFlat.new()
		sb.bg_color = fill
		sb.border_color = edge
		sb.set_border_width_all(maxi(int(round(3.0 * s)), 1))
		sb.set_corner_radius_all(int(round(10.0 * s)))
		draw_style_box(sb, box)
	_glyph(str(entry.get("glyph", "")), box.get_center(), side * 0.30, edge, ink, maxf(3.0 * s, 1.5))
	var font := ThemeDB.fallback_font
	var text := str(entry.get("label", ""))
	var fs := int(round(13.0 * s))
	var tw := font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, fs).x
	draw_string(font, Vector2(box.get_center().x - tw * 0.5, box.end.y + label_h * 0.8), text, HORIZONTAL_ALIGNMENT_LEFT, -1, fs, ink)

# One glyph in a box of half-size r around c: a = accent, k = ink, w = line width.
func _glyph(kind: String, c: Vector2, r: float, a: Color, k: Color, w: float) -> void:
	match kind:
		"chevron":
			draw_polyline(PackedVector2Array([c + Vector2(-r, r * 0.5), c + Vector2(0, -r * 0.6), c + Vector2(r, r * 0.5)]), a, w * 1.4, true)
			draw_polyline(PackedVector2Array([c + Vector2(-r, r * 1.0), c + Vector2(0, -r * 0.1), c + Vector2(r, r * 1.0)]), k, w, true)
		"crescent":
			draw_arc(c, r, deg_to_rad(60), deg_to_rad(300), 24, a, w * 1.6, true)
			draw_arc(c + Vector2(r * 0.45, 0), r * 0.8, deg_to_rad(110), deg_to_rad(250), 16, k, w, true)
		"gauge":
			draw_arc(c + Vector2(0, r * 0.3), r, deg_to_rad(150), deg_to_rad(390), 28, k, w, true)
			draw_line(c + Vector2(0, r * 0.3), c + Vector2(r * 0.6, -r * 0.4), a, w * 1.4, true)
			draw_circle(c + Vector2(0, r * 0.3), w * 1.2, a)
		"skid":
			for i in range(2):
				var o := (i - 0.5) * r * 0.7
				draw_polyline(PackedVector2Array([c + Vector2(-r, r * 0.8 + o), c + Vector2(-r * 0.2, r * 0.6 + o), c + Vector2(r * 0.3, -r * 0.1 + o), c + Vector2(r, -r * 0.8 + o)]), a if i == 0 else k, w * 1.2, true)
		"skyline":
			var heights := [0.6, 1.1, 0.8, 1.4, 0.7]
			for i in range(heights.size()):
				var bw := r * 0.36
				var x := c.x - r + i * bw * 1.05
				draw_rect(Rect2(x, c.y + r * 0.8 - r * heights[i] * 1.2, bw * 0.9, r * heights[i] * 1.2), a if i == 3 else k)
		"star":
			var pts := PackedVector2Array()
			for i in range(10):
				var rad := r if i % 2 == 0 else r * 0.45
				var ang := -PI / 2.0 + i * PI / 5.0
				pts.append(c + Vector2(cos(ang), sin(ang)) * rad)
			pts.append(pts[0])
			draw_polyline(pts, a, w * 1.2, true)
		"burst":
			var pts2 := PackedVector2Array()
			for i in range(16):
				var rad2 := r if i % 2 == 0 else r * 0.5
				var ang2 := i * PI / 8.0
				pts2.append(c + Vector2(cos(ang2), sin(ang2)) * rad2)
			pts2.append(pts2[0])
			draw_polyline(pts2, a, w, true)
		"arrows":
			for i in range(2):
				var x2 := c.x - r * 0.6 + i * r * 0.8
				draw_polyline(PackedVector2Array([Vector2(x2, c.y - r * 0.7), Vector2(x2 + r * 0.6, c.y), Vector2(x2, c.y + r * 0.7)]), a if i == 1 else k, w * 1.4, true)
		"road":
			draw_line(c + Vector2(-r, r * 0.9), c + Vector2(-r * 0.15, -r * 0.9), k, w, true)
			draw_line(c + Vector2(r, r * 0.9), c + Vector2(r * 0.15, -r * 0.9), k, w, true)
			for i in range(3):
				var y := c.y + r * (0.7 - i * 0.6)
				draw_line(Vector2(c.x, y), Vector2(c.x, y - r * 0.3), a, w, true)
		"hairpin":
			draw_polyline(PackedVector2Array([c + Vector2(-r, r * 0.9), c + Vector2(-r, -r * 0.2)]), k, w * 1.2, true)
			draw_arc(c + Vector2(0, -r * 0.2), r, PI, TAU, 16, a, w * 1.4, true)
			draw_polyline(PackedVector2Array([c + Vector2(r, -r * 0.2), c + Vector2(r, r * 0.9)]), k, w * 1.2, true)
		"park":
			var font := ThemeDB.fallback_font
			var fs := int(round(r * 2.2))
			var tw := font.get_string_size("P", HORIZONTAL_ALIGNMENT_LEFT, -1, fs).x
			draw_string(font, c + Vector2(-tw * 0.5, r * 0.8), "P", HORIZONTAL_ALIGNMENT_LEFT, -1, fs, a)
		_:
			draw_circle(c, r * 0.5, a)
