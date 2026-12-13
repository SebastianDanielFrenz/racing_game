extends Control
# Draws one page view of an in-vehicle screen (RgVehicleDisplay.update, rg/vehicle_display.h) into its SubViewport.
# No logic: every rectangle, text and severity comes from the view; colours are roles of the design language.
const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const SEVERITY_FILL := {"advice": &"info", "warning": &"warning", "critical": &"danger"}
const SEVERITY_TEXT := {"advice": &"info_text", "warning": &"warning_text", "critical": &"danger_text"}

var view: Dictionary = {}

func _ready() -> void:
	UiTheme.follow(self)

func set_view(next: Dictionary) -> void:
	if next == view:
		return
	view = next
	queue_redraw()

func _px(rect: Rect2) -> Rect2:
	return Rect2(rect.position * size, rect.size * size)

func _text(value: String, at: Vector2, font_size: int, colour: Color, align := HORIZONTAL_ALIGNMENT_LEFT, width := -1.0) -> void:
	var font := get_theme_default_font()
	draw_string(font, at, value, align, width, font_size, colour)

func _draw() -> void:
	draw_rect(Rect2(Vector2.ZERO, size), UiTheme.role(&"surface_cluster"))
	if view.is_empty():
		return
	var tabs: Array = view.get("tabs", [])
	for tab in tabs:
		var r := _px(tab["rect"])
		var active: bool = tab["active"]
		draw_rect(r.grow(-2.0), UiTheme.role(&"accent") if active else UiTheme.role(&"surface_cluster_strip"))
		var tab_size := int(r.size.y * 0.42)
		_text(str(tab["title"]), Vector2(r.position.x, r.position.y + r.size.y * 0.5 + tab_size * 0.36), tab_size,
			UiTheme.role(&"text_on_accent") if active else UiTheme.role(&"text"), HORIZONTAL_ALIGNMENT_CENTER, r.size.x)
		var badge := str(tab["badge"])
		if SEVERITY_FILL.has(badge):
			draw_circle(Vector2(r.end.x - r.size.y * 0.3, r.position.y + r.size.y * 0.3), r.size.y * 0.11, UiTheme.role(SEVERITY_FILL[badge]))
	for row in view.get("rows", []):
		_draw_row(row)
	if bool(view.get("can_scroll_up", false)) or bool(view.get("can_scroll_down", false)):
		_draw_scroll(_px(view["scroll_up"]), true, bool(view["can_scroll_up"]))
		_draw_scroll(_px(view["scroll_down"]), false, bool(view["can_scroll_down"]))

func _draw_row(row: Dictionary) -> void:
	var r := _px(row["rect"])
	var pad := r.size.y * 0.35
	var font_size := int(r.size.y * 0.5)
	var baseline := r.position.y + r.size.y * 0.5 + font_size * 0.36
	var kind := str(row["kind"])
	var severity := str(row["severity"])
	if kind == "section":
		_text(str(row["label"]).to_upper(), Vector2(r.position.x + pad, baseline), int(font_size * 0.8), UiTheme.role(&"cluster_label"))
		draw_line(Vector2(r.position.x + pad, r.end.y - 1.0), Vector2(r.end.x - pad, r.end.y - 1.0), UiTheme.role(&"cluster_track"), 1.0)
		return
	if kind == "empty":
		_text(str(row["label"]), Vector2(r.position.x, baseline), font_size, UiTheme.role(&"text_muted"), HORIZONTAL_ALIGNMENT_CENTER, r.size.x)
		return
	if SEVERITY_FILL.has(severity):
		draw_rect(Rect2(r.position.x, r.position.y + 2.0, r.size.y * 0.12, r.size.y - 4.0), UiTheme.role(SEVERITY_FILL[severity]))
	_text(str(row["label"]), Vector2(r.position.x + pad, baseline), font_size, UiTheme.role(&"text"))
	# Right block: [bar] value unit. The bar takes the middle third when the row has one.
	var value_colour := UiTheme.role(SEVERITY_TEXT[severity]) if SEVERITY_TEXT.has(severity) else UiTheme.role(&"text")
	var unit := str(row["unit"])
	var unit_w := r.size.x * 0.09
	var value_right := r.end.x - pad - (unit_w if unit != "" or kind == "value" else 0.0)
	_text(str(row["text"]), Vector2(r.position.x, baseline), font_size, value_colour, HORIZONTAL_ALIGNMENT_RIGHT, value_right - r.position.x)
	if unit != "":
		_text(unit, Vector2(value_right + pad * 0.3, baseline), int(font_size * 0.75), UiTheme.role(&"text_muted"))
	var bar := float(row["bar"])
	if bar >= 0.0:
		var track := Rect2(r.position.x + r.size.x * 0.40, r.position.y + r.size.y * 0.36, r.size.x * 0.28, r.size.y * 0.28)
		draw_rect(track, UiTheme.role(&"cluster_track"))
		var fill: Color = UiTheme.role(SEVERITY_FILL[severity]) if SEVERITY_FILL.has(severity) else UiTheme.role(&"gauge_fill")
		draw_rect(Rect2(track.position, Vector2(track.size.x * bar, track.size.y)), fill)

func _draw_scroll(r: Rect2, up: bool, enabled: bool) -> void:
	draw_rect(r.grow(-3.0), UiTheme.role(&"surface_cluster_strip"))
	var c := r.get_center()
	var s: float = min(r.size.x, r.size.y) * 0.22
	var dir := -1.0 if up else 1.0
	var colour := UiTheme.role(&"text") if enabled else UiTheme.role(&"cluster_lamp_off")
	draw_colored_polygon(PackedVector2Array([c + Vector2(-s, -s * 0.6 * dir), c + Vector2(s, -s * 0.6 * dir), c + Vector2(0.0, s * 0.8 * dir)]), colour)
