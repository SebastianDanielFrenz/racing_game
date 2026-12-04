extends RefCounted
# game/scripts/ui/ui_hint_glyph.gd - the key caps and pad glyphs of the menus' hint bar and tab bar (FARM-8): a thin outline, no fill.
# A shoulder glyph (LB, RB) is a rounded box at least 30 units wide; a pad button (A, B, X, Y) a circle of 22 units; a key on the
# keyboard is the same box as a shoulder glyph. Sizes are the design's units (the layer is scaled by UiTheme.screen_scale).
#     UiHintGlyph.make("LB")            a shoulder glyph / key cap
#     UiHintGlyph.make("A", true)       a pad button
#     UiHintGlyph.item(["LB", "RB"], "Tab")   glyph(s) and their words, as one hint

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const UiIcons := preload("res://scripts/ui/ui_icons.gd")

const HEIGHT := 22.0
const MIN_WIDTH := 30.0
const FONT_PX := 11
const LABEL_PX := 14
const ITEM_GAP := 24.0

static func make(text: String, round := false) -> Label:
	var l := Label.new()
	l.text = text
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	l.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	l.vertical_alignment = VERTICAL_ALIGNMENT_CENTER
	l.custom_minimum_size = Vector2(HEIGHT if round else MIN_WIDTH, HEIGHT)
	l.add_theme_font_size_override(&"font_size", FONT_PX + (1 if round else 0))
	UiTheme.text(l, &"text")
	var box := UiTheme.style(&"surface_chip", &"border_strong")
	box.draw_center = false
	box.set_corner_radius_all(int(HEIGHT * 0.5) if round else 7)
	box.set_border_width_all(1 if not round else 2)
	box.content_margin_left = 7.0
	box.content_margin_right = 7.0
	box.content_margin_top = 0.0
	box.content_margin_bottom = 0.0
	l.add_theme_stylebox_override(&"normal", box)
	l.self_modulate = UiTheme.faded(&"text", 0.85)
	return l

# One hint: its glyphs side by side, then what they do.
static func item(glyphs: Array, words: String, round := false, with_dpad := false) -> HBoxContainer:
	var row := HBoxContainer.new()
	row.mouse_filter = Control.MOUSE_FILTER_IGNORE
	row.add_theme_constant_override(&"separation", 6)
	if with_dpad:
		row.add_child(UiIcons.rect(&"dpad", 20.0))
	for g: Variant in glyphs:
		row.add_child(make(String(g), round))
	var l := Label.new()
	l.text = words
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	l.vertical_alignment = VERTICAL_ALIGNMENT_CENTER
	l.add_theme_font_size_override(&"font_size", LABEL_PX)
	UiTheme.text(l, &"text")
	l.modulate = UiTheme.faded(&"text", 0.85)
	row.add_child(l)
	return row
