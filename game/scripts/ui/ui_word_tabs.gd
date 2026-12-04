extends HBoxContainer
# game/scripts/ui/ui_word_tabs.gd - the tab bar of the farm menus (FARM-8): words, no icons and no boxes. The current tab is white with
# a 2-unit underline 5 units below the word, the others are the muted text colour. Same API as UiTabStrip (add_tab, select,
# tab_selected) so a menu can use either; the icon argument is ignored. Mouse, keyboard and pad reach it the same way (Buttons).
#     var tabs := UiWordTabs.new()
#     tabs.add_tab(&"machines", null, "Machines")
#     tabs.tab_selected.connect(_show_page)
#     tabs.select(&"machines")

const UiTheme := preload("res://scripts/ui/ui_theme.gd")

signal tab_selected(id: StringName)

const FONT_PX := 26
const GAP := 22.0
const UNDERLINE := 2
const UNDERLINE_GAP := 5.0
const COLOUR_ITEMS := [&"font_color", &"font_hover_color", &"font_pressed_color", &"font_focus_color", &"font_hover_pressed_color"]
const BOX_ITEMS := [&"normal", &"hover", &"pressed", &"hover_pressed"]

var selected: StringName = &""
var _tabs: Dictionary = {} # id -> Button

func _init() -> void:
	add_theme_constant_override(&"separation", int(GAP))

func add_tab(id: StringName, _icon: Texture2D, label: String) -> Button:
	var tab := Button.new()
	tab.text = label
	tab.focus_mode = Control.FOCUS_ALL
	tab.add_theme_font_size_override(&"font_size", FONT_PX)
	var ring := UiTheme.style(&"hover_tint", &"focus_ring")
	ring.draw_center = false
	ring.set_border_width_all(int(UiTheme.token(&"stroke.focus")))
	ring.set_corner_radius_all(8)
	tab.add_theme_stylebox_override(&"focus", ring)
	tab.pressed.connect(select.bind(id))
	_tabs[id] = tab
	add_child(tab)
	_paint(tab, false)
	return tab

func select(id: StringName) -> void:
	if not _tabs.has(id):
		push_error("UiWordTabs: no tab named %s" % id)
		return
	var changed := id != selected
	selected = id
	for key: StringName in _tabs:
		_paint(_tabs[key], key == id)
	if changed:
		tab_selected.emit(id)

func _paint(tab: Button, on: bool) -> void:
	UiTheme.bind_font(tab, &"text" if on else &"text_muted", COLOUR_ITEMS)
	for item: StringName in BOX_ITEMS:
		var box := UiTheme.style(&"hover_tint", &"text")
		box.draw_center = false
		box.border_width_bottom = UNDERLINE if on else 0
		box.content_margin_left = 0.0
		box.content_margin_right = 0.0
		box.content_margin_top = 0.0
		box.content_margin_bottom = UNDERLINE_GAP
		tab.add_theme_stylebox_override(item, box)
