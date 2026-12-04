extends GridContainer
# game/scripts/ui/ui_tile_grid.gd - the design language's tile grid (docs/design_language.md): tiles of one width, as many to a row as
# the screen has room for. The room is the viewport's width less what the screen keeps at its sides, in canvas units, so a wider window
# or a smaller UI scale (ui_scale.gd, the root's content_scale_factor) gives more tiles and the other way round. Nothing says how many
# tiles a row has.
#     const UiTileGrid := preload("res://scripts/ui/ui_tile_grid.gd")
#     var grid := UiTileGrid.new(UiTheme.token(&"tile.width"), 2.0 * UiTheme.token(&"space.screen_margin"))

const UiTheme := preload("res://scripts/ui/ui_theme.gd")

var tile_width := 240.0
var side_room := 0.0   # what the screen keeps at its sides
var max_room := INF    # the most room a page gives the grid (the menu's page column): the grid never asks for more, whatever the window

func _init(p_tile_width: float, p_side_room: float, p_max_room := INF) -> void:
	tile_width = p_tile_width
	side_room = p_side_room
	max_room = p_max_room
	var gap := int(UiTheme.token(&"tile.gap"))
	add_theme_constant_override(&"h_separation", gap)
	add_theme_constant_override(&"v_separation", gap)

func _enter_tree() -> void:
	get_viewport().size_changed.connect(fit)
	fit()

func _exit_tree() -> void:
	get_viewport().size_changed.disconnect(fit)

# How many tiles fit a width: n tiles and the n - 1 gaps between them.
func columns_for(width: float) -> int:
	var gap := float(UiTheme.token(&"tile.gap"))
	return maxi(1, int((width + gap) / (tile_width + gap)))

func room() -> float:
	return minf(get_viewport_rect().size.x - side_room, max_room)

func fit() -> void:
	columns = columns_for(room())
