extends SceneTree
# game/scripts/minimap_field_test.gd - the minimap's field layer (fields plan F6), headless, no world:
#   godot --headless --path game --script res://scripts/minimap_field_test.gd
#
# Feeds set_field_map the shape RgNavigation.get_field_map() returns and checks the tile bookkeeping: a texture per key,
# kept while a later frame brings no pixels for the same content, replaced when pixels come, dropped when the tile
# leaves the list, and a tile without pixels we never got is skipped (not an error). Prints RG_MINIMAP_FIELD PASS
# checks=N, or a RG_MINIMAP_FIELD FAIL line per failed check.
#
# Recorded sabotages (2026-11-08): S1 _field_tiles never erased - "a tile that left the list is dropped"; S2 the texture
# rebuilt on every frame - "the texture is kept when no pixels come"; S3 the pixels never read - "the texture holds the pixels".

var _checks := 0
var _failed := 0

func _initialize() -> void:
	call_deferred("_test")

func _check(what: String, ok: bool) -> void:
	_checks += 1
	if not ok:
		_failed += 1
		print("RG_MINIMAP_FIELD FAIL ", what)

func _tile(key: int, x: float, y: float, content: int, colour: Color, with_pixels: bool) -> Dictionary:
	var tile := {"key": key, "x": x, "y": y, "size_m": 1024.0, "texels": 4, "content_key": content}
	if with_pixels:
		var image := Image.create(4, 4, false, Image.FORMAT_RGBA8)
		image.fill(colour)
		tile["rgba"] = image.get_data()
	return tile

func _test() -> void:
	var map := Control.new()
	map.set_script(load("res://scripts/minimap.gd"))
	root.add_child(map)
	map.size = Vector2(220, 220)
	var tiles: Dictionary = map._field_tiles

	map.set_field_map({"tiles": [_tile(1, 0, 0, 11, Color.RED, true), _tile(2, 1024, 0, 12, Color.GREEN, true)]})
	_check("pixels give a texture: two tiles", tiles.size() == 2)
	_check("the tile's place is kept", tiles[2].x == 1024.0 and tiles[2].y == 0.0 and tiles[2].size_m == 1024.0)
	var tex_1: Texture2D = tiles[1].tex
	_check("the texture has the tile's size", tex_1.get_width() == 4 and tex_1.get_height() == 4)
	var image: Image = tex_1.get_image()
	_check("the texture holds the pixels", image.get_pixel(1, 1).is_equal_approx(Color.RED))

	map.set_field_map({"tiles": [_tile(1, 0, 0, 11, Color.RED, false), _tile(2, 1024, 0, 12, Color.GREEN, false)]})
	_check("the texture is kept when no pixels come", tiles[1].tex == tex_1)

	map.set_field_map({"tiles": [_tile(1, 0, 0, 13, Color.BLUE, true), _tile(2, 1024, 0, 12, Color.GREEN, false)]})
	_check("new pixels replace the texture", tiles[1].tex != tex_1 and tiles[1].content_key == 13)
	_check("new pixels hold the new colour", tiles[1].tex.get_image().get_pixel(0, 0).is_equal_approx(Color.BLUE))

	map.set_field_map({"tiles": [_tile(2, 1024, 0, 12, Color.GREEN, false), _tile(3, 0, 1024, 14, Color.BLACK, false)]})
	_check("a tile that left the list is dropped", not tiles.has(1))
	_check("a tile without pixels we never got is skipped", not tiles.has(3) and tiles.size() == 1)

	map.set_field_map({})
	_check("an empty frame clears the layer", tiles.is_empty())
	map.set_car(Vector2(5, 5), 10.0) # the layer still places and draws with nothing in it
	_check("the layer is a child behind its parent", map._field_layer.show_behind_parent and map._field_layer.get_parent() == map._layer)

	if _failed == 0:
		print("RG_MINIMAP_FIELD PASS checks=", _checks)
	quit(1 if _failed > 0 else 0)
