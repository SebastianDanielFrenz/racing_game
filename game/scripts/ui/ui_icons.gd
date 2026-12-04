extends RefCounted
# game/scripts/ui/ui_icons.gd - the line icons of the farm design (FARM-8, data/ui/icons/*.svg: white line on transparent, a 24-unit grid,
# stroke 1.8). A TextureRect tinted with modulate (a role colour) shows one; the SVG is rasterised once per name and pixel size and cached.
#     var icon := UiIcons.rect(&"engine", 20.0)          # a TextureRect, 20 px square, white; tint with icon.modulate
#     icon.texture = UiIcons.texture(&"fuel", 20.0)      # or just the texture
# The files live next to the data (like the palettes), not in res://, so a data change needs no import.

const SVG_PX := 96.0 # the files declare width/height 96

static var _svg: Dictionary = {}      # name -> svg text ("" when the file is missing)
static var _tex: Dictionary = {}      # "name@px" -> ImageTexture
static var _warned: Dictionary = {}

static func _dir() -> String:
	return ProjectSettings.globalize_path("res://").path_join("../data/ui/icons").simplify_path()

static func exists(name: StringName) -> bool:
	return not _text(name).is_empty()

static func _text(name: StringName) -> String:
	if _svg.has(name):
		return _svg[name]
	var path := _dir().path_join("%s.svg" % name)
	var text := FileAccess.get_file_as_string(path) if FileAccess.file_exists(path) else ""
	_svg[name] = text
	if text.is_empty() and not _warned.has(name):
		_warned[name] = true
		push_error("UiIcons: no icon named %s (%s)" % [name, path])
	return text

# The icon rasterised for a box of this many pixels (rounded up to whole pixels, at least 8).
static func texture(name: StringName, px: float) -> Texture2D:
	var size_px := maxi(int(ceil(px)), 8)
	var key := "%s@%d" % [name, size_px]
	if _tex.has(key):
		return _tex[key]
	var text := _text(name)
	if text.is_empty():
		return null
	var img := Image.new()
	if img.load_svg_from_string(text, float(size_px) / SVG_PX) != OK:
		push_error("UiIcons: cannot rasterise %s" % name)
		return null
	var t := ImageTexture.create_from_image(img)
	_tex[key] = t
	return t

# A square TextureRect; draw size px (the texture is rasterised for the pixels it will cover: pass `raster_px` for a scaled layer).
static func rect(name: StringName, px: float, raster_px := 0.0) -> TextureRect:
	var r := TextureRect.new()
	r.texture = texture(name, raster_px if raster_px > 0.0 else px)
	r.custom_minimum_size = Vector2(px, px)
	r.size = Vector2(px, px)
	r.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	r.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
	r.mouse_filter = Control.MOUSE_FILTER_IGNORE
	return r
