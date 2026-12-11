extends RefCounted
# N2O indicator (owner 2026-12-11: "N2O being armed should have some display"), drawn the same way on the round driving
# HUD gauge (tach_gauge.gd) and the in-car digital cluster (digital_cluster.gd). Every VALUE comes from core through
# RgSimulation.get_vehicle_nitrous (rg/nitrous_info.h: present, armed, spraying, purging, cut_reason, bottle_kg,
# capacity_kg); this file only turns them into a word, a colour and a bottle bar. A car without a kit draws nothing.
#
# States (word shown after "N2O"): OFF gray, ARMED amber, SPRAY blue on a flashing filled box, PURGE blue,
# CUT red with the core's cut reason ("bottle pressure", "fuel starve", "duty time") in place of the bottle percent.

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const SPRAY_FLASH_S := 0.25 # the spraying box flashes at this half period

static func state(n2o: Dictionary) -> String:
	if not bool(n2o.get("present", false)):
		return ""
	if str(n2o.get("cut_reason", "")) != "":
		return "cut"
	if bool(n2o.get("spraying", false)):
		return "spray"
	if bool(n2o.get("purging", false)):
		return "purge"
	return "armed" if bool(n2o.get("armed", false)) else "off"

static func word(st: String) -> String:
	return {"off": "OFF", "armed": "ARMED", "spray": "SPRAY", "purge": "PURGE", "cut": "CUT"}.get(st, "")

# Bottle content as a 0..1 fraction (0 for a bottle without a capacity).
static func bottle_fraction(n2o: Dictionary) -> float:
	var cap := float(n2o.get("capacity_kg", 0.0))
	return clampf(float(n2o.get("bottle_kg", 0.0)) / cap, 0.0, 1.0) if cap > 0.0 else 0.0

# The text after the state word: the bottle percent, or the cut reason in capitals while the kit is cut.
static func detail(n2o: Dictionary) -> String:
	if state(n2o) == "cut":
		return str(n2o.get("cut_reason", "")).to_upper()
	return "%d%%" % int(round(bottle_fraction(n2o) * 100.0))

static func label(n2o: Dictionary) -> String:
	var st := state(n2o)
	return "" if st == "" else "N2O %s  %s" % [word(st), detail(n2o)]

static func color(st: String, off_role := &"gauge_lamp_off") -> Color:
	match st:
		"armed": return UiTheme.role(&"warning")
		"spray", "purge": return UiTheme.role(&"info")
		"cut": return UiTheme.role(&"danger")
	return UiTheme.role(off_role)

static func spray_flash_on(t_s: float) -> bool:
	return fmod(t_s, SPRAY_FLASH_S * 2.0) < SPRAY_FLASH_S

# What the drawing shows, for a redraw-on-change signature (tach_gauge.gd).
static func signature(n2o: Dictionary, t_s: float) -> Array:
	var st := state(n2o)
	if st == "":
		return []
	return [st, detail(n2o), int(round(bottle_fraction(n2o) * 200.0)), st == "spray" and spray_flash_on(t_s)]

# Label centred on `center_x` (`top_y` = text baseline) and the bottle bar under it. Returns the height used (0 = no kit).
static func draw(canvas: CanvasItem, font: Font, center_x: float, top_y: float, n2o: Dictionary, font_size: int, bar_size: Vector2,
		t_s: float, off_role := &"gauge_lamp_off", track_role := &"cluster_track", shadow := false) -> float:
	var st := state(n2o)
	if st == "":
		return 0.0
	var text := label(n2o)
	var col := color(st, off_role)
	var size := font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
	var left := center_x - size.x * 0.5
	var text_col := col
	if st == "spray":
		# Spraying: a filled box behind the word, flashing, so it reads at a glance.
		var pad := font_size * 0.3
		var box := Rect2(left - pad, top_y - font_size * 0.95, size.x + pad * 2.0, font_size * 1.25)
		if spray_flash_on(t_s):
			canvas.draw_rect(box, col)
			text_col = UiTheme.role(&"text_on_accent")
		else:
			canvas.draw_rect(box, col, false, maxf(1.5, font_size * 0.12))
	if shadow and text_col != UiTheme.role(&"text_on_accent"):
		canvas.draw_string(font, Vector2(left + 1.0, top_y + 1.0), text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, UiTheme.role(&"hud_shadow"))
	canvas.draw_string(font, Vector2(left, top_y), text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, text_col)
	var bar_top := top_y + font_size * 0.45
	var bar_left := center_x - bar_size.x * 0.5
	canvas.draw_rect(Rect2(bar_left, bar_top, bar_size.x, bar_size.y), UiTheme.role(track_role))
	canvas.draw_rect(Rect2(bar_left, bar_top, bar_size.x * bottle_fraction(n2o), bar_size.y), col if st != "off" else UiTheme.role(&"info"))
	return font_size * 0.45 + bar_size.y
