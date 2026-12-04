extends CanvasLayer
# game/scripts/loading_overlay.gd - the full-screen loading screen shown while a
# world is starting up (RgSimulation.get_init_status() reports "loading") and
# on a load error. Drawing only: main.gd hands it the status Dictionary every
# frame; this node decides nothing. Everything shown is a real number from
# rg::StartupProgress (R9): the stage, resident L0 tiles, required tiles still
# missing, fetches in flight, failed fetches and priming ticks done of total.
# The four start-up stages are listed with their state (done / current /
# waiting) and the bar is a REAL fraction: spawn-area tiles resident out of the
# gate's key set (gate_total, its first missing count) while streaming, then
# priming ticks (prime_done / prime_total) - opening and spawning have no known
# total, so no bar is drawn for them rather than an invented one.
# The data attribution line (data/credits.json, via RgShell) sits at the foot.
# A future XR build shows the same numbers on a world-space panel.

# The attribution line (rg::attribution_line) shown at the foot; set by main.gd.
var attribution_line: String = ""

var _panel: ColorRect
var _title: Label
var _where: Label
var _steps: VBoxContainer
var _bar: ProgressBar
var _body: Label
var _footer: Label
var _attribution: Label

const UiTheme := preload("res://scripts/ui/ui_theme.gd")
const UiIcons := preload("res://scripts/ui/ui_icons.gd")

# FARM-8 look: the dark menu ground, thin white words, no boxes; the stages are a short list (a check for what is done, white for
# the current one, muted for what waits) and the bar is a thin white line. The numbers stay real (rg::StartupProgress).
var _step_rows: Array = [] # per stage: {"row": HBoxContainer, "mark": TextureRect, "label": Label}

func _ready() -> void:
	layer = 10
	_panel = ColorRect.new()
	UiTheme.bind(_panel, &"color", &"surface_screen")
	_panel.set_anchors_preset(Control.PRESET_FULL_RECT)
	add_child(_panel)

	# Column: the centred content above the attribution, so the two never overlap.
	var column := VBoxContainer.new()
	column.set_anchors_preset(Control.PRESET_FULL_RECT)
	column.offset_left = 24
	column.offset_right = -24
	column.offset_bottom = -14
	_panel.add_child(column)
	var centre := CenterContainer.new()
	centre.size_flags_vertical = Control.SIZE_EXPAND_FILL
	column.add_child(centre)
	var box := VBoxContainer.new()
	box.alignment = BoxContainer.ALIGNMENT_CENTER
	box.add_theme_constant_override("separation", 10)
	centre.add_child(box)

	_title = Label.new()
	_title.add_theme_font_size_override("font_size", 34)
	_title.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	box.add_child(_title)

	_where = Label.new()
	_where.add_theme_font_size_override("font_size", 20)
	_where.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	UiTheme.text(_where, &"text_muted")
	box.add_child(_where)

	_steps = VBoxContainer.new()
	_steps.add_theme_constant_override("separation", 0)
	_steps.alignment = BoxContainer.ALIGNMENT_CENTER
	box.add_child(_steps)
	for _stage in STAGES:
		var row := HBoxContainer.new()
		row.add_theme_constant_override("separation", 8)
		row.alignment = BoxContainer.ALIGNMENT_CENTER
		var mark := UiIcons.rect(&"check", 18.0)
		row.add_child(mark)
		var label := Label.new()
		label.add_theme_font_size_override("font_size", 18)
		row.add_child(label)
		_steps.add_child(row)
		_step_rows.append({"row": row, "mark": mark, "label": label})

	_bar = ProgressBar.new()
	_bar.custom_minimum_size = Vector2(520, 4)
	_bar.show_percentage = false
	_bar.min_value = 0.0
	_bar.max_value = 1.0
	_bar.visible = false
	var track := StyleBoxFlat.new()
	track.bg_color = UiTheme.role(&"gauge_track")
	track.set_corner_radius_all(2)
	var fill := StyleBoxFlat.new()
	fill.bg_color = UiTheme.role(&"text")
	fill.set_corner_radius_all(2)
	_bar.add_theme_stylebox_override("background", track)
	_bar.add_theme_stylebox_override("fill", fill)
	box.add_child(_bar)

	_body = Label.new()
	_body.add_theme_font_size_override("font_size", 16)
	_body.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	UiTheme.text(_body, &"text_muted")
	box.add_child(_body)

	_footer = Label.new()
	_footer.add_theme_font_size_override("font_size", 16)
	_footer.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	UiTheme.text(_footer, &"text_muted")
	box.add_child(_footer)

	_attribution = Label.new()
	_attribution.add_theme_font_size_override("font_size", 13)
	_attribution.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_attribution.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	UiTheme.text(_attribution, &"text_muted")
	column.add_child(_attribution)
	visible = false

var _engine_stage_started_s := -1.0 # when the engine-map stage began (time-left estimate)

# rg::StartupProgress stages, in the order a load goes through them.
const STAGES := ["opening", "waiting_for_gate", "priming", "spawning", "engine_maps", "terrain_view"]
const STAGE_TEXT := {
	"opening": "Terrain store",
	"waiting_for_gate": "Terrain at the spawn",
	"priming": "Physics tiles",
	"spawning": "Car",
	"engine_maps": "Engine maps",
	"terrain_view": "Terrain view",
	"done": "Starting",
}

# `footer`: the line about what the keys do ("" = none). `place`: where the car
# is going ("" = nothing to say, e.g. the flat scene).
func show_loading(world_label: String, st: Dictionary, elapsed_s: float, footer: String = "", place: String = "") -> void:
	visible = true
	_attribution.text = attribution_line
	_title.text = "Loading %s" % world_label
	_where.text = place
	_where.visible = place != ""
	_steps.visible = true
	var stage: String = str(st.get("stage", "?"))
	var current: int = STAGES.find(stage)
	for i in range(STAGES.size()):
		var done: bool = (stage == "done" and STAGES[i] != "terrain_view") or (current >= 0 and i < current)
		var row: Dictionary = _step_rows[i]
		var label: Label = row["label"]
		var mark: TextureRect = row["mark"]
		label.text = STAGE_TEXT[STAGES[i]]
		mark.modulate.a = 0.6 if done else 0.0 # the check keeps its width, so the words do not jump
		label.modulate.a = 0.55 if done else (1.0 if i == current else 0.4)
	var total: int = int(st.get("prime_total", 0))
	var gate_total: int = int(st.get("gate_total", 0))
	var engine_total: int = int(st.get("engine_maps_total", 0))
	var view_total: int = int(st.get("view_total", 0))
	_bar.visible = (stage == "priming" and total > 0) or (stage == "waiting_for_gate" and gate_total > 0) or (stage == "engine_maps" and engine_total > 0) or (stage == "terrain_view" and view_total > 0)
	if stage == "priming" and total > 0:
		_bar.value = clampf(float(st.get("prime_done", 0)) / float(total), 0.0, 1.0)
	elif stage == "engine_maps" and engine_total > 0:
		_bar.value = clampf(float(st.get("engine_maps_done", 0)) / float(engine_total), 0.0, 1.0)
	elif stage == "terrain_view" and view_total > 0:
		_bar.value = clampf(float(st.get("view_done", 0)) / float(view_total), 0.0, 1.0)
	elif _bar.visible:
		# Spawn-area tiles resident out of the gate's full key set (gate_total).
		_bar.value = clampf(float(gate_total - int(st.get("missing_required", 0))) / float(gate_total), 0.0, 1.0)
	var lines := PackedStringArray()
	lines.append("L0 tiles resident %d   required missing %d   in flight %d   failed %d" % [
		int(st.get("resident_l0", 0)), int(st.get("missing_required", 0)),
		int(st.get("inflight", 0)), int(st.get("failed", 0))])
	if stage == "waiting_for_gate" and gate_total > 0:
		lines.append("spawn area tiles %d / %d" % [gate_total - int(st.get("missing_required", 0)), gate_total])
	if stage == "terrain_view":
		# The first terrain build derives the coarse LOD tiles: a chunk counter so the screen is never silent.
		lines.append("terrain chunks %d / %d" % [int(st.get("view_done", 0)), view_total])
	if total > 0:
		lines.append("priming ticks %d / %d" % [int(st.get("prime_done", 0)), total])
	if stage == "engine_maps":
		# A map-cache miss builds the engine's maps from its cycle model: say which engine, how far, how long is left.
		var engine_title: String = str(st.get("engine_title", ""))
		if engine_title != "":
			lines.append("building engine: %s" % engine_title)
		if _engine_stage_started_s < 0.0:
			_engine_stage_started_s = elapsed_s
		if engine_total > 0:
			var done: int = int(st.get("engine_maps_done", 0))
			var line := "engine map points %d / %d" % [done, engine_total]
			if done > 0 and done < engine_total:
				var left_s: float = (elapsed_s - _engine_stage_started_s) * float(engine_total - done) / float(done)
				line += "   about %d s left" % int(ceil(left_s))
			lines.append(line)
			lines.append("Esc cancels the load")
		else:
			lines.append("checking cached engine maps")
		for swap_line in st.get("swap_lines", PackedStringArray()):
			lines.append(str(swap_line))
	else:
		_engine_stage_started_s = -1.0
	lines.append("%.1f s" % elapsed_s)
	_body.text = "\n".join(lines)
	_footer.text = footer

func show_error(world_label: String, message: String, footer: String = "F8 switches to the other world") -> void:
	visible = true
	_attribution.text = attribution_line
	_title.text = "%s failed to load" % world_label
	_where.visible = false
	_steps.visible = false
	_bar.visible = false
	_body.text = message
	_footer.text = footer

func hide_overlay() -> void:
	visible = false
