extends SceneTree
# Cabin screens on Hypercar B (rg/vehicle_display.h, vehicle_displays.gd): the display file loads, both display quads
# of the model carry a viewport texture, the centre screen shows the top menu and a stats page fed by live values,
# and a key action or a touch ray on the screen switches the page.
# godot --headless --path game --script res://scripts/vehicle_display_test.gd   (add `-- --capture <dir>` in a window
# for PNGs of the screens)
# Recorded sabotages (each seen to fail this test, then reverted; 2026-12-13):
#  T1 vehicle_displays.gd _feed without the "powertrain" group: "Power row shows 512" fails (shows "-").
#  T2 vehicle_displays.gd _corners with top-right and bottom-left swapped: "screen top-right corner" fails.
#  T3 vehicle_displays.gd handle_action without the display.input call: "next page key" fails.
const Displays := preload("res://scripts/vehicle_displays.gd")

class FakeSim extends Node:
	var power_kw := 512.4
	var nitrous_present := false
	func get_vehicle_powertrain(_v: String) -> Dictionary:
		return {"drive_power_kw": power_kw, "rpm": 6500.0, "boost_bar": 1.234, "fuel_flow_g_s": 41.26, "fuel_mass_kg": 40.0}
	func get_vehicle_nitrous(_v: String) -> Dictionary:
		if not nitrous_present:
			return {"present": false}
		return {"present": true, "state": "ARMED", "bottle_kg": 4.5, "bottle_bar": 62.0, "flow_g_s": 0.0, "charge_temperature_k": 300.15}
	func get_vehicle_thermal(_v: String) -> Dictionary:
		return {"present": true, "coolant_c": 92.0, "oil_c": 140.0, "fan_on": true}
	func get_vehicle_gauge_info(_v: String) -> Dictionary: return {}
	func is_running() -> bool: return false
	func get_control(_c: String) -> float: return 0.0
	func get_weather_state() -> Dictionary:
		return {"air_temp_c": 14.5}
	func get_vehicle_wheel_count(_v: String) -> int: return 4
	func get_wheel_name(_v: String, i: int) -> String: return ["FL", "FR", "RL", "RR"][i]
	func get_wheel_load_n(_v: String, i: int) -> float: return 3600.0 + 100.0 * i
	func get_wheel_slip_ratio(_v: String, _i: int) -> float: return 0.02
	func get_wheel_slip_angle(_v: String, _i: int) -> float: return 0.0
	func get_wheel_surface_name(_v: String, _i: int) -> String: return "asphalt"
	func get_damage_state() -> Dictionary:
		return {"present": true, "enabled": true, "parts": [
			{"id": "radiator", "label": "Radiator", "health": 1.0, "damaged": false, "seized": false},
			{"id": "head_gasket", "label": "Head gasket", "health": 0.42, "damaged": true, "seized": false}]}

var failures := 0
var checks := 0
func check(value: bool, message: String) -> void:
	checks += 1
	if not value:
		failures += 1
		push_error("FAILED: " + message)

func _initialize() -> void:
	call_deferred("run")

func model_path() -> String:
	return ProjectSettings.globalize_path("res://../external/physics_sim/data/models/car_hyper_b/car_hyper_b.glb")

func row(view: Dictionary, label: String) -> Dictionary:
	for r in view.get("rows", []):
		if r["label"] == label:
			return r
	return {}

func settle(displays: Node) -> void:
	displays._feed()
	displays._refresh()
	await process_frame

func run() -> void:
	check(ClassDB.class_exists("RgVehicleDisplay"), "the extension provides RgVehicleDisplay")
	check(Displays.has_displays(model_path()), "car_hyper_b has a display file")
	check(not Displays.has_displays(model_path().replace("car_hyper_b", "car_sedan")), "car_sedan has none")
	if failures > 0:
		quit(1)
		return
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	check(doc.append_from_file(model_path(), state) == OK, "car_hyper_b.glb loads")
	var car: Node3D = doc.generate_scene(state)
	root.add_child(car)
	var sim := FakeSim.new()
	root.add_child(sim)
	var displays := Node3D.new()
	displays.set_script(Displays)
	displays.set("simulation", sim)
	displays.set("vehicle_name", "car")
	car.add_child(displays)
	check(displays.setup(car, model_path()), "the display file loads and attaches: %s" % displays.last_error())
	check(displays.screen_ids() == ["cluster", "centre"], "two screens: %s" % [displays.screen_ids()])
	for node_name in ["instrument_cluster_display", "infotainment_display"]:
		var mesh := car.find_child(node_name, true, false) as MeshInstance3D
		var material := mesh.material_override as StandardMaterial3D if mesh != null else null
		check(material != null and material.albedo_texture is ViewportTexture, "%s shows a viewport texture" % node_name)
		check(mesh != null and mesh.has_meta("rg_keep_separate"), "%s stays out of the mesh merge" % node_name)
	check(Array(RgVehicleDisplay.input_actions()) == ["display_next", "display_previous", "display_select", "display_back"], "the four menu action ids")

	# The centre screen: top menu and a live stats page.
	await settle(displays)
	var view: Dictionary = displays.get_view("centre")
	check(view.get("page_id", "") == "power", "starts on the power page")
	var titles: Array = view["tabs"].map(func(t): return t["title"])
	check(titles == ["Power", "Temps", "Tyres", "Service"], "top menu: %s" % [titles])
	check(view["tabs"][0]["active"] and not view["tabs"][1]["active"], "the first tab is the active one")
	check(row(view, "Power").get("text", "") == "512" and row(view, "Power").get("unit", "") == "kW", "Power row shows 512 kW: %s" % [row(view, "Power")])
	check(row(view, "Boost").get("text", "") == "1.23", "Boost row shows 1.23")
	check(view["tabs"][3]["badge"] == "warning", "the Service tab carries the damaged head gasket's badge: %s" % view["tabs"][3]["badge"])
	check(int(view["total_rows"]) == 6 and not view["can_scroll_down"], "no nitrous rows without a kit")
	# Live: the value follows the simulation.
	sim.power_kw = 87.6
	sim.nitrous_present = true
	await settle(displays)
	view = displays.get_view("centre")
	check(row(view, "Power").get("text", "") == "88", "the power row follows the live value: %s" % [row(view, "Power")])
	check(int(view["total_rows"]) == 12 and view["can_scroll_down"], "the nitrous section appears with a kit")

	# Keys: the schema's menu actions.
	check(displays.handle_action("display_next"), "next page key")
	view = displays.get_view("centre")
	check(view["page_id"] == "temps", "next page key shows Temps: %s" % view["page_id"])
	check(row(view, "Oil").get("severity", "") == "warning", "oil at 140 C is past the warning limit")
	check(row(view, "Fan").get("text", "") == "On", "fan text")
	check(displays.handle_action("display_previous") and displays.get_view("centre")["page_id"] == "power", "previous page key")
	check(displays.handle_action("display_select") and int(displays.get_view("centre")["first_row"]) == 6, "select scrolls a screenful")
	check(row(displays.get_view("centre"), "State").get("text", "") == "ARMED", "nitrous state after scrolling")
	check(displays.handle_action("display_back") and int(displays.get_view("centre")["first_row"]) == 0, "back scrolls to the top")
	check(not displays.handle_action("horn"), "another action id does nothing")

	# The screen's fractions sit where the model's quad is (car_hyper_b.glb, infotainment_display: UV (0,0) at
	# (0.12, 0.6725, 0.7535), UV (1,0) at (-0.16, 0.6725, 0.7535) in the model's own frame): u runs to the car's right,
	# v down.
	check(displays.screen_point("centre", 0.0, 0.0).distance_to(car.global_transform * Vector3(0.12, 0.6725, 0.7535)) < 1e-4, "screen top-left corner: %s" % displays.screen_point("centre", 0.0, 0.0))
	check(displays.screen_point("centre", 1.0, 0.0).distance_to(car.global_transform * Vector3(-0.16, 0.6725, 0.7535)) < 1e-4, "screen top-right corner: %s" % displays.screen_point("centre", 1.0, 0.0))
	# Touch: a ray from the driver's side onto the Tyres tab (third of four, in the menu strip).
	var eye: Vector3 = displays.screen_point("centre", 0.5, 0.5) + (car.global_transform.basis * Vector3(0.1, 0.25, -0.6))
	var target: Vector3 = displays.screen_point("centre", 0.62, 0.08)
	check(displays.touch_ray(eye, (target - eye).normalized()), "the ray meets the centre screen")
	check(displays.get_view("centre")["page_id"] == "tyres", "touch on the Tyres tab: %s" % displays.get_view("centre")["page_id"])
	check(row(displays.get_view("centre"), "Front left").get("text", "") == "3.6", "front-left wheel load 3.6 kN: %s" % [row(displays.get_view("centre"), "Front left")])
	target = displays.screen_point("centre", 0.9, 0.08)
	displays.touch_ray(eye, (target - eye).normalized())
	view = displays.get_view("centre")
	check(view["page_id"] == "service" and view["kind"] == "maintenance", "touch on the Service tab")
	check(view["rows"][0]["label"] == "Head gasket" and view["rows"][0]["text"] == "42 %", "the damaged part leads the list: %s" % [view["rows"][0]])
	check(not displays.touch_ray(eye, Vector3(0, 1, 0)), "a ray past the screen meets nothing")
	# The cluster screen is not a touch screen.
	target = displays.screen_point("cluster", 0.5, 0.5)
	displays.touch_ray(eye, (target - eye).normalized())
	check(displays.get_view("centre")["page_id"] == "service", "a ray on the cluster changes nothing")

	var args := OS.get_cmdline_user_args()
	var at := args.find("--capture")
	if at >= 0 and at + 1 < args.size() and DisplayServer.get_name() != "headless":
		var dir := args[at + 1]
		DirAccess.make_dir_recursive_absolute(dir)
		for page in ["power", "temps", "tyres", "service"]:
			displays.display.set_page("centre", page)
			await settle(displays)
			await process_frame
			await RenderingServer.frame_post_draw
			displays.get_node("Display_centre").get_texture().get_image().save_png(dir.path_join("centre_%s.png" % page))
		await RenderingServer.frame_post_draw
		displays.get_node("Display_cluster").get_texture().get_image().save_png(dir.path_join("cluster.png"))
		print("captured to ", dir)

	print("vehicle_display_test: %d checks, %d failed" % [checks, failures])
	quit(1 if failures > 0 else 0)
