extends SceneTree
# Hypercar B cockpit (owner 2026-12-12): which car gets which common parts, the N2O bay, the selector and the lamps.
# godot --headless --path game --script res://scripts/hyper_b_cockpit_test.gd
# Recorded sabotages (each makes this test fail):
#  S1 cockpit_common.gd update_conditional without the "cover" block: the blank plate stays over the N2O switch.
#  S2 cockpit_common.gd selector_slot without the park lock branch: P shows as N.
#  S3 car_mesh_merge.gd without the "rg_keep_separate" test: the blank plate is baked into the cabin and cannot hide.
#  S5 cockpit_common.gd without the enlarge_legend call on the mount: the Hypercar B legends stay 3 mm (2 px from the seat).
#  S4 LAYOUTS giving car_hyper_b.glb the first hypercar's layout: wrong parts (hazard, horn, stalks, ...) mount.
const Cockpit := preload("res://scripts/cockpit_common.gd")
const MeshMerge := preload("res://scripts/car_mesh_merge.gd")
class FakeSim extends Node:
	var powertrain := {}
	var channels := {}
	func get_vehicle_powertrain(_vehicle: String) -> Dictionary: return powertrain
	func get_control(c: String) -> float: return float(channels.get(c,0.0))
	func get_vehicle_gauge_info(_vehicle: String) -> Dictionary: return {}
	func is_running() -> bool: return false
var failures := 0
func check(value: bool, message: String) -> void:
	if not value:
		failures += 1
		push_error(message)
func _initialize() -> void: call_deferred("run")

func model_path(car: String) -> String:
	return ProjectSettings.globalize_path("res://../external/physics_sim/data/models/%s/%s.glb" % [car,car])
func load_model(car: String) -> Node3D:
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	check(doc.append_from_file(model_path(car),state) == OK,car+" GLB loads")
	return doc.generate_scene(state)
func ids(car: Node3D) -> Array:
	var out: Array = []
	for n in car.find_children("cockpit_*","Node3D",true,false): out.append(str(n.name).trim_prefix("cockpit_"))
	out.sort()
	return out
# The text's extent on a mounted button: x across it, y up the text (metres).
func legend_size(car: Node3D, id: String, pid: String) -> Vector2:
	var box := AABB()
	var found := false
	for n in car.find_child("cockpit_"+id,true,false).find_children("*","MeshInstance3D",true,false):
		var mesh: Mesh = (n as MeshInstance3D).mesh
		for surface in range(mesh.get_surface_count()):
			var material := mesh.surface_get_material(surface)
			if material == null or material.resource_name != "legend_"+pid: continue
			for v in mesh.surface_get_arrays(surface)[Mesh.ARRAY_VERTEX]:
				if not found: box = AABB(v,Vector3.ZERO)
				box = box.expand(v)
				found = true
	return Vector2(box.size.x,box.size.z)

func run() -> void:
	check(Cockpit.has_layout("car_hyper.glb") and Cockpit.has_layout("car_hyper_b.glb"),"both hypercars have a layout")
	check(not Cockpit.has_layout("car_sedan.glb"),"no common cockpit on the sedan")
	check(Cockpit.layout_path("").ends_with("car_hyper_common.json"),"default layout is the first hypercar")

	# Without a simulation (garage preview): no N2O switch, the blank plate stays.
	var preview := load_model("car_hyper_b")
	root.add_child(preview)
	Cockpit.attach_to(preview,null,"",model_path("car_hyper_b"))
	await process_frame
	check(ids(preview) == ["aero","am","eco","epb","lc","normal","racing","sport","start","tc"],"garage parts: %s" % [ids(preview)])
	check((preview.find_child("n2o_blank",true,false) as Node3D).visible,"garage keeps the blank N2O plate")
	preview.free()

	var sim := FakeSim.new()
	root.add_child(sim)
	var car := load_model("car_hyper_b")
	root.add_child(car)
	var cockpit: Node3D = Cockpit.attach_to(car,sim,"car",model_path("car_hyper_b"))
	MeshMerge.merge(car,model_path("car_hyper_b").get_basename()+".rig.json")
	await process_frame
	check(ids(car) == ["aero","am","eco","epb","lc","n2o","normal","racing","sport","start","tc"],"driven car parts: %s" % [ids(car)])
	check(cockpit.mouse != null,"the Hypercar B controls are clickable")
	var cover := car.find_child("n2o_blank",true,false) as Node3D
	check(cover != null and cover.find_children("*","MeshInstance3D",true,false).size() >= 1,"the blank plate keeps its own mesh after the merge")

	var tc := car.find_child("cockpit_tc",true,false) as Node3D
	check(tc.get_parent().name == "socket_console_row_a" and tc.position.is_equal_approx(Vector3(0.017,0.0,-0.003)),"TC on row a, second from the left (%s)" % tc.position)

	var base := {"assist_fitted_bits":8,"traction_modes_available_bits":31,"traction_mode_effective":3,"drive_modes_available_bits":15,"drive_mode_effective":2,"gear":0,"engine_state":"Running"}
	# Legends large enough to read from the seat, inside the widened 25.6 mm cap. TC is left out: its vertex
	# array still holds the dropped car symbol's (unused) points.
	for id in [["lc","lc"],["aero","aero"],["am","am"],["eco","drive_mode_eco"],["normal","drive_mode_normal"],["sport","drive_mode_sport"],["racing","drive_mode_racing"]]:
		var size := legend_size(car,id[0],id[1])
		check(absf(size.y - 0.014) < 0.0005 and size.x > 0.015 and size.x <= 0.0231,"%s legend %s m" % [id[0],size])

	# No nitrous: the plate shows, the switch does not.
	sim.powertrain = base.duplicate()
	await process_frame
	check(cover.visible and not cockpit.is_part_shown("n2o"),"no kit: blank plate, no switch")
	sim.powertrain.nitrous_fitted = true
	await process_frame
	check(not cover.visible and cockpit.is_part_shown("n2o"),"kit fitted: switch instead of the plate")

	# Lamps on the art's own strips.
	check(cockpit.is_glowing("tc") and cockpit.is_glowing("sport") and not cockpit.is_glowing("eco") and not cockpit.is_glowing("normal"),"TC on and Sport lit")
	sim.powertrain.traction_mode_effective = 0
	sim.powertrain.drive_mode_effective = 0
	await process_frame
	check(not cockpit.is_glowing("tc") and cockpit.is_glowing("eco") and not cockpit.is_glowing("sport"),"TC off unlit, Eco lit")
	check(not cockpit.is_glowing("am"),"manual shifting: A/M unlit")
	sim.channels["assist.auto_shift"] = 1.0
	await process_frame
	check(cockpit.is_glowing("am"),"auto shifting: A/M lit")

	# Selector: P R N D front to rear, 25 mm steps toward the rear (glTF -z).
	var selector := car.find_child("gear_selector",true,false) as Node3D
	sim.powertrain.gear = 0
	await process_frame
	var n_z := selector.position.z
	var cases := [[{"park_lock_engaged":true},0,"gear_p"],[{"gear":-1},1,"gear_r"],[{"gear":0},2,"gear_n"],[{"gear":3},3,"gear_d"]]
	for c in cases:
		sim.powertrain = base.duplicate()
		sim.powertrain.merge(c[0],true)
		await process_frame
		check(cockpit.selector_position == c[1],"%s: slot %d, expected %d" % [c[0],cockpit.selector_position,c[1]])
		check(absf(selector.position.z - (n_z + (2 - c[1]) * 0.025)) < 1e-5,"%s: lever at %.4f" % [c[0],selector.position.z])
		for other in cases:
			check(cockpit.is_glowing(other[2]) == (other[2] == c[2]),"%s: dot %s" % [c[0],other[2]])
	# A selector car shows the selector letter, not the gearbox gear.
	check(Cockpit.selector_slot({"gear":4},"N") == 2 and Cockpit.selector_slot({"gear":0},"D3") == 3 and Cockpit.selector_slot({"gear":1},"R") == 1,"selector letters win over the gear")
	check(Cockpit.selector_slot({"park_lock_engaged":true,"gear":0},"") == 0,"park lock shows P")

	# The first hypercar is unchanged: none of the Hypercar B extras.
	var first := load_model("car_hyper")
	root.add_child(first)
	var first_cockpit: Node3D = Cockpit.attach_to(first,sim,"car",model_path("car_hyper"))
	await process_frame
	check(first.find_children("glow_*","MeshInstance3D",true,false).is_empty(),"car_hyper has no glow lamps")
	check(first_cockpit.selector_position == -1,"car_hyper has no selector")
	check(first_cockpit.mounted_count() == 19,"car_hyper still mounts 19 (18 + the N2O switch): %d" % first_cockpit.mounted_count())

	var small := legend_size(first,"lc","lc")
	check(small.y < 0.004,"car_hyper keeps the shared 3 mm legend: %s" % small)

	car.free(); first.free(); sim.free()
	await process_frame
	print("RG_HYPER_B_COCKPIT_TEST failures=%d" % failures)
	quit(1 if failures else 0)
