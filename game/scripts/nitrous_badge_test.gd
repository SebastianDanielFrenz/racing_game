extends SceneTree
# N2O cockpit display (owner 2026-12-11): the badge's states, words and bottle fraction, and the digital cluster reading
# RgSimulation.get_vehicle_nitrous. A car without a kit shows nothing.
# Run: godot --headless --path game --script res://scripts/nitrous_badge_test.gd
const Badge := preload("res://scripts/nitrous_badge.gd")
const Cluster := preload("res://scripts/digital_cluster.gd")
const UiTheme := preload("res://scripts/ui/ui_theme.gd")

class FakeSim extends Node:
	var n2o := {}
	func is_running() -> bool: return true
	func get_step_count() -> int: return 100
	func get_vehicle_gauge_info(_n: String) -> Dictionary: return {"fuel_capacity_kg": 0.0}
	func get_streaming_status() -> Dictionary: return {}
	func get_vehicle_thermal(_n: String) -> Dictionary: return {}
	func get_control(_c: String) -> float: return 0.0
	func get_vehicle_ground_speed_mps(_n: String) -> float: return 20.0
	func get_vehicle_powertrain(_n: String) -> Dictionary: return {"engine_state": "Running", "rpm": 4000.0, "gear": 3}
	func get_vehicle_nitrous(_n: String) -> Dictionary: return n2o

# Calls the badge from inside _draw (the only place drawing is allowed) and keeps the height it used.
class Probe extends Control:
	var n2o := {}
	var used := -1.0
	func _draw() -> void:
		used = Badge.draw(self, get_theme_default_font(), 100.0, 40.0, n2o, 16, Vector2(100, 6), 0.0)

var failures := 0
func check(value: bool, message: String) -> void:
	if not value:
		failures += 1
		push_error(message)

func _initialize() -> void:
	call_deferred("run")

func kit(extra: Dictionary) -> Dictionary:
	var d := {"present": true, "armed": false, "spraying": false, "purging": false, "cut_reason": "", "bottle_kg": 5.0, "capacity_kg": 6.8}
	d.merge(extra, true)
	return d

func run() -> void:
	# States and words.
	check(Badge.state({}) == "" and Badge.label({}) == "" and Badge.signature({}, 0.0).is_empty(), "no kit: no state, no label")
	check(Badge.state({"present": false, "armed": true}) == "", "present false wins over armed")
	check(Badge.state(kit({})) == "off" and Badge.label(kit({})) == "N2O OFF  74%", "off: %s" % Badge.label(kit({})))
	check(Badge.state(kit({"armed": true})) == "armed" and Badge.label(kit({"armed": true})).begins_with("N2O ARMED"), "armed")
	check(Badge.state(kit({"armed": true, "spraying": true})) == "spray", "spraying beats armed")
	check(Badge.state(kit({"purging": true})) == "purge", "purge")
	var cut := kit({"armed": true, "spraying": true, "cut_reason": "bottle pressure"})
	check(Badge.state(cut) == "cut" and Badge.label(cut) == "N2O CUT  BOTTLE PRESSURE", "cut shows the reason: %s" % Badge.label(cut))
	check(is_equal_approx(Badge.bottle_fraction(kit({"bottle_kg": 3.4})), 0.5), "bottle fraction")
	check(Badge.bottle_fraction(kit({"capacity_kg": 0.0})) == 0.0, "no capacity: empty bottle bar")
	# Each state looks different.
	var colours := {}
	for st in ["off", "armed", "spray", "cut"]:
		colours[Badge.color(st)] = st
	check(colours.size() == 4, "off/armed/spray/cut have four different colours")
	check(Badge.color("armed") == UiTheme.role(&"warning") and Badge.color("cut") == UiTheme.role(&"danger"), "armed amber, cut red")
	# Spraying flashes: the redraw signature changes with time only while spraying.
	var spray := kit({"armed": true, "spraying": true})
	check(Badge.signature(spray, 0.1) != Badge.signature(spray, 0.35), "spraying signature flashes")
	check(Badge.signature(kit({"armed": true}), 0.1) == Badge.signature(kit({"armed": true}), 0.35), "armed signature is steady")
	check(Badge.signature(kit({}), 0.0) != Badge.signature(kit({"armed": true}), 0.0), "arming changes the signature")

	# Drawing: nothing without a kit, a label + bar with one.
	var probe := Probe.new()
	probe.size = Vector2(300, 100)
	root.add_child(probe)
	probe.queue_redraw()
	await process_frame
	await process_frame
	check(probe.used == 0.0, "no kit draws nothing (%s)" % probe.used)
	probe.n2o = spray
	probe.queue_redraw()
	await process_frame
	await process_frame
	check(probe.used > 8.0, "a kit draws label and bottle bar (%s)" % probe.used)

	# The digital cluster reads the simulation.
	var sim := FakeSim.new()
	root.add_child(sim)
	var cluster := Cluster.new()
	cluster.simulation = sim
	cluster.vehicle_name = "car"
	root.add_child(cluster)
	cluster._process_body(0.1)
	check(Badge.state(cluster.nitrous) == "", "cluster: car without a kit shows nothing")
	sim.n2o = kit({"armed": true})
	cluster._process_body(0.1)
	check(Badge.state(cluster.nitrous) == "armed", "cluster follows arming")
	sim.n2o = spray
	cluster._process_body(0.1)
	check(Badge.state(cluster.nitrous) == "spray", "cluster follows spraying")
	sim.n2o = {"present": false}
	cluster._process_body(0.1)
	check(Badge.state(cluster.nitrous) == "", "cluster: kit removed shows nothing")

	if failures == 0:
		print("nitrous_badge_test: PASS")
	else:
		print("nitrous_badge_test: FAIL (%d)" % failures)
	quit(1 if failures > 0 else 0)
