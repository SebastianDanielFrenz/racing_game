extends RefCounted
# game/scripts/field/field_crop_materials.gd - the five ShaderMaterials of the medium and high field tiers (fields plan F5): the full and
# the quarter density of the tufts (crop_tuft.gdshader; RgFieldCropView.open sets thin_out, side and density_width on them), the small and
# the big cell of the billboards (crop_billboard.gdshader; it sets cell_index) and the canopy lid (crop_lid.gdshader). RgFieldCropView
# holds only RIDs, so the caller keeps this dictionary of materials alive as long as the view is open.

const TuftShader := preload("res://shaders/field/crop_tuft.gdshader")
const BillboardShader := preload("res://shaders/field/crop_billboard.gdshader")
const LidShader := preload("res://shaders/field/crop_lid.gdshader")

static func make() -> Dictionary:
	return {
		"tuft_full": _material(TuftShader),
		"tuft_quarter": _material(TuftShader),
		"billboard_small": _material(BillboardShader),
		"billboard_big": _material(BillboardShader),
		"lid": _material(LidShader),
	}

# The RIDs RgFieldCropView.open takes.
static func rids(materials: Dictionary) -> Dictionary:
	var out := {}
	for k in materials:
		out[k] = (materials[k] as ShaderMaterial).get_rid()
	return out

static func _material(shader: Shader) -> ShaderMaterial:
	var m := ShaderMaterial.new()
	m.shader = shader
	return m
