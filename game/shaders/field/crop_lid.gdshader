// game/shaders/field/crop_lid.gdshader - the canopy lid of the medium and high field tiers (fields plan F5, docs/fields_plan.md 2.2): the
// terrain's own L0 chunk meshes drawn a second time, lifted to the top of the crop out to field_crop_reach.z (the farm's crop_lid.gdshader
// on the table path). Opaque and no discard, so early Z keeps working and the ground under it is not shaded; a low cover mixes the soil
// in through the canopy tile instead of holes.
//
// Everything about the crop is read per vertex from the field row under it (field_crop.gdshaderinc). A field edge is a slanted wall
// one grid step wide; a vertex that carries no crop sinks under the ground, so the lid never fights it for depth, and past the lid range
// the whole lid is under the ground before its chunk goes.
//
// Height: among the tufts the lid is the floor of the stand, field_lid.y of the crop's height, low and dark; it rises to the whole
// height over field_lid_rise (shares of the reach of the outermost tier standing out of it - the billboards' reach where the tier has
// billboards, so their clumps stand on a low lid and the lid only closes over them where they end).
shader_type spatial;
render_mode cull_disabled, diffuse_lambert, specular_disabled, world_vertex_coords;

#include "res://shaders/field/field_crop.gdshaderinc"
#include "res://shaders/field/crop_light.gdshaderinc"

global uniform sampler2DArray field_soil_albedo : source_color, filter_linear_mipmap_anisotropic, repeat_enable;

// field_ground.gdshaderinc's soil repeat and its fine-soil layer.
const float FIELD_LID_SOIL_TILE_M = 4.0;
const float FIELD_LID_SOIL_LAYER = 1.0;

varying vec3 v_col;
varying vec3 v_n;
varying float v_cover;
varying float v_weeds;
varying float v_lodged;
varying float v_h;
varying float v_near;
varying flat float v_tile;

// A source_color sample in linear light (sRGB-encoded under gl_compatibility, see terrain.gdshader's mean_colour).
vec3 field_lid_soil_linear(vec3 c) {
#if CURRENT_RENDERER == RENDERER_COMPATIBILITY
	return mix(pow((c + 0.055) / 1.055, vec3(2.4)), c / 12.92, lessThan(c, vec3(0.04045)));
#else
	return c;
#endif
}

void vertex() {
	vec3 w = VERTEX;
	vec2 rel = vec2(-w.z, -w.x);
	float dist = length(w - CAMERA_POSITION_WORLD);
	int look;
	vec4 t1;
	vec4 t2;
	vec4 t3;
	float sd;
	float h = 0.0;
	v_col = vec3(0.0);
	v_cover = 1.0;
	v_weeds = 0.0;
	v_lodged = 0.0;
	v_tile = -1.0;
	if (field_crop_tier.w > 0.5 && field_crop_row(rel, look, t1, t2, t3, sd) && sd > 0.0) {
		h = field_crop_height(t1);
		v_col = field_crop_colour(look, t2, t3);
		v_tile = field_canopy_layer(look, t2);
		v_cover = t2.b;
		v_weeds = t3.r;
		v_lodged = t3.g;
	}
	v_h = h;
	float reach = field_crop_standing_reach();
	float rise = reach > 0.0 ? smoothstep(field_lid_rise.x * reach, field_lid_rise.y * reach, dist) : 1.0;
	v_near = 1.0 - rise;
	float lift = -field_lid.w;
	if (h >= field_lid.x) {
		float range = field_crop_reach.z;
		lift = mix(-field_lid.w, h * mix(field_lid.y, 1.0, rise), 1.0 - smoothstep(field_lid.z * range, range, dist));
	}
	VERTEX.y += lift;
	v_n = NORMAL;
}

void fragment() {
	vec3 w = (INV_VIEW_MATRIX * vec4(VERTEX, 1.0)).xyz;
	vec2 pos = field_crop_pos1024(vec2(-w.z, -w.x));
	vec2 uv = pos / field_canopy_tile_m;
	vec3 albedo = v_col;
	if (v_tile >= 0.0) {
		vec4 tile = texture(field_canopy, vec3(uv, v_tile));
		albedo *= (tile.rgb * 2.0) * (1.0 + field_lid_macro.y * (texture(field_canopy, vec3(uv * field_lid_macro.x, v_tile)).a - 0.5));
		vec3 to_cam = normalize(CAMERA_POSITION_WORLD - w);
		float tall = smoothstep(field_lid_depth.x, field_lid_depth.y, v_h);
		float texels = length(fwidth(uv)) * 512.0;
		float cover = field_cover_mask(field_seen_cover(v_cover, abs(to_cam.y), 1.0), tile.a, texels);
		if (cover < 1.0) {
			vec3 soil = field_lid_soil_linear(texture(field_soil_albedo, vec3(pos / FIELD_LID_SOIL_TILE_M, FIELD_LID_SOIL_LAYER)).rgb);
			// Between tall plants a view ends on the shade of the stand, not on the soil.
			albedo = mix(mix(soil, albedo * field_lid_depth.z, tall), albedo, cover);
		}
		albedo = field_weed_over(albedo, v_weeds, v_cover, uv);
		if (v_lodged > 0.02) {
			// a lodged patch is flat and shows the pale undersides
			albedo *= 1.0 + 0.25 * smoothstep(1.0 - v_lodged - 0.15, 1.0 - v_lodged + 0.15, tile.a);
		}
		// Under the tufts the lid is the inside of the stand: dark, and the tufts stand out of it.
		albedo *= mix(1.0, field_lid_depth.w, v_near * tall);
	} else {
		// the slanted wall at a field's edge, where the flat varying came from a vertex without crop: soil
		albedo = field_lid_soil_linear(texture(field_soil_albedo, vec3(pos / FIELD_LID_SOIL_TILE_M, FIELD_LID_SOIL_LAYER)).rgb);
	}
	ALBEDO = field_crop_out(albedo);
	ROUGHNESS = 0.85;
	SPECULAR = 0.2;
	NORMAL = normalize((VIEW_MATRIX * vec4(v_n, 0.0)).xyz);
	if (!FRONT_FACING) { NORMAL = -NORMAL; }
}
