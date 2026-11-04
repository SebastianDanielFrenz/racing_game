// game/shaders/field/field_ground.gdshaderinc - the low field tier's ground (fields plan F4, docs/fields_plan.md 2.3): the colour of the
// field under this pixel, from the id raster and the field table, over the terrain's own albedo. The farm's farm_region_ground
// (docs/farm/rendering.md section 7, stage 4) for the one case racing_game has: every field is UNSIMULATED (table flag 0x10, a
// colour from the crop calendar, no model, no work pages). Included by terrain.gdshader and called from its natural-ground branch;
// with field_region_on == 0 (graphics.field_detail off or colour) the call costs a uniform compare.
//
// What it draws, in order: the field's far colour (table T0, display space, linear = c * c); within soil_range_m of the camera the
// colour is modulated by the terrain's own grain (the layer's brightness against its mean, clamped 0.7..1.3, the farm's rule for an
// unsimulated field) and by a soil texture over its mean colour, weighted by the bare share of the ground (1 - T2.B, the row's cover),
// so a bare seedbed shows soil and a closed crop does not; the edge from the raster's signed distance over the pixel footprint
// (cover = sd / footprint + 0.5, a straight edge is exact to the byte step); the wetness from T0.A is handed back for the wet look.
// Beyond field_region_fade the tier fades out and the F3 colour tier (vertex colours, terrain.gdshader) draws the field.
//
// `own` tells the caller the raster has the pixel (a texel within range of a field, inside the fade): the vertex colours' field mix
// is then switched off for it, so the 1 m staircase of the colour tier cannot show outside the exact outline. Where a page is not
// installed yet, or no field is near, `own` stays 0 and the colour tier shows as before.
//
// Soil layers of field_soil_albedo (data/textures/field_*, game/scripts/field/field_soil_textures.gd): 0 plough soil, 1 fine soil,
// 2 stubble, 3 straw. A row picks one: residue cover (T3.A) over half -> stubble, loosening (T3.B) over half -> plough, else fine.

#include "res://shaders/field/field_region.gdshaderinc"

global uniform sampler2DArray field_soil_albedo : source_color, filter_linear_mipmap_anisotropic, repeat_enable;

// Metres of one repeat of a soil texture (the farm: 1024 / 16 per page tile, 4 m) [AS]. A power of two up to 1024, so the floating
// origin's rg_origin_mod (the render origin modulo 1024 m) leaves the repeats where they were.
const float FIELD_SOIL_TILE_M = 4.0;

// world: the fragment in the render frame; p: its session position modulo 1024 m (terrain.gdshader session_xy); mean_ground: the
// natural layers' mean colour here (the grain's reference); albedo: the terrain's own result, mixed in place; keep: 1 minus the
// rock weight, so steep faces stay rock. w: how far the pixel is field ground; wet_v: that field's wetness (T0.A); own: see the header.
// Called with its derivatives first (fwidth) and before any early return that depends on the lookup.
void field_ground(vec3 world, vec2 p, float dist, vec3 mean_ground, float keep, inout vec3 albedo, out float w, out float wet_v, out float own) {
	w = 0.0;
	wet_v = 0.0;
	own = 0.0;
	vec2 rel = vec2(-world.z, -world.x);
	float fpx = max(length(fwidth(rel)), 0.02);
	if (field_region_on == 0 || dist >= field_region_fade.y) { return; }
	int level = dist < field_region_reach.x ? 0 : 1;
	int row;
	float sd;
	field_region_lookup(level, rel, row, sd);
	if (row < 0) { return; }
	vec4 t0;
	vec4 t1;
	field_region_row(row, t0, t1);
	int flags = int(t1.g * 255.0 + 0.5);
	// bit 5: a source holds the field's detail (the farm's claimed bit): its own ground draws it. Bit 4 clear: a simulated field, the
	// same. racing_game's default look sets neither.
	if ((flags & 32) != 0 || (flags & 16) == 0) { return; }
	float fade = 1.0 - smoothstep(field_region_fade.x, field_region_fade.y, dist);
	own = fade;
	float cover = clamp(0.5 + sd / fpx, 0.0, 1.0);
	if (cover <= 0.0) { return; }
	vec3 lin = field_albedo(t0.rgb);
	float soil_w = field_region_soil_range > 0.0 ? 1.0 - smoothstep(0.5 * field_region_soil_range, field_region_soil_range, dist) : 0.0;
	if (soil_w > 0.0) {
		// the terrain's own grain, as a brightness only
		float grain = clamp(dot(albedo, vec3(0.333)) / max(dot(mean_ground, vec3(0.333)), 0.01), 0.7, 1.3);
		lin *= mix(1.0, grain, soil_w);
		vec4 t2;
		vec4 t3;
		field_region_row_tail(row, t2, t3);
		float bare = 1.0 - t2.b;
		if (bare > 0.01) {
			float layer = t3.a > 0.5 ? 2.0 : (t3.b > 0.5 ? 0.0 : 1.0);
			vec3 tex = texture(field_soil_albedo, vec3(p / FIELD_SOIL_TILE_M, layer)).rgb;
			vec3 mean_tex = textureLod(field_soil_albedo, vec3(0.5, 0.5, layer), 16.0).rgb;
			lin *= mix(vec3(1.0), clamp(tex / max(mean_tex, vec3(0.02)), vec3(0.4), vec3(1.8)), soil_w * bare);
		}
	}
	w = cover * fade * keep;
	albedo = mix(albedo, lin, w);
	wet_v = t0.a;
}
