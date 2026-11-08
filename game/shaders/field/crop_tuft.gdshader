// game/shaders/field/crop_tuft.gdshader - near crop tufts of the medium and high field tiers (fields plan F5, docs/fields_plan.md 2.2):
// the farm's crop_tuft.gdshader on the table path (field_crop.gdshaderinc). Opaque ribbons, one static MultiMesh per density
// (RgFieldCropView), one instance of it per 16 m patch. The vertex shader decides what a tuft is from the field row under it - the crop
// by look and stage, a weed, or nothing; a tuft that is nothing collapses to a point, so no instance buffer ever changes.
//
// Density (as the farm): the quarter set is a subset of the full set (rg::tuft_layout); inside a full patch the tufts outside it thin
// out and the rest widen towards the full radius, so at the switch the two patches look the same.
//
// The far end: where the tier has billboards, a tuft stands while the camera is nearer to its crop cell's centre than the cell's swap
// distance (field_crop.gdshaderinc, the band); the billboard of that cell takes over at exactly that distance. Without billboards each
// tuft ends at its own distance over the last fifth of the reach and sinks into the lid (the farm's rule).
shader_type spatial;
render_mode cull_disabled, diffuse_lambert, specular_disabled;

#include "res://shaders/field/field_crop.gdshaderinc"
#include "res://shaders/field/crop_light.gdshaderinc"

uniform float density_width = 1.0;      // the quarter material: wider ribbons
uniform int thin_out = 1;               // the full material: tufts outside the quarter set thin out towards the full radius
uniform int side = 64;                  // tufts along a patch's side at full density

varying vec3 v_col;
varying flat float v_layer;
varying float v_shade;
varying float v_band;

float field_tuft_hash(vec2 p) {
	vec3 q = fract(vec3(p.xyx) * 0.1031);
	q += dot(q, q.yzx + 33.33);
	return fract((q.x + q.y) * q.z);
}

void vertex() {
	vec3 inst = (MODEL_MATRIX * vec4(0.0, 0.0, 0.0, 1.0)).xyz;
	vec2 rel = vec2(-inst.z, -inst.x);
	vec2 pos = field_crop_pos1024(rel);
	float dist = length(inst - CAMERA_POSITION_WORLD);
	int look;
	vec4 t1;
	vec4 t2;
	vec4 t3;
	float sd;
	float h = 0.0;
	float w = field_crop_tier.z;
	float vary = 0.5;
	float layer = 0.0;
	float lodged = 0.0;
	vec2 shift = vec2(0.0);
	v_col = vec3(0.0);
	if (field_crop_row(rel, look, t1, t2, t3, sd) && sd > 0.0) {
		h = field_crop_height(t1);
		layer = field_crop_layer(look, t2);
		v_col = field_crop_colour(look, t2, t3);
		w *= texelFetch(field_looks, ivec2(1, 16 + look), 0).a * 255.0 / 64.0;
		lodged = t3.g;
		float grown = h;
		float cover = t2.b;
		float rnd = field_tuft_hash(pos * 7.0);
		vary = fract(rnd * 7.31);
		// A weed stands in for the crop where the field's weeds are denser than this tuft's hash; weeds grow in nests and stand over
		// the crop (the farm's rule, with the row's weeds for the farm's 4 m cell).
		vec4 weed = texelFetch(field_looks, ivec2(4, 17), 0);
		vec2 wobble = 0.35 * field_weed_tile.w * vec2(sin(pos.y * 0.31), cos(pos.x * 0.37));
		float nest = field_tuft_hash(floor((pos + wobble) / field_weed_tile.w));
		if (rnd < max(t3.r - 0.08, 0.0) * weed.a * (0.3 + 1.4 * nest)) {
			layer = texelFetch(field_looks, ivec2(3, 17), 0).r * 255.0;
			v_col = weed.rgb * weed.rgb;
			h = max(h * field_weed_tile.z, field_tuft_young.w);
		} else {
			// A young crop is plants on rows: fewer tufts, narrow blades.
			if (fract(rnd * 3.77) > cover * field_tuft_young.z) { h = 0.0; }
			w *= mix(field_tuft_young.y, 1.0, smoothstep(0.0, field_tuft_young.x, grown));
		}
		// Row crops stand on their rows, and so does every crop while it is young. The row normal is the field's (T1.R, 256 steps over
		// 180 degrees from grid east), the pitch the look's; the rows are counted from the 1024 m lattice (pos), so they step where it does.
		vec4 snap = texelFetch(field_looks, ivec2(0, 16 + look), 0);
		if (texelFetch(field_looks, ivec2(2, 16 + look), 0).r > 0.5 || grown < field_tuft_young.x) {
			float ang = t1.r * 255.0 * (PI / 256.0);
			vec2 dir = vec2(cos(ang), sin(ang));
			float pitch = max(snap.a * 255.0 * 0.005, 0.05);
			float u = dot(dir, pos) / pitch;
			shift = dir * (floor(u) + 0.5 - u) * pitch;
		}
	}
	v_band = 0.0;
	if (field_crop_reach.x > 0.0) {
		// The band: this tuft's crop cell decides, by its centre's distance, the same number its billboard reads.
		ivec2 key = field_crop_cell_key(rel, field_crop_cells.x);
		float dc = field_crop_cell_dist(field_crop_cell_centre(key, field_crop_cells.x), field_crop_cam_rel(CAMERA_POSITION_WORLD));
		if (field_band_mode == 2) {
			if (dc >= field_crop_band.x + field_crop_band.y) { h = 0.0; }
			v_band = clamp((dc - field_crop_band.x) / max(field_crop_band.y, 1e-3), 0.0, 1.0);
		} else if (dc >= field_crop_swap(key, field_crop_band.x, field_crop_band.y)) {
			h = 0.0;
		}
		h *= 1.0 + field_tuft_look.w * (vary - 0.5) * 0.3;
	} else {
		// Each tuft ends at its own distance, the last fifth of the reach, so the stand does not end on a line.
		float near = 1.0 - smoothstep(0.8 * field_crop_tier.y, field_crop_tier.y, dist + vary * 0.2 * field_crop_tier.y);
		h *= near * (1.0 + field_tuft_look.w * (vary - 0.5) * 0.3);
	}
	// Thin out: the tufts outside the quarter set go, the others widen.
	float thin = smoothstep(0.6 * field_crop_tier.x, field_crop_tier.x, dist);
	if (thin_out != 0) {
		int row = INSTANCE_ID / side;
		int col = INSTANCE_ID - row * side;
		if ((row & 1) != 0 || (col & 1) != 0) { h *= 1.0 - thin; }
		w *= 1.0 + (density_width - 1.0) * thin;
	}
	w *= thin_out != 0 ? 1.0 : density_width;
	if (h < 0.005) {
		VERTEX = vec3(0.0);
		v_shade = 0.0;
		v_layer = 0.0;
		NORMAL = vec3(0.0, 1.0, 0.0);
	} else {
		float f = VERTEX.y;
		vec3 across = vec3(VERTEX.x, 0.0, VERTEX.z) * w;
		vec2 lean = (COLOR.rg * 2.0 - 1.0) * h;
		float sway = sin(TIME * field_tuft_wind.y + (pos.x + pos.y) * field_tuft_wind.z + COLOR.b * 2.0);
		vec2 wind = vec2(0.7, 0.7) * sway * field_tuft_wind.x * h * f * f;
		vec2 lay = vec2(0.0);
		float y = f * (h + field_tuft_look.z);
		if (lodged > 0.02) {
			float ang = 6.2831853 * field_tuft_hash(floor(pos / 6.0));
			lay = vec2(cos(ang), sin(ang)) * lodged * h * f;
			y *= 1.0 - 0.75 * lodged;
		}
		// The instance frame carries the yaw: world offsets go in through its inverse (its transpose up to the patch plane's shear).
		mat3 to_local = transpose(mat3(MODEL_MATRIX));
		vec3 world_off = vec3(-shift.y + wind.x + lay.y, 0.0, -shift.x + wind.y + lay.x);
		VERTEX = across + vec3(lean.x, y - field_tuft_look.z, lean.y) + to_local * world_off;
		v_shade = mix(field_tuft_look.x, field_tuft_look.y, f);
		v_layer = layer;
		NORMAL = vec3(0.0, 1.0, 0.0);
	}
}

void fragment() {
	if (field_band_mode == 2 && field_band_screen_dither(FRAGCOORD.xy) < v_band) { discard; }
	ALBEDO = field_crop_out(v_col * texture(field_crop_art, vec3(UV, v_layer)).rgb * 2.0 * v_shade);
	ROUGHNESS = 0.8;
	SPECULAR = 0.2;
	NORMAL = normalize((VIEW_MATRIX * vec4(0.0, 1.0, 0.0, 0.0)).xyz);
	if (!FRONT_FACING) { NORMAL = -NORMAL; }
}
