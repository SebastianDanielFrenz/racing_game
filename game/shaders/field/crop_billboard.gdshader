// game/shaders/field/crop_billboard.gdshader - the billboard clumps of the field tiers (fields plan F5, docs/fields_plan.md 2.6): one
// camera-facing quad per crop cell, a picture of the whole cell's crop from tools/cropgen/impostor.py (8 azimuths x 2 elevations,
// orthographic). One static MultiMesh per cell size (RgFieldCropView), one instance of it per 16 m patch, every quad at its cell's
// centre on the patch plane (rg::billboard_layout); cell_index says which size this material draws.
//
// Which clumps show (the band, field_crop.gdshaderinc and rg/field_crops.h):
//   small cell c: from c's tuft swap on (field_crop_band.xy; a tier without tufts starts at band.x with no width), while the big cell
//                 holding c is nearer than its mid swap (mid_m + u_B * mid_band_m);
//   big cell B:   from B's mid swap on;
//   both:         over the last fade of the reach each clump sinks into the lid, and is gone at the reach.
// Every number is the camera's distance to the cell's centre, with the camera's height over the ground, the same as the tufts read.
//
// The picture: the frame for the look and stage comes from field_impostor_frames, texel (stage, look) = (field_impostors layer, width,
// height, foot offset) and (stage, 16 + look) = (h_ref, ...); a layer below 0 means no impostor (the lid shows the crop alone). The
// quad stands on the view basis of the camera's azimuth and elevation (impostor.py view_basis), turned per cell by a hashed yaw so the
// pictures do not repeat; it scales with the crop's height over h_ref and with the cell over the impostors' 2 m. The two nearest
// azimuths and the two elevations are blended (field_billboard_look.y), then cut at field_billboard_look.x.
shader_type spatial;
render_mode cull_disabled, diffuse_lambert, specular_disabled, world_vertex_coords;

#include "res://shaders/field/field_crop.gdshaderinc"
#include "res://shaders/field/crop_light.gdshaderinc"

uniform int cell_index = 0;              // 0 small cells (field_crop_cells.x), 1 big cells (field_crop_cells.y)

const float FIELD_IMPOSTOR_CELL_M = 2.0;          // impostors.json cell_m
const float FIELD_IMPOSTOR_AZIMUTHS = 8.0;
const float FIELD_IMPOSTOR_EL0 = 0.0872665;      // 5 degrees
const float FIELD_IMPOSTOR_EL1 = 0.6108652;      // 35 degrees
const float FOOT_FILL = 0.18;                   // share of the quad's height, from its bottom, where the alpha cut falls to FOOT_CUT x the cut
const float FOOT_CUT = 0.3;

varying vec3 v_col;
varying flat float v_layer;
varying flat vec4 v_tiles;      // azimuth columns a0, a1, their blend, the elevation blend
varying float v_band;

void vertex() {
	vec3 inst = MODEL_MATRIX[3].xyz;
	vec2 rel = vec2(-inst.z, -inst.x);
	// cam_rel is the real camera; only the tuft swap of a small cell reads field_band_eye (band_dc), so the measurement's twin render
	// differs from the frame by the band's swaps alone, not by the mid swap or the reach.
	vec2 cam_rel = vec2(-CAMERA_POSITION_WORLD.z, -CAMERA_POSITION_WORLD.x);
	float cell = cell_index == 0 ? field_crop_cells.x : field_crop_cells.y;
	ivec2 key = field_crop_cell_key(rel, cell);
	float dc = field_crop_cell_dist(field_crop_cell_centre(key, cell), cam_rel);
	float band_dc = field_crop_cell_dist(field_crop_cell_centre(key, cell), field_crop_cam_rel(CAMERA_POSITION_WORLD));
	ivec2 big = cell_index == 0 ? field_crop_cell_key(rel, field_crop_cells.y) : key;
	float db = cell_index == 0 ? field_crop_cell_dist(field_crop_cell_centre(big, field_crop_cells.y), cam_rel) : dc;
	float mid_swap = field_crop_swap(big, field_crop_band.z, field_crop_band.w);
	bool show = dc < field_crop_reach.x;
	v_band = 1.0;
	if (cell_index == 0) {
		show = show && db < mid_swap;
		if (field_band_mode == 2) {
			show = show && band_dc > field_crop_band.x;
			v_band = clamp((band_dc - field_crop_band.x) / max(field_crop_band.y, 1e-3), 0.0, 1.0);
		} else {
			show = show && band_dc >= field_crop_swap(key, field_crop_band.x, field_crop_band.y);
		}
	} else {
		show = show && db >= mid_swap;
	}
	int look;
	vec4 t1;
	vec4 t2;
	vec4 t3;
	float sd;
	vec4 frame = vec4(-1.0, 0.0, 0.0, 0.0);
	float h = 0.0;
	if (show && field_crop_row(rel, look, t1, t2, t3, sd) && sd > 0.0) {
		int stage = field_crop_stage(look, t2);
		frame = texelFetch(field_impostor_frames, ivec2(stage, look), 0);
		float h_ref = texelFetch(field_impostor_frames, ivec2(stage, 16 + look), 0).r;
		h = field_crop_height(t1) / max(h_ref, 1e-3);
		v_col = field_crop_colour(look, t2, t3);
	}
	if (frame.x < 0.0 || h < 0.01) {
		VERTEX = inst;
		v_layer = -1.0;
		v_col = vec3(0.0);
		v_tiles = vec4(0.0);
	} else {
		// The view from the clump: world azimuth from +z towards +x (impostor.py), elevation over the horizon.
		vec3 to_cam = CAMERA_POSITION_WORLD - inst;
		float a = atan(to_cam.x, to_cam.z);
		float e = atan(to_cam.y, max(length(to_cam.xz), 1e-3));
		float u = field_crop_cell_unit(key);
		float yaw = 6.2831853 * fract(u * 7.13);
		float f = mod((a - yaw) / (6.2831853 / FIELD_IMPOSTOR_AZIMUTHS), FIELD_IMPOSTOR_AZIMUTHS);
		float c0 = floor(f);
		float ta = f - c0;
		float te = clamp((e - FIELD_IMPOSTOR_EL0) / (FIELD_IMPOSTOR_EL1 - FIELD_IMPOSTOR_EL0), 0.0, 1.0);
		float blend = field_billboard_look.y;
		ta = mix(step(0.5, ta), ta, blend);
		te = mix(step(0.5, te), te, blend);
		v_tiles = vec4(c0, mod(c0 + 1.0, FIELD_IMPOSTOR_AZIMUTHS), ta, te);
		v_layer = frame.x;
		vec3 right = vec3(cos(a), 0.0, -sin(a));
		vec3 up = vec3(-sin(e) * sin(a), cos(e), -sin(e) * cos(a));
		float k = cell / FIELD_IMPOSTOR_CELL_M;
		float width = frame.y * k * field_billboard_look.z;
		float height = frame.z * h * field_billboard_look.w;
		float foot = frame.w * h * field_billboard_look.w;
		// Over the last fade of the reach the clump sinks into the lid, its own distance into the fade staggered by its cell's hash.
		float sink = smoothstep(field_crop_reach.x - field_crop_reach.y, field_crop_reach.x, dc + (u - 0.5) * 0.25 * field_crop_reach.y);
		vec2 corner = vec2(UV.x - 0.5, 1.0 - UV.y);
		VERTEX = inst + right * (corner.x * width) + up * (corner.y * height - foot) - vec3(0.0, sink * (height - foot), 0.0);
	}
	NORMAL = vec3(0.0, 1.0, 0.0);
}

void fragment() {
	if (v_layer < 0.0) { discard; }
	if (field_band_mode == 2 && field_band_screen_dither(FRAGCOORD.xy) >= v_band) { discard; }
	// UV over the quad -> the four tiles (columns of 1/8, rows of 1/2: row 0 the low elevation).
	// Held half a texel inside its tile (64 x 32 of a 512 x 64 layer), so the filter does not reach into a neighbour.
	vec2 inner = vec2(clamp(UV.x, 0.5 / 64.0, 1.0 - 0.5 / 64.0) / FIELD_IMPOSTOR_AZIMUTHS, clamp(UV.y, 0.5 / 32.0, 1.0 - 0.5 / 32.0) * 0.5);
	vec4 a0e0 = texture(field_impostors, vec3(inner + vec2(v_tiles.x / FIELD_IMPOSTOR_AZIMUTHS, 0.0), v_layer));
	vec4 a1e0 = texture(field_impostors, vec3(inner + vec2(v_tiles.y / FIELD_IMPOSTOR_AZIMUTHS, 0.0), v_layer));
	vec4 a0e1 = texture(field_impostors, vec3(inner + vec2(v_tiles.x / FIELD_IMPOSTOR_AZIMUTHS, 0.5), v_layer));
	vec4 a1e1 = texture(field_impostors, vec3(inner + vec2(v_tiles.y / FIELD_IMPOSTOR_AZIMUTHS, 0.5), v_layer));
	vec4 px = mix(mix(a0e0, a1e0, v_tiles.z), mix(a0e1, a1e1, v_tiles.z), v_tiles.w);
	// The foot of the clump (the quad's bottom FOOT_FILL of its height) is cut lower, so the ragged blade bottoms of the picture fill in and
	// do not show as scallops where the clump meets the ground or the lid.
	float cut = field_billboard_look.x * mix(FOOT_CUT, 1.0, smoothstep(0.0, FOOT_FILL, 1.0 - UV.y));
	if (px.a < cut) { discard; }
	ALBEDO = field_crop_out(v_col * px.rgb * 2.0);   // impostor RGB is straight (dilated past the blades), as the ribbons
	ROUGHNESS = 0.8;
	SPECULAR = 0.2;
	NORMAL = normalize((VIEW_MATRIX * vec4(0.0, 1.0, 0.0, 0.0)).xyz);
}
