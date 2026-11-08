// game/shaders/field/field_crop.gdshaderinc - what the lid, the tufts and the billboards of the medium and high field tiers share
// (fields plan F5, docs/fields_plan.md 2.2, 2.3 and 2.6). The farm's farm_crop.gdshaderinc read through racing_game's table path: the
// id raster (field_region.gdshaderinc) gives the field and its table slot, the slot's row gives the crop (rg/field_looks.h):
//   T1.A crop height in 1.6 cm, T1.R row heading
//   T2   R look id, G BBCH x 2.5, B cover, A stress
//   T3   R weeds, G lodging, B rough, A straw
// so every field stands uniform; field_detail_hook.gdshaderinc is where the farm puts its pages back in. Only unsimulated fields that no
// source claims are drawn (table flags bit 4 set, bit 5 clear), the same rule as field_ground.gdshaderinc.
//
// field_looks (rg::encode_look_table, the farm's farm_looks): row r (1..15) of look id r, x = BBCH x 2.5: RGB the stage colour in the
// display space (linear = c * c), A the tuft layer. Row 16 + r: x 0 stress colour, A row pitch in 5 mm; x 1 lodged colour, A tuft width x
// 64; x 2 R row snap, G canopy tile, B canopy tile from tuft stage 3 on; x 3 R weed layer, G stubble layer, B straw layer; x 4 weed
// colour, A weed_mix; x 5 R the weed's canopy tile, G stress_gain.
//
// The band (plan 2.6, rg/field_crops.h is the contract and its tests the proof): the ground is cut into crop cells, cell_m[0] (2 m) and
// cell_m[1] (4 m). A cell's key is integer (field_crop_cell_key), its swap distance band_start + u * band_width with u the integer hash
// of the key (field_crop_cell_unit == rg::crop_cell_unit, exact in float). The tufts of a cell stand while the camera is nearer to the
// cell's centre than that, the cell's billboard clump from there on: both tiers measure the same distance (field_crop_cell_dist, the
// camera's height over the ground from field_crop_camera, never a vertex's own height) to the same point, so exactly one of the two
// shows. The small and big clumps hand over the same way in the mid band, keyed by the big cell.

#include "res://shaders/field/field_region.gdshaderinc"
#include "res://shaders/field/field_detail_hook.gdshaderinc"

global uniform int field_crop_on;
global uniform int rg_surface_detail;   // terrain.gdshader's: 0 plain colours (ALBEDO twice in light()), else textures
global uniform sampler2D field_looks : filter_nearest, repeat_disable;
global uniform sampler2DArray field_crop_art : filter_linear_mipmap, repeat_disable;
global uniform sampler2DArray field_canopy : filter_linear_mipmap_anisotropic, repeat_enable;
global uniform sampler2DArray field_impostors : filter_linear_mipmap, repeat_disable;
global uniform sampler2D field_impostor_frames : filter_nearest, repeat_disable;
global uniform vec4 field_crop_tier;    // tufts full to (m), tufts end (m, 0 = none), ribbon width (m), lid on (0/1)
global uniform vec4 field_crop_band;    // band start (m), band width (m), billboard mid_m, mid_band_m
global uniform vec4 field_crop_reach;   // billboard reach (m, 0 = no billboards), its fade (m), lid range (m), unused
global uniform vec2 field_crop_cells;   // small and big crop cell (m)
global uniform vec2 field_crop_camera;  // the camera's height over the ground under it (m), unused
global uniform int field_band_mode;     // debug only: 0 per plant (the rule), 1 hard switch at the band's centre, 2 screen dither
global uniform vec4 field_band_eye;     // measurement only: w 1 reads the band's distances from xyz (world) instead of the camera
global uniform vec4 field_tuft_look;    // brightness at a blade's foot, at its tip, how far a blade starts under the ground m, share of the height plants vary by
global uniform vec3 field_tuft_wind;    // sway of a tip over the height, rad/s, rad/m
global uniform vec4 field_tuft_young;   // below this height a crop stands on its rows, its blades' share of the width there, tufts kept per cover, least height of a weed tuft m
global uniform vec4 field_lid;          // no lift under this height m, share of the height under the tufts, share of the range the fade starts at, how far a vertex with no lift sinks
global uniform vec2 field_lid_rise;     // where the lid rises from that share to the whole height, as shares of the reach of the outermost standing tier
global uniform vec4 field_lid_depth;    // the view into a stand ends on shade from this height m to this one, the shade's share of the crop colour, the lid's brightness under the tufts
global uniform vec2 field_lid_macro;    // repeats per canopy tile of the lid's slow patches, how far they move its brightness
global uniform float field_canopy_tile_m;
global uniform vec3 field_view_cover;   // smallest sine of the view's elevation, gain of the path through the plants, share of it left along the rows
global uniform vec4 field_weed_tile;    // the weed tile's repeats per canopy tile, weeds from which it shows at full strength, a weed tuft's height as a share of the crop's, size of a nest of weeds m
global uniform vec4 field_billboard_look; // alpha cut, cross-fade of the two nearest views (0 nearest only, 1 linear), width and height scale of a clump

const float FIELD_CROP_HEIGHT_STEP_M = 0.016;
const int FIELD_TUFT_STAGES = 5;

// The world position of a render-frame offset from the region origin, modulo 1024 m (east, north): stable while the floating origin
// moves, small enough for float. field_region_origin_tile is in 64 m tiles, 16 of them make 1024 m.
vec2 field_crop_pos1024(vec2 rel) {
	vec2 p = vec2(field_region_origin_tile & ivec2(15)) * 64.0 + field_region_origin_local + rel;
	return mod(p, 1024.0);
}

// The crop cell holding a point (rel: render-frame offset from the region origin, east and north), in integer world keys
// floor(world / cell). The 64 m tile is a whole number of cells (2 m and 4 m), so no large float is ever formed.
ivec2 field_crop_cell_key(vec2 rel, float cell_m) {
	int per_tile = int(64.0 / cell_m + 0.5);
	vec2 f = floor((field_region_origin_local + rel) / cell_m);
	return field_region_origin_tile * per_tile + ivec2(f);
}

// The centre of a cell, as a render-frame offset from the region origin (east, north).
vec2 field_crop_cell_centre(ivec2 key, float cell_m) {
	int per_tile = int(64.0 / cell_m + 0.5);
	return (vec2(key - field_region_origin_tile * per_tile) + 0.5) * cell_m - field_region_origin_local;
}

// rg::crop_cell_hash: lowbias32 over the two keys; uint arithmetic wraps like the C++.
uint field_crop_cell_hash(ivec2 key) {
	uint h = uint(key.x) * 0x8da6b343u ^ uint(key.y) * 0xd8163841u;
	h ^= h >> 16u;
	h *= 0x7feb352du;
	h ^= h >> 15u;
	h *= 0x846ca68bu;
	h ^= h >> 16u;
	return h;
}

// rg::crop_cell_unit: [0, 1), a multiple of 2^-24, exact in float.
float field_crop_cell_unit(ivec2 key) {
	return float(field_crop_cell_hash(key) >> 8u) / 16777216.0;
}

// The camera's distance to a cell's centre as the band reads it: horizontal from the render frame, vertical the camera's height over
// the ground (the same number the patch picking uses, rg::pick_*_patches). cam_rel: the camera as an offset from the region origin.
float field_crop_cell_dist(vec2 centre_rel, vec2 cam_rel) {
	vec2 d = centre_rel - cam_rel;
	return sqrt(dot(d, d) + field_crop_camera.x * field_crop_camera.x);
}

// Where a cell swaps (rg::crop_band_swap_m), or the band's centre for the hard-switch sabotage.
float field_crop_swap(ivec2 key, float start, float width) {
	float u = field_band_mode == 1 ? 0.5 : field_crop_cell_unit(key);
	return start + u * width;
}

// The camera in the region frame, for the band's distances. field_band_eye (w 1) puts that eye elsewhere: the band measurement renders
// one camera twice, with the band read from this frame's eye and from the last one, so the difference is the swaps alone.
vec2 field_crop_cam_rel(vec3 camera_world) {
	vec3 c = field_band_eye.w > 0.5 ? field_band_eye.xyz : camera_world;
	return vec2(-c.z, -c.x);
}

// The crop of the field under a point: false when there is no unsimulated, unclaimed field with a crop look here. sd: the point's
// signed distance into the field (m). Level 0 of the raster: every standing tier ends long before its reach.
bool field_crop_row(vec2 rel, out int look, out vec4 t1, out vec4 t2, out vec4 t3, out float sd) {
	look = 0;
	t1 = vec4(0.0);
	t2 = vec4(0.0);
	t3 = vec4(0.0);
	sd = -1.0e9;
	if (field_region_on == 0 || field_crop_on == 0) { return false; }
	int row;
	field_region_lookup(0, rel, row, sd);
	if (row < 0) { return false; }
	vec4 t0;
	field_region_row(row, t0, t1);
	int flags = int(t1.g * 255.0 + 0.5);
	if ((flags & 32) != 0 || (flags & 16) == 0) { return false; }
	field_region_row_tail(row, t2, t3);
	field_detail(field_crop_pos1024(rel), row, t1, t2, t3);
	look = int(t2.r * 255.0 + 0.5);
	return look > 0 && look < 16;
}

float field_crop_height(vec4 t1) {
	return t1.a * 255.0 * FIELD_CROP_HEIGHT_STEP_M;
}

// A look's colour at the row's stage, stress and lodging, in linear light (farm_crop_colour).
vec3 field_crop_colour(int look, vec4 t2, vec4 t3) {
	vec3 rgb = texelFetch(field_looks, ivec2(int(t2.g * 255.0 + 0.5), look), 0).rgb;
	if (t2.a > 0.004) { rgb = mix(rgb, texelFetch(field_looks, ivec2(0, 16 + look), 0).rgb, t2.a * texelFetch(field_looks, ivec2(5, 17), 0).g); }
	if (t3.g > 0.004) { rgb = mix(rgb, texelFetch(field_looks, ivec2(1, 16 + look), 0).rgb, t3.g); }
	return rgb * rgb;
}

// The tuft layer of a look at the row's stage (an index into field_crop_art), and the stage inside its set.
float field_crop_layer(int look, vec4 t2) {
	return floor(texelFetch(field_looks, ivec2(int(t2.g * 255.0 + 0.5), look), 0).a * 255.0 + 0.5);
}
int field_crop_stage(int look, vec4 t2) {
	return int(mod(field_crop_layer(look, t2), float(FIELD_TUFT_STAGES)));
}

// The canopy tile of a look at this stage.
float field_canopy_layer(int look, vec4 t2) {
	vec4 tiles = texelFetch(field_looks, ivec2(2, 16 + look), 0);
	return floor((field_crop_stage(look, t2) >= 3 ? tiles.b : tiles.g) * 255.0 + 0.5);
}

// The cover a view sees (farm_seen_cover): the gap through a canopy falls as (1 - cover) ^ path, a flatter view runs a longer path.
float field_seen_cover(float cover, float sine, float across) {
	float path = 1.0 + field_view_cover.y * mix(field_view_cover.z, 1.0, across) * (1.0 / max(sine, field_view_cover.x) - 1.0);
	return 1.0 - pow(1.0 - clamp(cover, 0.0, 0.999), path);
}

// Where a low cover lets the ground through (farm_cover_mask): the tile's alpha is the height of the leaves in it.
float field_cover_mask(float cover, float tile_height, float texels) {
	float edge = 1.0 - cover;
	return mix(smoothstep(edge - 0.18, edge + 0.18, tile_height), cover, smoothstep(1.0, 6.0, texels));
}

// Weeds under a crop (farm_weed_over). uv: canopy tile coordinates.
vec3 field_weed_over(vec3 under, float weeds, float cover, vec2 uv) {
	if (weeds < 0.02) { return under; }
	vec4 table = texelFetch(field_looks, ivec2(4, 17), 0);
	float tile = texelFetch(field_looks, ivec2(5, 17), 0).r * 255.0;
	vec4 patchy = texture(field_canopy, vec3(uv * field_weed_tile.x, tile));
	float amount = weeds * mix(1.0, 0.15, cover);
	float strength = mix(0.55, 1.0, table.a) * mix(1.0, 0.5, cover) * smoothstep(0.0, field_weed_tile.y, weeds);
	return mix(under, patchy.rgb * table.rgb * table.rgb * 2.0, smoothstep(1.0 - amount - 0.1, 1.0 - amount + 0.1, patchy.a) * strength);
}

// A linear colour in the encoding ALBEDO takes in this renderer (field_colour.gdshaderinc field_albedo without its square). With surface
// detail off crop_light.gdshaderinc multiplies by ALBEDO once more, as terrain.gdshader does, so the crop hands on the square root, the
// way the terrain's vertex colours carry a field.
vec3 field_crop_out(vec3 lin) {
	if (rg_surface_detail == 0) { return sqrt(max(lin, vec3(0.0))); }
#if CURRENT_RENDERER == RENDERER_COMPATIBILITY
	return mix(1.055 * pow(lin, vec3(1.0 / 2.4)) - 0.055, lin * 12.92, lessThan(lin, vec3(0.0031308)));
#else
	return lin;
#endif
}

// The reach of the outermost tier that stands out of the lid: the lid rises to the crop's height towards it.
float field_crop_standing_reach() {
	return field_crop_reach.x > 0.0 ? field_crop_reach.x : field_crop_tier.y;
}

// The screen-dither sabotage (field_band_mode 2): a 4 x 4 ordered pattern fixed to the screen, in [0, 1).
float field_band_screen_dither(vec2 frag) {
	ivec2 p = ivec2(frag) & ivec2(3);
	int i = p.x + p.y * 4;
	const float m[16] = float[16](0.0, 8.0, 2.0, 10.0, 12.0, 4.0, 14.0, 6.0, 3.0, 11.0, 1.0, 9.0, 15.0, 7.0, 13.0, 5.0);
	return (m[i] + 0.5) / 16.0;
}
