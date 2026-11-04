// game/shaders/field/field_region.gdshaderinc - the field id raster and field table of the low field tier (fields plan F4,
// docs/fields_plan.md 2.2): which field lies under a point of the world, how deep inside its outline, and where its table row is.
// The farm's farm_region.gdshaderinc with the names changed (farm_ -> field_), so the farm can take this file over (plan M1b).
// Used by field_ground.gdshaderinc (spatial): only globals and texelFetch, no render state. A "row" is the field's table slot.
//
// The raster (core/include/rg/field_raster.h is the contract; rg::field_lookup_reference is this file's plain twin, and the tests check the
// reference against the exact polygon distance): two levels of pages, each a toroid of T x T layers of field_ids (RGBA8, 256 x 256
// texels, direct mapped by the page index modulo T). A texel holds R, G = row + 1 (0 = none), B = signed distance to that field's
// outline (positive inside, 128 = 0, steps of range / 127), A = the direction in which it grows (a full turn over 256). field_id_slots
// (RGBA8, one texel per layer) says which page a layer holds right now: a layer that has not caught up with the camera reads as "no field".
// The pixel takes the nearest texel and extrapolates its distance by direction . offset (exact on a straight edge); inside one texel of the
// edge, outside its field, it also reads the texel one texel outward, where another field may take the pixel (bounded: see the lookup).
//
// Positions are never large floats: the page of a point is field_region_origin_tile (64 m tiles) divided by the page size in tiles, plus
// the page of the remaining metres.

global uniform int field_region_on;
global uniform sampler2DArray field_ids : filter_nearest, repeat_disable;
global uniform sampler2D field_id_slots : filter_nearest, repeat_disable;
global uniform sampler2DArray field_table : filter_nearest, repeat_disable;
global uniform ivec2 field_region_origin_tile;
global uniform vec2 field_region_origin_local;
global uniform vec4 field_region_geom;       // texel of the near level, of the far level, page of the near level, of the far level (m)
global uniform ivec4 field_region_layout;    // texels per page side, toroid of the near level, of the far level, fields per table layer
global uniform ivec4 field_region_layout2;   // fields per table row, first layer of the far level, sd range in texels, unused
global uniform vec2 field_region_reach;      // the near level is read up to here (m), NPC rows are drawn up to here (m)
global uniform vec2 field_region_fade;       // the field colour fades to the terrain's own between these distances (m)
global uniform float field_region_soil_range; // soil texture modulates the field colour up to here (m)

// Floor division of integers by a float division: a GPU divides by a reciprocal multiply, so 114 / 6 can come out as 18.999998 and floor to 18.
// The half step keeps an exact multiple above its integer and a non-multiple (at least 1/b away) below the next one.
int field_ifloor_div(int a, int b) {
	return int(floor((float(a) + 0.5) / float(b)));
}

// The texel (global index) a point lies in and its offset from that texel's centre (m), and the point's position in its page (m).
void field_region_locate(int level, vec2 rel, out ivec2 gtexel, out vec2 offs, out vec2 inpage) {
	float page_m = level == 0 ? field_region_geom.z : field_region_geom.w;
	float texel_m = level == 0 ? field_region_geom.x : field_region_geom.y;
	int td = int(page_m / 64.0 + 0.5);
	int n = field_region_layout.x;
	for (int a = 0; a < 2; ++a) {
		int tile = a == 0 ? field_region_origin_tile.x : field_region_origin_tile.y;
		float local = a == 0 ? field_region_origin_local.x : field_region_origin_local.y;
		float r = a == 0 ? rel.x : rel.y;
		int base = field_ifloor_div(tile, td);
		int rem = tile - base * td;
		float q = float(rem) * 64.0 + local + r;
		float extra = floor(q / page_m);
		int page = base + int(extra);
		float ip = q - extra * page_m;
		float f = ip / texel_m;
		int i = clamp(int(floor(f)), 0, n - 1);
		float off = (f - float(i) - 0.5) * texel_m;
		if (a == 0) { gtexel.x = page * n + i; offs.x = off; inpage.x = ip; }
		else { gtexel.y = page * n + i; offs.y = off; inpage.y = ip; }
	}
}

// The raw texel of a level (global index), or zeros when its layer does not hold that page.
vec4 field_region_texel(int level, ivec2 g) {
	int n = field_region_layout.x;
	int t_pages = level == 0 ? field_region_layout.y : field_region_layout.z;
	ivec2 pg = ivec2(field_ifloor_div(g.x, n), field_ifloor_div(g.y, n));
	ivec2 t = g - pg * n;
	ivec2 m = ivec2(pg.x - t_pages * field_ifloor_div(pg.x, t_pages), pg.y - t_pages * field_ifloor_div(pg.y, t_pages));
	int layer = (level == 0 ? 0 : field_region_layout2.y) + m.y * t_pages + m.x;
	ivec4 s = ivec4(texelFetch(field_id_slots, ivec2(layer, 0), 0) * 255.0 + 0.5);
	int sx = s.x | (s.y << 8);
	int sy = s.z | (s.w << 8);
	if (sx != (pg.x & 0xFFFF) || sy != (pg.y & 0xFFFF)) { return vec4(0.0); }
	return texelFetch(field_ids, ivec3(t, layer), 0);
}

void field_region_decode(int level, vec4 v, out int row_plus1, out float sd, out vec2 dir) {
	vec4 b = floor(v * 255.0 + 0.5);
	row_plus1 = int(b.r) + (int(b.g) << 8);
	float texel_m = level == 0 ? field_region_geom.x : field_region_geom.y;
	float range_m = float(field_region_layout2.z) * texel_m;
	sd = (b.b - 128.0) * range_m / 127.0;
	float a = b.a * (6.2831853 / 256.0);
	dir = vec2(cos(a), sin(a));
}

// The field under a point (row index, -1 = none within range) and the signed distance of the point to its outline (m, positive inside).
void field_region_lookup(int level, vec2 rel, out int row, out float sd) {
	row = -1;
	sd = -1.0e9;
	ivec2 g;
	vec2 o;
	vec2 ip;
	field_region_locate(level, rel, g, o, ip);
	int row_a;
	float sd_a;
	vec2 n_a;
	field_region_decode(level, field_region_texel(level, g), row_a, sd_a, n_a);
	if (row_a == 0) { return; }
	float texel_m = level == 0 ? field_region_geom.x : field_region_geom.y;
	float s_a = sd_a + dot(n_a, o);
	row = row_a - 1;
	sd = s_a;
	// Outside a's field the next texel out may hold a neighbour that contains the pixel, held to what disjoint fields
	// allow (another field, no deeper than -s_a): rg::field_lookup_reference says why.
	if (s_a < 0.0) {
		ivec2 dg = ivec2(floor((o - n_a * texel_m + 0.5 * texel_m) / texel_m));
		vec2 ob = o - vec2(dg) * texel_m;
		int row_b;
		float sd_b;
		vec2 n_b;
		field_region_decode(level, field_region_texel(level, g + dg), row_b, sd_b, n_b);
		if (row_b != 0 && row_b != row_a) {
			float s_b = min(sd_b + dot(n_b, ob), -s_a);
			if (s_b > sd) { row = row_b - 1; sd = s_b; }
		}
	}
}

// The first two texels (T0: colour, wetness; T1: row heading, pattern kind, pitch) of a field's table row.
void field_region_row(int row, out vec4 t0, out vec4 t1) {
	int per_layer = field_region_layout.w;
	int layer = row / per_layer;
	int idx = row - layer * per_layer;
	int per_row = field_region_layout2.x;
	int y = idx / per_row;
	int x = (idx - y * per_row) * 4;
	t0 = texelFetch(field_table, ivec3(x, y, layer), 0);
	t1 = texelFetch(field_table, ivec3(x + 1, y, layer), 0);
}

// The other two texels (T2: look id, BBCH, cover, stress; T3: weeds, lodging, rough, straw) of a field's table row.
void field_region_row_tail(int row, out vec4 t2, out vec4 t3) {
	int per_layer = field_region_layout.w;
	int layer = row / per_layer;
	int idx = row - layer * per_layer;
	int per_row = field_region_layout2.x;
	int y = idx / per_row;
	int x = (idx - y * per_row) * 4;
	t2 = texelFetch(field_table, ivec3(x + 2, y, layer), 0);
	t3 = texelFetch(field_table, ivec3(x + 3, y, layer), 0);
}
