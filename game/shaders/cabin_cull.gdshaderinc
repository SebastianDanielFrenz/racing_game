// cabin_cull.gdshaderinc - the car's cabin / body volume in which no smoke, rain or snow is drawn (RACE-17).
// tyre_smoke.gd writes the globals every frame: rg_cabin_xf = world -> the volume's local space (centre at the origin),
// rg_cabin_half = its half extents; half 0 (the default) switches the cull off.
global uniform mat4 rg_cabin_xf;
global uniform vec3 rg_cabin_half;

bool rg_in_cabin(vec3 world_pos) {
	if (rg_cabin_half.x <= 0.0) {
		return false;
	}
	vec3 p = abs((rg_cabin_xf * vec4(world_pos, 1.0)).xyz);
	return p.x < rg_cabin_half.x && p.y < rg_cabin_half.y && p.z < rg_cabin_half.z;
}
