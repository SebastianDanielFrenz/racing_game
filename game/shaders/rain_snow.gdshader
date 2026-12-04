shader_type spatial;
// Rain streaks and snow flakes (weather_fx.gd): the unshaded billboards the StandardMaterial drew, plus the car's cabin cull
// (cabin_cull.gdshaderinc) so nothing falls through the roof into the interior.
render_mode unshaded, blend_mix, depth_draw_never, cull_disabled;

#include "res://shaders/cabin_cull.gdshaderinc"

uniform vec4 albedo : source_color = vec4(1.0);
uniform bool fixed_y = false;   // rain: the streak keeps its (falling) Y axis and turns about it toward the camera

void vertex() {
	float sx = length(MODEL_MATRIX[0].xyz);
	float sy = length(MODEL_MATRIX[1].xyz);
	vec3 pos = MODEL_MATRIX[3].xyz;
	if (fixed_y) {
		vec3 y = normalize(MODEL_MATRIX[1].xyz);
		vec3 x = normalize(cross(y, pos - INV_VIEW_MATRIX[3].xyz));
		vec3 z = cross(x, y);
		MODELVIEW_MATRIX = VIEW_MATRIX * mat4(vec4(x * sx, 0.0), vec4(y * sy, 0.0), vec4(z, 0.0), vec4(pos, 1.0));
	} else {
		MODELVIEW_MATRIX = VIEW_MATRIX * mat4(INV_VIEW_MATRIX[0], INV_VIEW_MATRIX[1], INV_VIEW_MATRIX[2], MODEL_MATRIX[3]);
		MODELVIEW_MATRIX = MODELVIEW_MATRIX * mat4(vec4(sx, 0.0, 0.0, 0.0), vec4(0.0, sy, 0.0, 0.0), vec4(0.0, 0.0, sx, 0.0), vec4(0.0, 0.0, 0.0, 1.0));
	}
}

void fragment() {
	vec3 world = (INV_VIEW_MATRIX * vec4(VERTEX, 1.0)).xyz;
	if (rg_in_cabin(world)) {
		discard;
	}
	ALBEDO = albedo.rgb;
	ALPHA = albedo.a;
}
