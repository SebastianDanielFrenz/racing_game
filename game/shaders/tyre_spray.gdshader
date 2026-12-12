shader_type spatial;
// Tyre spray particle (water droplets, mist, snow, dust): a camera-facing soft sprite with an irregular, noise-eaten edge so
// snow reads as clumps and mist as wisps, not as round dots. The numbers (rate, size, colour, opacity) come from the core law
// (rg/tyre_spray.h, data/world/tyre_spray.json); the script only sets the process material and the light below.
// Fade-in and fade-out follow the particle's life phase (CUSTOM.y). Nothing is drawn inside the car's cabin
// (cabin_cull.gdshaderinc), and the sprite fades softly into the geometry behind it.
render_mode blend_mix, depth_draw_never, cull_disabled, unshaded;

#include "res://shaders/cabin_cull.gdshaderinc"

uniform sampler2D depth_tex : hint_depth_texture, repeat_disable, filter_nearest;
uniform sampler2D noise_tex : filter_linear, repeat_enable;
uniform vec3 light_color = vec3(1.0);   // ambient + sun on the sprite, written by tyre_spray.gd
uniform float soft_m = 0.35;
uniform float edge_noise = 0.6;         // how much the noise eats into the disc edge (0 = clean disc)
uniform float fade_in = 0.12;           // life phase over which the sprite appears
uniform float fade_out = 0.65;          // life phase at which it starts to thin out
uniform float core_shade = 0.0;         // darkening of the sprite's core (dense snow clumps are not flat white)

varying vec4 v_col;
varying float v_phase;
varying float v_angle;
varying float v_seed;

float hash13(vec3 p) {
	p = fract(p * 0.1031);
	p += dot(p, p.zyx + 31.32);
	return fract((p.x + p.y) * p.z);
}

void vertex() {
	float size = length(MODEL_MATRIX[0].xyz);
	MODELVIEW_MATRIX = VIEW_MATRIX * mat4(INV_VIEW_MATRIX[0], INV_VIEW_MATRIX[1], INV_VIEW_MATRIX[2], MODEL_MATRIX[3]);
	MODELVIEW_MATRIX = MODELVIEW_MATRIX * mat4(vec4(size, 0.0, 0.0, 0.0), vec4(0.0, size, 0.0, 0.0), vec4(0.0, 0.0, size, 0.0), vec4(0.0, 0.0, 0.0, 1.0));
	v_col = COLOR;
	v_phase = INSTANCE_CUSTOM.y;
	v_angle = INSTANCE_CUSTOM.x;
	v_seed = hash13(MODEL_MATRIX[3].xyz * 7.31 + 0.5 * INSTANCE_CUSTOM.x);
}

void fragment() {
	vec2 q = UV * 2.0 - 1.0;
	float ca = cos(v_angle);
	float sa = sin(v_angle);
	vec2 qr = vec2(ca * q.x - sa * q.y, sa * q.x + ca * q.y);
	float r = length(q);
	if (r > 1.0) {
		discard;
	}
	vec3 world = (INV_VIEW_MATRIX * vec4(VERTEX, 1.0)).xyz;
	if (rg_in_cabin(world)) {
		discard;
	}
	float n = texture(noise_tex, qr * 0.5 + vec2(v_seed, fract(v_seed * 7.0))).r;
	float shape = smoothstep(1.0, 0.15, r + (n - 0.5) * edge_noise * 1.4) * (1.0 - smoothstep(0.65, 1.0, r)); // never a hard disc edge
	float depth = textureLod(depth_tex, SCREEN_UV, 0.0).r;
	vec4 ndc = vec4(SCREEN_UV * 2.0 - 1.0, depth, 1.0);
	vec4 scene = INV_PROJECTION_MATRIX * ndc;
	float gap = VERTEX.z - scene.z / scene.w;
	float soft = clamp(gap / soft_m, 0.0, 1.0);
	float life = 1.0; // the fade in/out is the process material's colour ramp
	float shade = 1.0 - core_shade * (1.0 - r) * (0.5 + 0.5 * n);
	ALBEDO = v_col.rgb * light_color * shade;
	ALPHA = clamp(v_col.a * shape * soft * life, 0.0, 1.0);
}
