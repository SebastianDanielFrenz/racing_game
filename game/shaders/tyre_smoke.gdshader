shader_type spatial;
// Tyre smoke puff (RACE-17): a camera-facing billboard lit as a SPHERE of smoke. Every scene light (headlights, the red brake
// spots, other cars, the sun, the moon) lights it in light(): the light enters the puff on its lit side and loses
// exp(-sigma * density * path) on the way to the visible point, so a thin wisp glows all through while a dense puff glows on
// its lit side only and stays dark in its core. Forward scattering (Henyey-Greenstein) makes a light BEHIND the smoke shining
// toward the camera glow strongly. Particles are in world space (the car drives out of its own smoke); nothing is drawn inside
// the car's cabin volume (cabin_cull.gdshaderinc).
render_mode blend_mix, depth_draw_never, cull_disabled;

#include "res://shaders/cabin_cull.gdshaderinc"

uniform sampler2D depth_tex : hint_depth_texture, repeat_disable, filter_nearest;
uniform float sigma_per_m = 2.5;      // extinction per metre at density 1 (data: tyre_smoke.json light.sigma_per_m)
uniform float g_forward = 0.6;        // Henyey-Greenstein asymmetry (light.g)
uniform float light_gain = 1.0;       // overall strength of the scattered light (light.gain)
uniform float soft_m = 0.5;           // fade near scene geometry (road, car body)

varying vec3 v_rgb;
varying float v_radius;
varying float v_density;

void vertex() {
	float size = length(MODEL_MATRIX[0].xyz);
	MODELVIEW_MATRIX = VIEW_MATRIX * mat4(INV_VIEW_MATRIX[0], INV_VIEW_MATRIX[1], INV_VIEW_MATRIX[2], MODEL_MATRIX[3]);
	MODELVIEW_MATRIX = MODELVIEW_MATRIX * mat4(vec4(size, 0.0, 0.0, 0.0), vec4(0.0, size, 0.0, 0.0), vec4(0.0, 0.0, size, 0.0), vec4(0.0, 0.0, 0.0, 1.0));
	v_radius = 0.5 * size;
	v_density = COLOR.a;
	v_rgb = COLOR.rgb;
}

void fragment() {
	vec2 q = UV * 2.0 - 1.0;
	float r2 = dot(q, q);
	if (r2 > 1.0) {
		discard;
	}
	vec3 world = (INV_VIEW_MATRIX * vec4(VERTEX, 1.0)).xyz;
	if (rg_in_cabin(world)) {
		discard;
	}
	// Soft edge of the puff and soft contact with the geometry behind it.
	float depth = textureLod(depth_tex, SCREEN_UV, 0.0).r;
	vec4 ndc = vec4(SCREEN_UV * 2.0 - 1.0, depth, 1.0);
	vec4 scene = INV_PROJECTION_MATRIX * ndc;
	float scene_z = scene.z / scene.w;               // view space, negative forward
	float gap = VERTEX.z - scene_z;                  // > 0: the geometry is behind the puff
	float soft = clamp(gap / soft_m, 0.0, 1.0);
	float shape = (1.0 - r2);
	ALBEDO = v_rgb;
	ALPHA = clamp(v_density * shape * soft, 0.0, 1.0);
}

float hg_phase(float cos_t, float g) {
	float d = 1.0 + g * g - 2.0 * g * cos_t;
	return (1.0 - g * g) / (4.0 * 3.14159265 * pow(max(d, 1e-4), 1.5));
}

void light() {
	// Path of the light from the puff's surface to the point P: P is on the mid plane; L points to the light.
	vec3 p = vec3((UV.x * 2.0 - 1.0) * v_radius, (1.0 - UV.y * 2.0) * v_radius, 0.0);
	float pl = dot(p, LIGHT);
	float s = -pl + sqrt(max(pl * pl - dot(p, p) + v_radius * v_radius, 0.0));
	float transmit = exp(-sigma_per_m * v_density * s);
	// Scattering angle between the light's travel direction (-LIGHT) and the way out to the eye (VIEW).
	float phase = hg_phase(dot(-LIGHT, VIEW), g_forward) * 4.0 * 3.14159265; // 1 for isotropic
	DIFFUSE_LIGHT += light_gain * ATTENUATION * LIGHT_COLOR * transmit * phase / 3.14159265;
}
