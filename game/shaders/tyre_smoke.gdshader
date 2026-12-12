shader_type spatial;
// Tyre smoke, S2 (RACE-17): one box per smoking car's density grid, raymarched in the fragment shader. The simulation and
// the splat run in the engine-neutral core on the session's stepping thread; this shader only reads the 3D texture the
// renderer uploads (rgba: r,g,b = smoke tint, a = density / grid_density_full).
//
//   - extinction per step: exp(-sigma * density * step);
//   - in-scattering: ambient + sun/moon (Henyey-Greenstein, g from the JSON), lit, never self-glowing;
//   - short self-shadow march toward the sun through the same density;
//   - stops at opaque scene geometry using the depth texture;
//   - fewer steps for a far grid (steps near/far from the JSON);
//   - S3 look: a second, finer noise octave eats the THIN parts of the cloud into wisps while the dense core stays solid
//     (wisp_strength), the sun term is a 3-octave multiple-scattering sum (Wrenninge) so a deep cloud is not black in its
//     core, and the sky ambient is brighter on top than underneath;
//   - works on Mobile, Forward+ and in stereo (CAMERA_POSITION_WORLD and the depth reconstruction are per eye).
// S2e: depth_test_disabled + only the BACK faces of the box are shaded. With the depth test on, the box's far faces below the
// road (and behind the car) fail it, so a camera inside or near the cloud lost every ray that leaves the box through a face
// the road hides: a box around the camera in which no smoke showed. Back faces exist for every ray that meets the box (also
// when the camera is inside, or the front face is cut by the near plane); the march itself stops at opaque geometry with the
// depth texture, so no hardware depth test is needed.
render_mode unshaded, cull_disabled, depth_draw_never, depth_test_disabled, blend_mix, fog_disabled;

uniform sampler3D density_tex : filter_linear, repeat_disable;
uniform sampler2D depth_tex : hint_depth_texture, repeat_disable, filter_nearest;
uniform sampler3D noise_tex : filter_linear, repeat_enable;
uniform mat4 world_to_local;      // Godot world -> the grid box's local frame (metres, centred on the box)
uniform mat4 grid_to_world;       // local grid frame -> Godot world (for the world-space billow noise)
uniform vec3 box_size = vec3(1.0); // the box extent in metres (nx*cell, ny*cell, nz*cell)
uniform vec3 grid_dims = vec3(1.0);
uniform float cell_m = 0.2;
uniform float density_scale = 1.0; // graphics.smoke_density
uniform float density_full = 1.0;  // grid_density_full: the density byte 255 stands for
uniform float sigma_per_m = 2.5;
uniform float g_forward = 0.6;
uniform float light_gain = 1.0;
uniform vec3 sun_direction = vec3(0.0, 1.0, 0.0); // toward the sun/moon, world space
uniform vec3 sun_color = vec3(1.0);
uniform float sun_energy = 1.0;
uniform vec3 ambient_color = vec3(0.35);
uniform float ambient_min = 0.0;   // floor of the ambient light (light_ambient_min)
uniform float sun_iso = 0.0;       // isotropic share of the sun term (light_sun_iso)
uniform int steps_near = 48;
uniform int steps_far = 20;
uniform float far_distance_m = 35.0;
uniform int shadow_steps = 6;
uniform float shadow_distance_m = 3.0;
uniform float noise_scale = 0.12;      // noise cells per metre
uniform float noise_strength = 0.45;   // density x (1 +/- strength)
uniform float noise_wind = 0.15;       // pattern advection per m/s of wind (texture units / s)
uniform float noise_rise = 0.06;       // vertical pattern drift (texture units / s)
uniform float detail_scale = 0.37;     // second octave: noise cells per metre
uniform float wisp_strength = 0.8;     // how much the detail octave erodes thin smoke (0 = off)
uniform float ms_gain = 1.0;           // multiple scattering: weight of the 2nd/3rd octave (0 = single scattering only)
uniform float time_s = 0.0;
uniform vec3 wind_world = vec3(0.0);

varying vec3 v_world;

void vertex() {
	v_world = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

float hg_phase(float cos_t, float g) {
	float d = 1.0 + g * g - 2.0 * g * cos_t;
	return (1.0 - g * g) / (4.0 * 3.14159265 * pow(max(d, 1e-4), 1.5));
}

void fragment() {
	vec3 cam = CAMERA_POSITION_WORLD;
	vec3 ray = v_world - cam;
	float ray_len = length(ray);
	if (ray_len < 1e-5) {
		discard;
	}
	vec3 rd = ray / ray_len;
	// Move the ray into the grid box's local (metres, centred) frame.
	vec3 ro = (world_to_local * vec4(cam, 1.0)).xyz;
	vec3 rdl = (world_to_local * vec4(rd, 0.0)).xyz;
	rdl = normalize(rdl);
	vec3 half_box = box_size * 0.5;
	// Only the far (back) faces run the march, from the camera (inside) or from the near intersection (outside).
	if (FRONT_FACING) {
		discard;
	}
	vec3 inv = 1.0 / rdl;
	vec3 t0 = (-half_box - ro) * inv;
	vec3 t1 = (half_box - ro) * inv;
	vec3 tmin = min(t0, t1);
	vec3 tmax = max(t0, t1);
	float tn = max(max(tmin.x, tmin.y), tmin.z);
	float tf = min(min(tmax.x, tmax.y), tmax.z);
	if (tf < max(tn, 0.0)) {
		discard;
	}
	tn = max(tn, 0.0);

	// Opaque scene geometry stops the march.
	float depth = textureLod(depth_tex, SCREEN_UV, 0.0).r;
	vec4 ndc = vec4(SCREEN_UV * 2.0 - 1.0, depth, 1.0);
	vec4 vpos = INV_PROJECTION_MATRIX * ndc;
	vpos.xyz /= vpos.w;
	vec3 scene_world = (INV_VIEW_MATRIX * vec4(vpos.xyz, 1.0)).xyz;
	float t_scene = length(scene_world - cam);
	tf = min(tf, t_scene - 0.01);
	if (tf <= tn) {
		discard;
	}

	float lod = clamp(ray_len / max(far_distance_m, 1.0), 0.0, 1.0);
	int steps = int(mix(float(steps_near), float(steps_far), lod));
	float step_len = (tf - tn) / float(max(steps, 1));

	vec3 sun_dir = normalize(sun_direction);
	vec3 pos = ro + rdl * tn;
	vec3 scattered = vec3(0.0);
	float transmittance = 1.0;
	float ds = shadow_distance_m / float(max(shadow_steps, 1));

	for (int i = 0; i < 128; i++) {
		if (i >= steps || transmittance < 0.01) {
			break;
		}
		vec3 cell = (pos + half_box) / cell_m;
		if (any(lessThan(cell, vec3(0.0))) || any(greaterThan(cell, grid_dims))) {
			pos += rdl * step_len;
			continue;
		}
		vec4 s = texture(density_tex, (cell + 0.5) / grid_dims);
		float density = s.a * s.a * density_full * density_scale; // the alpha byte is sqrt(density / full)
		// Billows: a small tiling 3D noise in world space, scrolled with the wind and rising. One extra fetch per step.
		vec3 p_world = (grid_to_world * vec4(pos, 1.0)).xyz;
		vec3 nuv = p_world * noise_scale + wind_world * (noise_wind * time_s) + vec3(0.0, noise_rise * time_s, 0.0);
		float n = texture(noise_tex, nuv).r;
		density *= mix(1.0 - noise_strength, 1.0 + noise_strength, n);
		// Detail octave, advected faster and the other way round so the billows slide over each other; thin smoke (low
		// density) is eaten by its low values into wisps, a dense core (dn -> 1) is untouched.
		vec3 nuv2 = p_world * detail_scale - wind_world * (noise_wind * 1.7 * time_s) + vec3(0.37, noise_rise * 2.3 * time_s, 0.11);
		float n2 = texture(noise_tex, nuv2).g;
		float dn = clamp(density / max(density_full, 1e-5) * 0.8, 0.0, 1.0);
		float wisp = smoothstep(0.36, 0.64, mix(n2, 1.0, dn * dn * dn));
		density *= mix(1.0, wisp * 1.7, wisp_strength);
		if (density > 0.002) {
			vec3 tint = s.rgb;
			float up_t = clamp(cell.z / max(grid_dims.z, 1.0), 0.0, 1.0);
			vec3 light = max(ambient_color, vec3(ambient_min)) * mix(0.78, 1.08, up_t);
			if (sun_energy > 0.0) {
				// Short shadow march toward the sun: the smoke shadows itself (optical depth, then 3 scattering octaves).
				float od = 0.0;
				vec3 lp = pos;
				for (int j = 0; j < 32; j++) {
					if (j >= shadow_steps) {
						break;
					}
					lp += sun_dir * ds;
					vec3 lcell = (lp + half_box) / cell_m;
					if (any(lessThan(lcell, vec3(0.0))) || any(greaterThan(lcell, grid_dims))) {
						break;
					}
					float la = texture(density_tex, (lcell + 0.5) / grid_dims).a;
					od += sigma_per_m * la * la * density_full * density_scale * ds;
				}
				float cos_t = dot(-rd, sun_dir);
				float sun_term = 0.0;
				float a = 1.0;
				float b = 1.0;
				float c = 1.0;
				for (int o = 0; o < 3; o++) {
					float ph = hg_phase(cos_t, g_forward * c) * 4.0 * 3.14159265;
					sun_term += a * exp(-od * b) * mix(ph, 1.0, sun_iso);
					a *= 0.5 * ms_gain;
					b *= 0.5;
					c *= 0.5;
				}
				light += sun_color * (sun_energy * sun_term);
			}
			float ext = exp(-sigma_per_m * density * step_len);
			scattered += transmittance * tint * light * (1.0 - ext) * light_gain;
			transmittance *= ext;
		}
		pos += rdl * step_len;
	}
	float alpha = 1.0 - transmittance;
	if (alpha < 0.004) {
		discard;
	}
	ALBEDO = scattered / max(alpha, 1e-4);
	ALPHA = alpha;
}
