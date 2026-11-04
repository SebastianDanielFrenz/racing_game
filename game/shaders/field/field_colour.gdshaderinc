// game/shaders/field/field_colour.gdshaderinc - the colour tier of the fields plan (F3, docs/fields_plan.md 2.3).
//
// rg::apply_field_colours (core/include/rg/field_colours.h) writes a field's far colour into the terrain chunk vertex
// colours with the vertex kind COLOR.a = 0.8 (rg::kFieldKindAlpha 204). Its RGB are sqrt of linear light, as the
// farm's region renderer stores them. With surface detail off terrain.gdshader needs nothing: ALBEDO = COLOR.rgb and
// its light() multiplies by ALBEDO twice, so the field shows its linear colour. With surface detail on the colour
// would only pick the grass or dirt layer, so terrain.gdshader mixes the field colour over the natural-ground layers
// with field_weight(kind), keeping the layer texture's brightness grain (the farm's unsimulated-field rule).
//
// The band is narrow because every natural-ground (1) to road (0) triangle also interpolates through 0.8: a wide band
// would draw a strip of COLOR.rgb squared along every road. With 0.76..0.84 that strip is at most a few per cent of
// one triangle edge; a field-to-road edge shows a thin margin of the natural layer before the road blend (0.6..0.4).

// 1 at the field kind 0.8, 0 at natural ground (>= 0.84) and towards the road (<= 0.76).
float field_weight(float kind) {
	return smoothstep(0.84, 0.82, kind) * smoothstep(0.76, 0.78, kind);
}

// The field's linear colour from the vertex RGB (sqrt of linear light), in the encoding ALBEDO takes in this renderer
// (sRGB-encoded under gl_compatibility, linear otherwise - see terrain.gdshader's mean_colour).
vec3 field_albedo(vec3 vertex_rgb) {
	vec3 lin = vertex_rgb * vertex_rgb;
#if CURRENT_RENDERER == RENDERER_COMPATIBILITY
	return mix(1.055 * pow(lin, vec3(1.0 / 2.4)) - 0.055, lin * 12.92, lessThan(lin, vec3(0.0031308)));
#else
	return lin;
#endif
}

// Mixes the field colour over `albedo` (the natural-ground layers at this fragment), keeping the layer's brightness
// grain against its own mean `mean_albedo` (clamped to 0.7..1.3, the farm's farm_region_ground rule) so the field is
// not a flat sheet up close. `weight` = field_weight(kind), already reduced where rock takes over.
vec3 field_mix(vec3 albedo, vec3 mean_albedo, vec3 vertex_rgb, float weight) {
	if (weight <= 0.001) { return albedo; }
	float grain = clamp(dot(albedo, vec3(0.333)) / max(dot(mean_albedo, vec3(0.333)), 0.01), 0.7, 1.3);
	return mix(albedo, field_albedo(vertex_rgb) * grain, weight);
}
