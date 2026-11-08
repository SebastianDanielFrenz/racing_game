// game/shaders/field/crop_light.gdshaderinc - the terrain's diffuse (terrain.gdshader light(), its ambient floor 0.12, no gloss), so the
// lid, the tufts and the billboards sit in the same light as the ground beside them. The farm's crop_light.gdshaderinc for racing_game's
// terrain, whose plain-colour path (rg_surface_detail 0) multiplies by ALBEDO in light() as well.

// Included after field_crop.gdshaderinc (rg_surface_detail).

void light() {
	float ndotl = max(dot(NORMAL, LIGHT), 0.0);
	float lambert = (0.12 + 0.88 * ndotl) * ATTENUATION;
	if (rg_surface_detail > 0) {
		DIFFUSE_LIGHT += LIGHT_COLOR / PI * lambert;
	} else {
		DIFFUSE_LIGHT += ALBEDO * LIGHT_COLOR * lambert;
	}
}
