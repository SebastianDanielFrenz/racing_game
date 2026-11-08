// game/shaders/field/field_detail_hook.gdshaderinc - where finer field detail enters the medium and high tiers (fields plan F5,
// docs/fields_plan.md 2.2): racing_game draws every field from its table row alone, so this stub changes nothing. The farm replaces
// this file (plan M1b) with one that reads its work and crop pages and overwrites the row's values per position: crop height, look,
// stage, cover and stress where a machine has worked, stubble where it has cut.
//
// pos: the point's world position modulo 1024 m (east, north; field_crop_pos1024). row: the field's table slot. t1, t2, t3: the
// row's texels (rg/field_looks.h), already read; a replacement writes what is true at pos into them.
void field_detail(vec2 pos, int row, inout vec4 t1, inout vec4 t2, inout vec4 t3) {
}
