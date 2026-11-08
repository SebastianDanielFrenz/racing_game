"""Tests of the impostor atlas (impostor.py):
    python tools/cropgen/test_impostor.py [name filter]     or     python -m unittest discover -s tools/cropgen -v

test_delivered_* measure the files in data/textures/crop_art, so build first. The other tests bake one or two impostors into a
temporary folder (a few seconds). The test_sabotage_* functions show that a check reports what it guards, on a broken input.

Recorded sabotages of the CODE (2026-11-04: one line of impostor.py changed, the suite run, the line put back):
  1. shade_at returns 1.0 (the foot-to-tip shade dropped, `return cfg["shade_foot"] + ...` replaced):
     fails test_baked_rgb_carries_the_shade (mean 0.500 against 0.5 * 0.8), test_shade_endpoints.
  2. tuft_mesh leans against its direction (`lean.append((lx * l, lz * l))` -> `(-lx * l, -lz * l)`):
     fails test_mesh_lean_direction (blade 0's tip at z -0.20, not +0.20), test_tuft_vertices_put_the_foot_under_the_ground,
     test_view_azimuth_lean (the tip leans to the wrong side in the picture).
  3. render_view skips dilate (the `dilate(...)` call replaced by the unchanged colour):
     fails test_dilation_colours_the_empty_texels and test_baked_atlas_properties (empty texels are black).
  4. view_basis's screen right negated (`right = np.array([math.cos(a), 0.0, -math.sin(a)])` -> `-math.cos(a), 0.0, math.sin(a)`):
     fails test_view_azimuth_lean.
"""
import copy
import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import crop_art as ca  # noqa: E402
import impostor as im  # noqa: E402

SPEC = ca.load_spec()
WHEAT = ("winter_wheat", 2)


def ribbon_dir(layer, into):
    """A folder holding just the ribbon the impostor reads."""
    ca.write_png(os.path.join(into, "ribbon_%s.png" % layer), ca.to_bytes(ca.ribbon_layer(SPEC["ribbon"], layer, SPEC["ribbon"]["seed"])))
    return into


def entry(look, stage):
    return [e for e in im.entries() if (e["look"], e["stage"]) == (look, stage)][0]


def one_blade():
    """Blade 0 alone, 1 m tall and 0.1 m wide at yaw 0 (it leans along +z, its face is in the x/y plane), and a frame around it."""
    mesh = im.tuft_mesh(SPEC["tuft_mesh"])
    return (im.tuft_vertices(mesh, 1.0, 0.1, 0.12)[:8], mesh["uv"][:8], mesh["f"][:8], mesh["tri"][:6], (2.0, 1.6, -0.2, 1.4))


def test_mesh_matches_the_farm_ribbon_arrays():
    m = im.tuft_mesh(SPEC["tuft_mesh"])
    assert m["f"].shape[0] == 24 and m["tri"].shape == (18, 3)          # three blades, four rows, two sides: 24 vertices, 18 triangles
    assert np.allclose(m["f"][:8], [0, 0, 0.42, 0.42, 0.78, 0.78, 1, 1])
    assert np.allclose(m["uv"][:4], [[0, 1], [1, 1], [0, 0.58], [1, 0.58]])
    # blade 0 at yaw 0: across = x, the tip row is 0.3 wide (taper), the base 1 wide
    assert np.allclose(m["across"][0], [-0.5, 0.0]) and np.allclose(m["across"][7], [0.15, 0.0])
    # blade 1 has the yaw twist: 2 pi (1 + 0.15) / 3
    yaw = 2.0 * np.pi * 1.15 / 3.0
    assert np.allclose(m["across"][8 + 1], [0.5 * np.cos(yaw), 0.5 * np.sin(yaw)])


def test_mesh_lean_direction():
    m = im.tuft_mesh(SPEC["tuft_mesh"])
    # the tip row of blade 0 leans 0.20 of the height along +z (lean direction = across rotated by +90 degrees: (-sin yaw, cos yaw))
    assert np.allclose(m["lean"][6], [0.0, 0.20], atol=1e-12)
    for b in range(3):
        tip = 8 * b + 6
        lean = m["lean"][tip]
        across = m["across"][8 * b + 7] - m["across"][8 * b + 6]
        assert abs(float(np.dot(lean, across))) < 1e-12                        # perpendicular to the blade's face
        assert abs(float(np.linalg.norm(lean)) - (0.20 + 0.08 * b)) < 1e-12   # lean_base + lean_step * b at f = 1
        assert across[0] * lean[1] - across[1] * lean[0] > 0                    # the same handedness for every blade
    assert np.allclose(m["lean"][2], 0.20 * 0.42 ** 2 * np.array([0.0, 1.0]))  # lean * f^2 at the second row


def test_tuft_vertices_put_the_foot_under_the_ground():
    m = im.tuft_mesh(SPEC["tuft_mesh"])
    p = im.tuft_vertices(m, 0.5, 0.2, 0.12)
    assert abs(p[0, 1] + 0.12) < 1e-12 and abs(p[6, 1] - 0.5) < 1e-12      # y = f (h + sink) - sink
    assert abs(p[0, 0] + 0.1) < 1e-12 and abs(p[7, 0] - 0.5 * 0.3 * 0.2) < 1e-12 and abs(p[6, 2] - 0.2 * 0.5) < 1e-12


def test_shade_endpoints():
    cfg = SPEC["impostor"]
    assert abs(im.shade_at(cfg, 0.0) - 0.55) < 1e-12 and abs(im.shade_at(cfg, 1.0) - 1.05) < 1e-12
    assert abs(im.shade_at(cfg, 0.5) - 0.8) < 1e-12


def test_baked_rgb_carries_the_shade():
    """A ribbon that is 0.5 everywhere: what the picture shows of the stand is the foot-to-tip shade alone, mean about 0.5 * 0.8."""
    e = entry(*WHEAT)
    atlas, _ = im.bake(SPEC, e, np.full((256, 64, 3), 0.5))
    covered = atlas[..., 3] > 0.5
    mean = float(atlas[..., :3][covered].mean())
    assert 0.36 < mean < 0.44, mean
    # the tufts are brighter at the top than at the foot of the 5 degree row
    row = atlas[:32, :, :]
    ys = np.nonzero((row[..., 3] > 0.5).any(axis=1))[0]
    top = row[ys[0]:ys[0] + 3, :, :3][row[ys[0]:ys[0] + 3, :, 3] > 0.5].mean()
    foot = row[ys[-1] - 2:ys[-1] + 1, :, :3][row[ys[-1] - 2:ys[-1] + 1, :, 3] > 0.5].mean()
    assert top > foot * 1.3, (top, foot)


def test_layout_is_jittered_and_seeded():
    cfg = SPEC["impostor"]
    e = entry(*WHEAT)
    x, z, yaw, hv = im.layout(cfg, e)
    assert x.shape == (16,)
    sub = cfg["cell_m"] / cfg["tufts_per_side"]
    for i in range(16):
        gx, gz = i % 4, i // 4
        fx = (x[i] + 1.0) / sub - gx
        fz = (z[i] + 1.0) / sub - gz
        assert 0.1 <= fx <= 0.9 and 0.1 <= fz <= 0.9, (i, fx, fz)
    assert hv.min() >= 1.0 - 0.12 - 1e-9 and hv.max() <= 1.12 + 1e-9
    x2, _, _, _ = im.layout(cfg, e)
    assert np.array_equal(x, x2)
    x3, _, _, _ = im.layout(cfg, entry("winter_wheat", 3))
    assert not np.array_equal(x, x3)                                          # the stage is in the seed


def test_entries_skip_unused_stages_and_bare_keys():
    names = {(e["look"], e["stage"]): e for e in im.entries()}
    assert ("field_grass", 2) not in names and ("field_grass", 3) in names     # field_grass never uses tuft stage 2
    assert ("potatoes", 0) not in names                                        # its only key at stage 0 is bare ground
    assert abs(names[("grain_maize", 0)]["h_ref_m"] - 0.1) < 1e-9              # mean of 0.05 and 0.15: the 0 m keys do not count
    assert names[("winter_wheat", 2)]["layer"] == "wheat_2" and names[("winter_wheat", 2)]["look_id"] == 14
    ids = [e["look_id"] for e in im.entries()]
    assert ids == sorted(ids) and ids[0] == 1 and ids[-1] == 14


def test_view_azimuth_lean():
    """Blade 0 leans to +z. Seen from azimuth 45 (the camera on the +x/+z side, screen right = +x, -z) the tip leans to the left of
    the picture, from 315 to the right; seen from the front (0) it leans straight at the camera."""
    v, uv, f, tri, frame = one_blade()
    flat = np.full((256, 64, 3), 0.5)
    xs = np.arange(64)[None, :]

    def tip_x(az):
        a = im.render_view(SPEC, flat, v, uv, f, tri, frame, az, 0)[..., 3][:12]
        return float((a * xs).sum() / a.sum())
    assert abs(tip_x(0) - 31.5) < 0.3
    assert tip_x(45) < 31.5 - 2.0 and tip_x(315) > 31.5 + 2.0
    assert abs((31.5 - tip_x(45)) - (tip_x(315) - 31.5)) < 0.3


def test_opposite_views_are_mirrors_at_the_horizon():
    e = entry(*WHEAT)
    v, uv, f, tri = im.cell_geometry(SPEC, e)
    frame = im.measure_frame(SPEC, e, v, tri)
    rib = np.full((256, 64, 3), 0.5)
    for az in (0, 90):
        a = im.render_view(SPEC, rib, v, uv, f, tri, frame, az, 0)[..., 3]
        b = im.render_view(SPEC, rib, v, uv, f, tri, frame, az + 180, 0)[..., 3]
        assert np.abs(a - b[:, ::-1]).mean() < 0.01, az


def test_dilation_colours_the_empty_texels():
    rgb = np.zeros((8, 8, 3))
    alpha = np.zeros((8, 8))
    rgb[3:5, 3:5] = [0.2, 0.4, 0.6]
    alpha[3:5, 3:5] = 1.0
    out = im.dilate(rgb, alpha, 2)
    assert np.allclose(out[2, 3], [0.2, 0.4, 0.6]) and np.allclose(out[1, 3], [0.2, 0.4, 0.6])   # two texels out
    assert not (out.sum(axis=2) == 0).any()                                                      # the rest takes the mean
    e = entry(*WHEAT)
    atlas, _ = im.bake(SPEC, e, np.full((256, 64, 3), 0.5))
    assert im.check_edges("x", ca.to_bytes(atlas)) == []


def test_baked_atlas_properties():
    e = entry(*WHEAT)
    d = tempfile.mkdtemp()
    try:
        ribbon_dir(e["layer"], d)
        infos = im.build(SPEC, d, ca.LOOKS, only=[WHEAT])
        assert len(infos) == 1
        px = ca.read_png(os.path.join(d, "impostor_winter_wheat_2.png"))
        assert px.shape == (64, 512, 4)
        info = infos[0]
        assert info["width_m"] > 2.0 and info["height_m"] > e["h_ref_m"] and info["foot_offset_m"] > 0
        assert np.array(info["coverage"]).shape == (2, 8)
        assert im.check_view_coverage("x", info["coverage"], e["h_ref_m"]) == []
        assert im.check_edges("x", px) == []
        with open(os.path.join(d, im.SIDECAR), encoding="utf8") as f:
            assert json.load(f)["impostors"][0]["h_ref_m"] == e["h_ref_m"]
        # the higher elevation sees more of the ground between the tufts, the lower one the stand from the side: the pictures differ
        assert np.abs(px[:32].astype(float) - px[32:].astype(float)).mean() > 5.0
    finally:
        shutil.rmtree(d)


def test_two_bakes_are_the_same_bytes():
    e = entry(*WHEAT)
    a, b = tempfile.mkdtemp(), tempfile.mkdtemp()
    try:
        for d in (a, b):
            ribbon_dir(e["layer"], d)
            im.build(SPEC, d, ca.LOOKS, only=[WHEAT])
        for n in ("impostor_winter_wheat_2.png", im.SIDECAR):
            with open(os.path.join(a, n), "rb") as fa, open(os.path.join(b, n), "rb") as fb:
                assert fa.read() == fb.read(), n
    finally:
        shutil.rmtree(a)
        shutil.rmtree(b)


def test_delivered_impostors_pass_every_check():
    assert im.validate() == []
    with open(os.path.join(ca.OUT, im.SIDECAR), encoding="utf8") as f:
        side = json.load(f)
    assert len(side["impostors"]) == len(im.entries())


# The checks' own failures ----------------------------------------------------------------------------------------------

def test_sabotage_empty_and_solid_views_are_named():
    assert im.check_view_coverage("x", [[0.3] * 8, [0.4] * 8]) == []
    assert len(im.check_view_coverage("x", [[0.0] + [0.3] * 7, [0.3] * 7 + [1.0]])) == 2
    assert im.check_view_coverage("x", [[0.01] * 8], 0.5) != [] and im.check_view_coverage("x", [[0.01] * 8], 0.03) == []


def test_sabotage_black_empty_texels_are_named():
    px = np.zeros((4, 4, 4), dtype=np.uint8)
    px[1, 1] = [100, 100, 100, 255]
    assert im.check_edges("x", px) != []
    px[..., :3] = 90
    assert im.check_edges("x", px) == []


def test_sabotage_missing_impostor_is_named():
    e = entry(*WHEAT)
    d = tempfile.mkdtemp()
    try:
        ribbon_dir(e["layer"], d)
        im.build(SPEC, d, ca.LOOKS, only=[WHEAT])
        os.remove(os.path.join(d, "impostor_winter_wheat_2.png"))
        assert any("impostor_winter_wheat_2.png is not built" in b for b in im.validate(d, ca.LOOKS, ca.SPEC))
    finally:
        shutil.rmtree(d)


def test_sabotage_stale_sidecar_is_named():
    e = entry(*WHEAT)
    d = tempfile.mkdtemp()
    try:
        ribbon_dir(e["layer"], d)
        im.build(SPEC, d, ca.LOOKS, only=[WHEAT])
        p = os.path.join(d, im.SIDECAR)
        with open(p, encoding="utf8") as f:
            side = json.load(f)
        side["impostors"][0]["h_ref_m"] = 9.0
        with open(p, "w", encoding="utf8") as f:
            json.dump(side, f)
        assert any("h_ref_m" in b for b in im.validate(d, ca.LOOKS, ca.SPEC))
    finally:
        shutil.rmtree(d)


def test_sabotage_missing_mesh_source_refused():
    bad = copy.deepcopy(SPEC)
    del bad["sources"]["tuft_mesh"]
    d = tempfile.mkdtemp()
    try:
        p = os.path.join(d, "s.json")
        with open(p, "w", encoding="utf8") as f:
            json.dump(bad, f)
        try:
            ca.load_spec(p)
        except ValueError as e:
            assert "tuft_mesh" in str(e)
            return
        raise AssertionError("a spec without a tuft_mesh source was taken")
    finally:
        shutil.rmtree(d)


class ImpostorTests(unittest.TestCase):
    """The module-level test_* functions as unittest cases, so that `unittest discover` (and CTest) runs them."""


for _name, _fn in list(globals().items()):
    if _name.startswith("test_") and callable(_fn):
        setattr(ImpostorTests, _name, (lambda f: lambda self: f())(_fn))
del _name, _fn


if __name__ == "__main__":
    flt = sys.argv[1] if len(sys.argv) > 1 else ""
    fails = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and flt in name:
            try:
                fn()
                print("ok   " + name)
            except AssertionError as e:
                fails += 1
                print("FAIL %s %s" % (name, e))
    sys.exit(1 if fails else 0)
