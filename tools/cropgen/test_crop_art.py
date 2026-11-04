"""Tests of the crop art (ribbons and canopy tiles; the impostors are in test_impostor.py):
    python tools/cropgen/test_crop_art.py [name filter]     or     python -m unittest discover -s tools/cropgen -v

Ported from the farm's tools/farmgen/test_crop_art.py (racing_game tools/cropgen, docs/fields_plan.md 2.2).
test_delivered_* measure the files in data/textures/crop_art, so build first. The test_sabotage_* functions are the recorded
sabotages: each breaks one thing and shows that the check it guards reports it.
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

SPEC = ca.load_spec()
SMALL = copy.deepcopy(SPEC["canopy"])
SMALL["size"] = 128
SMALL["supersample"] = 2


def small_spec():
    s = copy.deepcopy(SPEC)
    s["canopy"] = copy.deepcopy(SMALL)
    return s


def test_delivered_files_pass_every_check():
    assert ca.validate() == []


def test_two_builds_are_the_same_bytes():
    a = tempfile.mkdtemp()
    b = tempfile.mkdtemp()
    try:
        ca.build(small_spec(), a)
        ca.build(small_spec(), b)
        names = sorted(os.listdir(a))
        assert names == sorted(os.listdir(b)) and len(names) == 36
        for n in names:
            with open(os.path.join(a, n), "rb") as fa, open(os.path.join(b, n), "rb") as fb:
                assert fa.read() == fb.read(), n
    finally:
        shutil.rmtree(a)
        shutil.rmtree(b)


def test_png_round_trip():
    px = np.arange(4 * 5 * 4, dtype=np.uint8).reshape(4, 5, 4)
    d = tempfile.mkdtemp()
    try:
        p = os.path.join(d, "x.png")
        ca.write_png(p, px)
        assert np.array_equal(ca.read_png(p), px)
    finally:
        shutil.rmtree(d)


def test_every_crop_look_has_its_tiles():
    with open(ca.LOOKS, encoding="utf8") as f:
        looks = json.load(f)
    for name, c in looks["crops"].items():
        assert c["canopy_tile"] in SPEC["canopy"]["tiles"], name
        assert c["canopy_tile_late"] in SPEC["canopy"]["tiles"], name
        assert c["tuft_set"] in looks["art"]["tuft_sets"], name


def test_stages_of_a_set_differ():
    for s in ("wheat", "barley", "rapeseed", "maize", "beet"):
        layers = [ca.ribbon_layer(SPEC["ribbon"], "%s_%d" % (s, i), SPEC["ribbon"]["seed"]) for i in range(5)]
        for i in range(4):
            assert np.abs(layers[i] - layers[i + 1]).mean() > 0.005 or s == "beet", (s, i)


def test_cover_mask_shows_the_cover():
    t = ca.canopy_tile(SMALL, "cereal_green")
    for c in (0.05, 0.3, 0.8):
        assert abs(float(np.mean(t[..., 3] > 1.0 - c)) - c) < ca.FLAT_TOL


# The checks' own failures ----------------------------------------------------------------------------------------------

def test_sabotage_no_wrap_shows_at_the_edge():
    t = ca.canopy_tile(SMALL, "beet_leaf", wrap=False)
    # With no wrap a plant ends at the edge: a clean tile stays quiet, this one speaks.
    assert ca.check_wrap("x", ca.to_bytes(t)) != []
    assert ca.check_wrap("x", ca.to_bytes(ca.canopy_tile(SMALL, "beet_leaf"))) == []


def test_sabotage_no_flat_histogram():
    t = ca.canopy_tile(SMALL, "cereal_green", flatten=False)
    assert ca.check_flat("x", ca.to_bytes(t)[..., 3]) != []


def test_sabotage_mean_left_alone():
    px = ca.to_bytes(ca.ribbon_layer(SPEC["ribbon"], "wheat_0", 1))
    assert ca.check_mean("x", px) == []
    assert ca.check_mean("x", (px * 0.8).astype(np.uint8)) != []


def test_sabotage_blotches_repeat():
    cfg = ca.load_spec()["canopy"]
    assert not ca.check_even("weed_patch", ca.to_bytes(ca.canopy_tile(cfg, "weed_patch")))
    assert ca.check_even("weed_patch", ca.to_bytes(ca.canopy_tile(cfg, "weed_patch", even=False)))


def test_sabotage_salt_is_no_plant():
    rng = np.random.default_rng(1)
    assert ca.check_plant_cover("x", (rng.uniform(0.0, 1.0, (128, 128)) * 255).astype(np.uint8), SMALL) != []


def test_sabotage_missing_layer_is_named():
    d = tempfile.mkdtemp()
    try:
        ca.build(small_spec(), d)
        os.remove(os.path.join(d, "ribbon_wheat_3.png"))
        path = os.path.join(d, "spec.json")
        with open(path, "w", encoding="utf8") as f:
            json.dump(small_spec(), f)
        assert any("wheat_3" in b for b in ca.validate(d, ca.LOOKS, path))
    finally:
        shutil.rmtree(d)


def test_sabotage_untagged_source_refused():
    bad = copy.deepcopy(SPEC)
    bad["sources"]["ribbon"] = "from memory"
    d = tempfile.mkdtemp()
    try:
        p = os.path.join(d, "s.json")
        with open(p, "w", encoding="utf8") as f:
            json.dump(bad, f)
        try:
            ca.load_spec(p)
        except ValueError as e:
            assert "ribbon" in str(e)
            return
        raise AssertionError("an untagged source was taken")
    finally:
        shutil.rmtree(d)


class CropArtTests(unittest.TestCase):
    """The module-level test_* functions as unittest cases, so that `unittest discover` (and CTest) runs them."""


for _name, _fn in list(globals().items()):
    if _name.startswith("test_") and callable(_fn):
        setattr(CropArtTests, _name, (lambda f: lambda self: f())(_fn))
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
