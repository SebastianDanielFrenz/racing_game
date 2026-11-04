"""Crop art: the ribbon layers of the near tufts, the canopy tiles of the lid and the impostor atlas of the billboards.

racing_game tools/cropgen, ported from the farm's tools/farmgen/crop_art.py (docs/fields_plan.md 2.2: crop_art moves upstream as
tools/cropgen); the farm deletes its copy in M1b. The ribbon and canopy code is the farm's, byte for byte in what it writes;
the impostor atlas (impostor.py) is new here.

    python tools/cropgen/crop_art.py build        # data/world/crop_art.json -> data/textures/crop_art/*.png (ribbons, canopy tiles, impostors)
    python tools/cropgen/crop_art.py validate     # the delivered files against the spec and the rules
    python tools/cropgen/crop_art.py sheet [-o out/cropgen/crop_art.png]

Numpy and the standard library only, so it runs with what is installed; the PNG writer is zlib. Same bytes on every run:
the seeds are in the spec and nothing reads the clock. No texture comes from outside.

A ribbon is the painted face of an opaque blade, tip at row 0 (UV.y 0 at the tip in crop_tuft.gdshader). A canopy tile is
many tufts rasterised from above with wrap-around into a tile, RGB the detail, alpha the height. The alpha's histogram is
flattened so that the texels above 1 - c are the share c of the tile: the shader's cover mask shows exactly the cover the
crop has, plants first (a whole plant wins at a low cover, not single pixels).

RGB is linear detail around 0.5 (the shaders do colour * art.rgb * 2), so a layer's mean is forced to 0.5 and the far
colour does not move when a stage changes art.
"""
import argparse
import json
import os
import struct
import sys
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
SPEC = os.path.join(REPO, "data", "world", "crop_art.json")
LOOKS = os.path.join(REPO, "data", "world", "crop_looks.json")
OUT = os.path.join(REPO, "data", "textures", "crop_art")
MEAN_TOL = 0.01          # a layer's mean against 0.5
FLAT_TOL = 0.02          # share of texels above 1 - c against c
SEAM_RATIO = 1.5         # step across the wrap edge against the step between two neighbours inside
EVEN_LIMIT = 0.07        # spread of 2 m blocks against the spread of the texels: measured at most 0.060 with even_cycles 6, weed_patch 0.39, the big leaves 0.11-0.13 without


def load_spec(path=SPEC):
    with open(path, encoding="utf8") as f:
        spec = json.load(f)
    if spec.get("format") != "rg.crop_art/1":
        raise ValueError("crop_art: format must be rg.crop_art/1")
    for key, text in spec.get("sources", {}).items():
        if not text.startswith(("C:", "D:", "M:", "AS:")):
            raise ValueError("crop_art: source %s must start with C:, D:, M: or AS:" % key)
    for block in ("ribbon", "canopy", "tuft_mesh", "impostor"):
        if block not in spec.get("sources", {}):
            raise ValueError("crop_art: no source for %s" % block)
    return spec


def art_names(looks_path=LOOKS):
    """The layer order of the game: crop_looks.json's art block, the loader resolves its names against it."""
    with open(looks_path, encoding="utf8") as f:
        art = json.load(f)["art"]
    ribbon = ["%s_%d" % (s, i) for s in art["tuft_sets"] for i in range(art["tuft_stages"])] + list(art["extra_layers"])
    return ribbon, list(art["canopy_tiles"])


def write_png(path, pixels):
    """8 bit RGB or RGBA from a (h, w, c) uint8 array: stored by zlib at a fixed level, so the bytes are the same."""
    h, w, c = pixels.shape
    raw = b"".join(b"\x00" + pixels[y].tobytes() for y in range(h))

    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xffffffff)
    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2 if c == 3 else 6, 0, 0, 0)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def read_png(path):
    """Only what write_png writes."""
    with open(path, "rb") as f:
        b = f.read()
    pos = 8
    idat = b""
    w = h = c = 0
    while pos < len(b):
        n = struct.unpack(">I", b[pos:pos + 4])[0]
        tag = b[pos + 4:pos + 8]
        body = b[pos + 8:pos + 8 + n]
        if tag == b"IHDR":
            w, h, _, ct = struct.unpack(">IIBB", body[:10])
            c = 3 if ct == 2 else 4
        elif tag == b"IDAT":
            idat += body
        pos += 12 + n
    raw = np.frombuffer(zlib.decompress(idat), dtype=np.uint8).reshape(h, w * c + 1)
    if np.any(raw[:, 0] != 0):
        raise ValueError("%s: filtered rows, not written by write_png" % path)
    return raw[:, 1:].reshape(h, w, c)


def normalise_mean(rgb):
    """Brightness scaled so the mean over the channels is 0.5, then a second pass for what the clipping took."""
    out = rgb.astype(np.float64)
    for _ in range(4):
        out = np.clip(out * (0.5 / max(out.mean(), 1e-6)), 0.0, 1.0)
    return out


# Ribbon -------------------------------------------------------------------------------------------------------------

def _zone_shade(z, s, f, rng):
    """Brightness of a zone at (s across 0..1, f along the zone 0..1, foot to end)."""
    kind = z["kind"]
    across = np.abs(s - 0.5) * 2.0
    if kind in ("leaf", "broad"):
        v = z["foot"] + (z["tip"] - z["foot"]) * f
        n = max(1, int(z["veins"]))
        if kind == "leaf":
            veins = np.cos(s * np.pi * 2.0 * n)
        else:                    # a broad leaf's side veins run out from the midrib towards the tip
            veins = np.cos((across * 0.9 + f * 1.3) * np.pi * 2.0 * n * 0.5)
        v = v * (1.0 + 0.07 * veins)
        v = v + z["midrib"] * np.exp(-np.square((s - 0.5) / 0.05))
    elif kind == "stem":
        v = (z["foot"] + (z["tip"] - z["foot"]) * f) * (0.82 + 0.28 * np.sin(np.clip(s, 0.0, 1.0) * np.pi))
        n = int(z.get("nodes", 0))
        for i in range(n):
            v = v - 0.22 * np.exp(-np.square((f - (i + 0.6) / n) / 0.018))
    elif kind == "ear":
        rows = max(1, int(z["rows"]))
        step = max(1e-3, float(z["cell"]))
        along = np.cos(f / step * np.pi) * np.cos(s * rows * np.pi * 2.0)
        v = z["shade"] * (1.0 + z["contrast"] * along)
        if z.get("awn", 0.0) > 0.0:
            line = np.cos((s + f * 0.3) * np.pi * 18.0)
            v = v * (1.0 + z["awn"] * 0.5 * line * f)
    elif kind == "pods":
        v = z["shade"] * (1.0 + z["contrast"] * np.cos((s + 0.05 * np.sin(f * 7.0)) * np.pi * 2.0 * z["pods"]))
    elif kind == "flower":
        h, w = s.shape
        v = np.full(s.shape, float(z["shade"]))
        for _ in range(int(z["flecks"])):
            y = int(rng.integers(0, h))
            x = int(rng.integers(0, w))
            r = int(rng.integers(1, 4))
            v[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1] *= 1.0 + z["contrast"] * (1 if rng.integers(0, 2) else -1)
    else:
        raise ValueError("crop_art: unknown zone kind %s" % kind)
    if z.get("streak", 0.0) > 0.0:
        h, w = s.shape
        line = rng.normal(0.0, 1.0, w)
        line = np.convolve(np.concatenate([line, line, line]), np.ones(3) / 3.0, "same")[w:2 * w]
        v = v * (1.0 + z["streak"] * np.broadcast_to(line, s.shape))
    return v


def ribbon_layer(cfg, name, seed):
    """One ribbon: (h, w, 3) float RGB around 0.5."""
    w = int(cfg["width"])
    h = int(cfg["height"])
    layer = cfg["layers"][name]
    rng = np.random.default_rng([seed, sum(name.encode())])
    ss = (np.arange(w) + 0.5) / w
    ff = 1.0 - (np.arange(h) + 0.5) / h       # row 0 is the tip
    s, f = np.meshgrid(ss, ff)
    rgb = np.zeros((h, w, 3))
    start = 0.0
    for z in layer["zones"]:
        end = float(z["to"])
        mask = (f >= start) & (f < end + 1e-9)
        local = (f - start) / max(end - start, 1e-6)
        shade = _zone_shade(z, s, np.clip(local, 0.0, 1.0), rng)
        tint = z.get("tint", [1.0, 1.0, 1.0])
        for c in range(3):
            rgb[..., c][mask] = (shade * tint[c])[mask]
        start = end
    return normalise_mean(rgb * 0.5)


# Canopy --------------------------------------------------------------------------------------------------------------

def _strokes(rng, count, n_side, m_per_px, cfg, origin, bias, zbase, zgain, shade_range):
    """Points of `count` tapered strokes from their plants: arrays x, y, radius, z, shade."""
    pts = 10
    x0, y0, plant = origin
    ang = rng.uniform(0.0, 2.0 * np.pi, count)
    length = rng.uniform(cfg["length_m"][0], cfg["length_m"][1], count) / m_per_px
    width = rng.uniform(cfg["width_m"][0], cfg["width_m"][1], count) / m_per_px
    bend = rng.uniform(-1.0, 1.0, count) * cfg.get("bend", 0.0)
    shade = rng.uniform(shade_range[0], shade_range[1], count)
    t = (np.arange(pts) + 0.5) / pts
    a = ang[:, None] + bend[:, None] * t[None, :]
    px = x0[:, None] + (np.cos(a) * t[None, :]) * length[:, None]
    py = y0[:, None] + (np.sin(a) * t[None, :]) * length[:, None]
    taper = np.sqrt(np.clip(np.sin(np.pi * np.clip(t * 0.92 + 0.05, 0.0, 1.0)), 0.05, 1.0))
    rad = np.maximum(0.5 * width[:, None] * taper[None, :], 0.6)
    z = bias[plant][:, None] * zbase + (zgain * np.sin(np.pi * t))[None, :] * rng.uniform(0.6, 1.0, count)[:, None]
    sh = shade[:, None] * (0.86 + 0.28 * t)[None, :]
    return px.ravel(), py.ravel(), rad.ravel(), z.ravel(), sh.ravel()


def _raster(n, px, py, rad, z, sh, wrap=True):
    """Height-ordered discs into height and shade images, n x n."""
    height = np.full((n, n), -1.0)
    shade = np.zeros((n, n))
    ix = np.floor(px).astype(np.int64)
    iy = np.floor(py).astype(np.int64)
    r = np.ceil(rad).astype(np.int64)
    xs, ys, zs, ss = [], [], [], []
    for radius in np.unique(r):
        sel = r == radius
        yy, xx = np.mgrid[-radius:radius + 1, -radius:radius + 1]
        keep = np.square(xx) + np.square(yy) <= radius * radius + 0.5
        kx = xx[keep][None, :]
        ky = yy[keep][None, :]
        xs.append((ix[sel][:, None] + kx).ravel())
        ys.append((iy[sel][:, None] + ky).ravel())
        count = kx.shape[1]
        zs.append(np.repeat(z[sel], count))
        ss.append(np.repeat(sh[sel], count))
    xs = np.concatenate(xs)
    ys = np.concatenate(ys)
    zs = np.concatenate(zs)
    ss = np.concatenate(ss)
    if wrap:
        xs = np.mod(xs, n)
        ys = np.mod(ys, n)
    else:
        ok = (xs >= 0) & (xs < n) & (ys >= 0) & (ys < n)
        xs, ys, zs, ss = xs[ok], ys[ok], zs[ok], ss[ok]
    order = np.argsort(zs, kind="stable")
    height[ys[order], xs[order]] = zs[order]       # repeated indices: the last one stays, the highest
    shade[ys[order], xs[order]] = ss[order]
    return height, shade


def flatten_histogram(alpha):
    """Rank to 0..1 with ties broken by position, so the share of texels above 1 - c is c."""
    flat = alpha.ravel()
    order = np.argsort(flat, kind="stable")
    rank = np.empty_like(order)
    rank[order] = np.arange(flat.size)
    return (rank.astype(np.float64) / max(flat.size - 1, 1)).reshape(alpha.shape)


def high_pass(a, cycles):
    """Takes out what repeats visibly: every wave of `cycles` or fewer per tile, the tile's own mean stays. Above a field a tile is
    read at its 8 m period by its blotches, not by its leaves, and the leaves are all finer than this."""
    n = a.shape[0]
    f = np.fft.fft2(a)
    k = np.fft.fftfreq(n) * n
    r2 = k[:, None] ** 2 + k[None, :] ** 2
    f[(r2 > 0) & (r2 <= cycles * cycles)] = 0.0
    return np.fft.ifft2(f).real


def canopy_tile(cfg, name, wrap=True, flatten=True, even=True):
    """One tile: (n, n, 4) float RGB around 0.5, alpha a height with a flat histogram."""
    tile = cfg["tiles"][name]
    n = int(cfg["size"]) * int(cfg["supersample"])
    m_per_px = float(cfg["tile_m"]) / n
    rng = np.random.default_rng([int(cfg["seed"]), sum(name.encode())])
    area = float(cfg["tile_m"]) ** 2
    plants = max(1, int(round(tile["plants_m2"] * area)))
    if "clumps" in tile:
        count = max(1, int(round(tile["clumps"]["count_m2"] * area)))
        cx = rng.uniform(0.0, n, count)
        cy = rng.uniform(0.0, n, count)
        pick = rng.integers(0, count, plants)
        spread = tile["clumps"]["radius_m"] / m_per_px
        x = cx[pick] + rng.normal(0.0, spread, plants)
        y = cy[pick] + rng.normal(0.0, spread, plants)
    else:
        # A jittered lattice, so a plant stand is even: a low cover is not bald patches and clumps.
        side = int(np.ceil(np.sqrt(plants)))
        gx, gy = np.meshgrid(np.arange(side), np.arange(side))
        keep = rng.permutation(side * side)[:plants]
        x = (gx.ravel()[keep] + rng.uniform(0.0, 1.0, plants)) * n / side
        y = (gy.ravel()[keep] + rng.uniform(0.0, 1.0, plants)) * n / side
    bias = rng.uniform(0.0, 1.0, plants)
    leaves = rng.integers(tile["leaves"][0], tile["leaves"][1] + 1, plants)
    plant = np.repeat(np.arange(plants), leaves)
    k = float(tile["plant_bias"])
    parts = [_strokes(rng, plant.size, n, m_per_px, tile, (x[plant], y[plant], plant), bias, k, 1.0 - k, tile["shades"])]
    if "heads" in tile:
        heads = tile["heads"]
        hp = np.repeat(np.arange(plants), int(heads["per_plant"]))
        jit = rng.uniform(-0.05, 0.05, (hp.size, 2)) / m_per_px
        lift = float(heads["lift"])
        cfg_h = {"length_m": heads["length_m"], "width_m": heads["width_m"], "bend": 0.2}
        parts.append(_strokes(rng, hp.size, n, m_per_px, cfg_h, (x[hp] + jit[:, 0], y[hp] + jit[:, 1], hp), bias, k * (1.0 - lift), 1.0 - k + lift * k, [heads["shade"] * 0.92, heads["shade"] * 1.08]))
    px, py, rad, z, sh = [np.concatenate([p[i] for p in parts]) for i in range(5)]
    height, shade = _raster(n, px, py, rad, z, sh, wrap)
    # Where nothing fell the inside of the stand shows: dark, and the lowest.
    empty = height < -0.5
    height[empty] = -0.5
    shade[empty] = float(tile["shades"][0]) * 0.55
    ss = int(cfg["supersample"])
    down = lambda a: a.reshape(n // ss, ss, n // ss, ss).mean(axis=(1, 3))
    shade_lo = down(shade)
    alpha = down(height)
    if even:
        shade_lo = high_pass(shade_lo, int(cfg["even_cycles"]))
        alpha = high_pass(alpha, int(cfg["even_cycles"]))
    if flatten:
        alpha = flatten_histogram(alpha)
    else:
        alpha = np.clip(alpha, 0.0, 1.0)
    out = np.zeros((n // ss, n // ss, 4))
    out[..., :3] = normalise_mean(np.repeat((shade_lo * 0.5)[..., None], 3, axis=2))
    out[..., 3] = alpha
    return out


def to_bytes(a):
    return (np.clip(a, 0.0, 1.0) * 255.0 + 0.5).astype(np.uint8)


def build(spec=None, out_dir=OUT, looks_path=LOOKS):
    spec = spec or load_spec()
    ribbon, tiles = art_names(looks_path)
    os.makedirs(out_dir, exist_ok=True)
    for name in ribbon:
        write_png(os.path.join(out_dir, "ribbon_%s.png" % name), to_bytes(ribbon_layer(spec["ribbon"], name, spec["ribbon"]["seed"])))
    for name in tiles:
        write_png(os.path.join(out_dir, "canopy_%s.png" % name), to_bytes(canopy_tile(spec["canopy"], name)))
    return ribbon, tiles


# Checks: each reports a list of what is wrong --------------------------------------------------------------------------

def check_mean(name, rgb):
    m = float(np.mean(rgb)) / 255.0
    return [] if abs(m - 0.5) <= MEAN_TOL else ["%s: mean %.3f, the far colour would move" % (name, m)]


def check_flat(name, alpha):
    a = alpha.astype(np.float64) / 255.0
    bad = []
    for c in (0.05, 0.1, 0.25, 0.5, 0.75):
        share = float(np.mean(a > 1.0 - c))
        if abs(share - c) > FLAT_TOL:
            bad.append("%s: %.3f of the texels above %.2f, wanted %.2f" % (name, share, 1.0 - c, c))
    return bad


def check_wrap(name, rgba):
    """The step across the tile's edge against the step between neighbouring columns and rows inside."""
    a = rgba.astype(np.float64)
    bad = []
    for axis in (0, 1):
        inside = np.abs(np.diff(a, axis=axis)).mean()
        first = np.take(a, 0, axis=axis)
        last = np.take(a, a.shape[axis] - 1, axis=axis)
        edge = np.abs(first - last).mean()
        if edge > inside * SEAM_RATIO:
            bad.append("%s: step %.2f across the edge against %.2f inside (axis %d)" % (name, edge, inside, axis))
    return bad


def check_even(name, rgba):
    """Blocks of 2 m across the tile: their spread against the spread of the texels. A tile that shows blotches at this size repeats visibly."""
    a = rgba.astype(np.float64) / 255.0
    n = a.shape[0]
    b = n // 4
    bad = []
    for label, c in (("detail", a[..., 0]), ("height", a[..., 3])):
        blocks = c[: b * 4, : b * 4].reshape(4, b, 4, b).mean(axis=(1, 3))
        ratio = float(blocks.std()) / max(float(c.std()), 1e-9)
        if ratio > EVEN_LIMIT:
            bad.append("%s: 2 m blocks of the %s spread %.3f of the texels', over %.3f" % (name, label, ratio, EVEN_LIMIT))
    return bad


def check_plant_cover(name, alpha, cfg):
    """A low cover shows plants: the texels above 0.9 clump into spots of more than one texel, not a salt of pixels.
    Salt leaves about two thirds alone at that share; a barley ear one texel wide leaves about a quarter."""
    top = alpha.astype(np.float64) / 255.0 > 0.9
    neighbours = np.roll(top, 1, 0) | np.roll(top, -1, 0) | np.roll(top, 1, 1) | np.roll(top, -1, 1)
    alone = float(np.mean(top & ~neighbours)) / max(float(np.mean(top)), 1e-9)
    return [] if alone <= 0.4 else ["%s: %.0f %% of the top texels stand alone" % (name, alone * 100.0)]


def validate(out_dir=OUT, looks_path=LOOKS, spec_path=SPEC):
    spec = load_spec(spec_path)
    ribbon, tiles = art_names(looks_path)
    bad = []
    for name in spec["ribbon"]["layers"]:
        if name not in ribbon:
            bad.append("ribbon %s is in the spec and in no layer list" % name)
    for name in spec["canopy"]["tiles"]:
        if name not in tiles:
            bad.append("tile %s is in the spec and in no layer list" % name)
    for name in ribbon:
        if name not in spec["ribbon"]["layers"]:
            bad.append("ribbon %s has no spec" % name)
            continue
        p = os.path.join(out_dir, "ribbon_%s.png" % name)
        if not os.path.exists(p):
            bad.append("ribbon %s is not built" % name)
            continue
        px = read_png(p)
        if px.shape != (spec["ribbon"]["height"], spec["ribbon"]["width"], 3):
            bad.append("ribbon %s: size %s" % (name, px.shape))
        bad += check_mean(name, px)
    for name in tiles:
        if name not in spec["canopy"]["tiles"]:
            bad.append("tile %s has no spec" % name)
            continue
        p = os.path.join(out_dir, "canopy_%s.png" % name)
        if not os.path.exists(p):
            bad.append("tile %s is not built" % name)
            continue
        px = read_png(p)
        if px.shape != (spec["canopy"]["size"], spec["canopy"]["size"], 4):
            bad.append("tile %s: size %s" % (name, px.shape))
        bad += check_mean(name, px[..., :3]) + check_flat(name, px[..., 3]) + check_wrap(name, px) + check_even(name, px) + check_plant_cover(name, px[..., 3], spec["canopy"])
    return bad


# Contact sheet: per crop, the five stages in the crop's own colours and the tile at four covers ----------------------------

def sheet(path):
    with open(LOOKS, encoding="utf8") as f:
        looks = json.load(f)
    ribbon, _ = art_names()
    rows = []
    crops = sorted(looks["crops"].items(), key=lambda kv: looks["art"]["tuft_sets"].index(kv[1]["tuft_set"]))
    soil = np.array(looks["ground"]["soil_wet"]) ** 2
    for crop, c in crops:
        strip = []
        for stage in range(5):
            cand = [s for s in c["stages"] if s["tuft"] == stage]
            col = np.array(cand[len(cand) // 2]["rgb"] if cand else c["stages"][-1]["rgb"]) ** 2
            px = read_png(os.path.join(OUT, "ribbon_%s_%d.png" % (c["tuft_set"], stage))).astype(np.float64) / 255.0
            strip.append(np.clip(px[..., :3] * col * 2.0, 0.0, 1.0))
            strip.append(np.zeros((px.shape[0], 8, 3)) + 0.2)
        for name, cover in ((c["canopy_tile"], 0.06), (c["canopy_tile"], 0.3), (c["canopy_tile"], 0.85), (c["canopy_tile_late"], 1.0)):
            px = read_png(os.path.join(OUT, "canopy_%s.png" % name)).astype(np.float64) / 255.0
            crop_px = px[:256, :256]
            mask = np.clip((crop_px[..., 3] - (1.0 - cover - 0.18)) / 0.36, 0.0, 1.0)[..., None]
            cand = c["stages"][-5 if cover >= 1.0 else 3]
            col = np.array(cand["rgb"]) ** 2
            strip.append(np.clip(crop_px[..., :3] * col * 2.0, 0.0, 1.0) * mask + soil * (1.0 - mask))
            strip.append(np.zeros((256, 8, 3)) + 0.2)
        rows.append(np.concatenate(strip, axis=1))
        rows.append(np.zeros((8, rows[-1].shape[1], 3)) + 0.2)
    img = np.concatenate(rows, axis=0)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    write_png(path, to_bytes(np.sqrt(img)))
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["build", "validate", "sheet"])
    ap.add_argument("-o", default=os.path.join(REPO, "out", "cropgen", "crop_art.png"))
    a = ap.parse_args()
    import impostor            # the sibling module: it imports this one for the PNG code, so it comes in here
    if a.what == "build":
        r, t = build()
        n = impostor.build()
        print("crop_art: %d ribbon layers, %d canopy tiles, %d impostors in %s" % (len(r), len(t), len(n), OUT))
    elif a.what == "validate":
        bad = validate() + impostor.validate()
        for b in bad:
            print("crop_art: " + b)
        print("crop_art: %s" % ("ok" if not bad else "%d problems" % len(bad)))
        sys.exit(1 if bad else 0)
    else:
        print(sheet(a.o))


if __name__ == "__main__":
    main()
