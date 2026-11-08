"""Impostor atlas of the crop billboards (docs/fields_plan.md 2.1-2.3, piece F5a).

    python tools/cropgen/crop_art.py build       # also writes the impostors (this module's build)
    python tools/cropgen/crop_art.py validate    # also checks them (this module's validate)

Beyond the 3D tufts the game draws camera-facing quads, one per 2 x 2 m cell of crop. A quad samples an impostor: a picture of
that cell's tufts seen from the side, baked from the SAME ribbon art and the SAME blade mesh as the tufts (data/world/crop_art.json
"tuft_mesh", the farm's ribbon_arrays), so the swap from tufts to billboards is hard to notice.

One impostor per (look, tuft stage) for every look in crop_looks.json "crops" (sorted by name = look id 1..n) and every tuft stage the
look uses. It shows 16 tufts on a jittered 4 x 4 grid (the quarter density of the near tufts; width and height as the quarter
material draws them) in 8 azimuths x 2 elevations, orthographic, 64 x 32 texels each, so one layer is 512 x 64 RGBA8:
RGB = ribbon.rgb * shade (linear detail like the ribbons, NOT re-normalised: the shade of the foot and tip is part of the look; the
runtime does colour * rgb * 2 as the tuft shader does), A = coverage. Lighting is a constant up normal, so there is no normal map.
Texels with no coverage carry the colour of the nearest covered texels, so bilinear filtering and mips do not darken the edges.

The sidecar impostors.json lists look, stage, ribbon layer, h_ref_m (the crop height the tufts were baked at; the runtime scales a
quad by height / h_ref_m), the quad's width_m x height_m and foot_offset_m (how far the quad's bottom edge sits BELOW the ground line
of the cell centre: the front of the cell at the high elevation is lower on the picture than the centre), and the mean coverage per
view.

Same bytes on every run (seeded from the spec, no clock). Numpy and the standard library only.
"""
import json
import math
import os
import sys
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import crop_art as ca  # noqa: E402

SIDECAR = "impostors.json"
SIDECAR_FORMAT = "rg.crop_impostors/1"
COVER_MIN = 0.02         # mean alpha of a view: a view that is empty or solid shows nothing of a stand
COVER_MIN_LOW = 0.005    # ... for a crop under LOW_M: a 3 cm seedling cannot fill 2 % of a frame that also holds the 1.15 m of the cell's footprint at 35 degrees
LOW_M = 0.1
COVER_MAX = 0.98
COVER_TOL = 0.004        # the sidecar's coverage against the file's alpha: one 8 bit step per texel is 0.002
SUBSTEPS = 16            # points along each blade edge that the frame is measured on


# Blade mesh ----------------------------------------------------------------------------------------------------------

def tuft_mesh(cfg):
    """The normalised tuft of crop_art.json "tuft_mesh" (width 1 m at the base, height 1): arrays over the vertices
    across (n, 2) x/z of the vertex before the tuft's width, f (n) the height share, uv (n, 2), lean (n, 2) x/z of the offset in
    units of the crop height, blade (n); tri (m, 3) the triangles. Row r side s of blade b is vertex base + 2 r + s."""
    blades = int(cfg["blades"])
    taper = cfg["taper"]
    along = cfg["along"]
    rows = len(along)
    across, f, uv, lean, blade, tri = [], [], [], [], [], []
    for b in range(blades):
        yaw = 2.0 * math.pi * (b + cfg["yaw_twist"] * (1 if b == 1 else 0)) / blades
        ax, az = math.cos(yaw), math.sin(yaw)       # across the blade
        lx, lz = -az, ax                            # the way it leans
        amount = cfg["lean_base"] + cfg["lean_step"] * b
        base = len(f)
        for r in range(rows):
            for s in range(2):
                side = 0.5 if s else -0.5
                across.append((ax * side * taper[r], az * side * taper[r]))
                f.append(along[r])
                uv.append((float(s), 1.0 - along[r]))
                l = amount * along[r] * along[r]
                lean.append((lx * l, lz * l))
                blade.append(b)
            if r > 0:
                p = base + (r - 1) * 2
                tri += [(p, p + 2, p + 1), (p + 1, p + 2, p + 3)]
    return {"across": np.array(across), "f": np.array(f), "uv": np.array(uv), "lean": np.array(lean),
            "blade": np.array(blade), "tri": np.array(tri, dtype=np.int64)}


def tuft_vertices(mesh, height, width, sink):
    """The vertices of one tuft standing at the origin, facing yaw 0: (n, 3) x, y, z. The shader's vertex stage: across * width,
    the lean in units of the height, y = f * (height + sink) - sink (the foot starts under the ground)."""
    n = mesh["f"].shape[0]
    p = np.zeros((n, 3))
    p[:, 0] = mesh["across"][:, 0] * width + mesh["lean"][:, 0] * height
    p[:, 2] = mesh["across"][:, 1] * width + mesh["lean"][:, 1] * height
    p[:, 1] = mesh["f"] * (height + sink) - sink
    return p


def shade_at(cfg, f):
    """The tuft shader's mix(tuft_look.x, tuft_look.y, f)."""
    return cfg["shade_foot"] + (cfg["shade_tip"] - cfg["shade_foot"]) * f


# What is baked -----------------------------------------------------------------------------------------------------------

def entries(looks_path=ca.LOOKS):
    """One dict per impostor: look, look_id, stage, layer, h_ref_m, tuft_width. h_ref_m is the mean height_m of the look's stage keys
    that use this tuft stage; a key with height 0 is bare ground (no plant), so it does not pull the mean down. A stage no key uses
    has no impostor, and neither has one whose keys are all bare."""
    with open(looks_path, encoding="utf8") as f:
        looks = json.load(f)
    out = []
    for look_id, name in enumerate(sorted(looks["crops"]), 1):
        crop = looks["crops"][name]
        by_stage = {}
        for key in crop["stages"]:
            by_stage.setdefault(int(key["tuft"]), []).append(float(key["height_m"]))
        for stage in sorted(by_stage):
            heights = [h for h in by_stage[stage] if h > 0.0]
            if not heights:
                continue
            out.append({"look": name, "look_id": look_id, "stage": stage, "layer": "%s_%d" % (crop["tuft_set"], stage),
                        "h_ref_m": round(sum(heights) / len(heights), 6), "tuft_width": float(crop["tuft_width"])})
    return out


def impostor_name(look, stage):
    return "impostor_%s_%d.png" % (look, stage)


def layout(cfg, entry):
    """The 16 tufts: x, z, yaw, height factor. Jittered 4 x 4 grid, jitter 0.1..0.9 of each sub-cell, random yaw; the stream is
    seeded by the spec's seed, the look and the stage, so a look's layout does not move when another look is added."""
    rng = np.random.default_rng([int(cfg["seed"]), zlib.crc32(entry["look"].encode("utf8")), int(entry["stage"])])
    n = int(cfg["tufts_per_side"])
    sub = float(cfg["cell_m"]) / n
    lo, hi = cfg["jitter"]
    jit = rng.uniform(lo, hi, (n * n, 2))
    yaw = rng.uniform(0.0, 2.0 * math.pi, n * n)
    vary = rng.uniform(0.0, 1.0, n * n)
    gx, gz = np.meshgrid(np.arange(n), np.arange(n))
    x = -0.5 * float(cfg["cell_m"]) + (gx.ravel() + jit[:, 0]) * sub
    z = -0.5 * float(cfg["cell_m"]) + (gz.ravel() + jit[:, 1]) * sub
    return x, z, yaw, 1.0 + float(cfg["height_vary"]) * (vary - 0.5)


def cell_geometry(spec, entry):
    """All the tufts of the cell in world x, y, z (y up, ground at 0): vertices (T * n, 3), the per-vertex u, v, f and the triangles."""
    cfg = spec["impostor"]
    mesh = tuft_mesh(spec["tuft_mesh"])
    x, z, yaw, hvar = layout(cfg, entry)
    width = float(cfg["tuft_width_m"]) * entry["tuft_width"] * float(cfg["density_width"])
    n = mesh["f"].shape[0]
    verts, tris = [], []
    for i in range(x.shape[0]):
        p = tuft_vertices(mesh, entry["h_ref_m"] * hvar[i], width, float(cfg["sink_m"]))
        c, s = math.cos(yaw[i]), math.sin(yaw[i])
        q = np.empty_like(p)
        q[:, 0] = c * p[:, 0] + s * p[:, 2] + x[i]
        q[:, 1] = p[:, 1]
        q[:, 2] = -s * p[:, 0] + c * p[:, 2] + z[i]
        verts.append(q)
        tris.append(mesh["tri"] + i * n)
    return np.concatenate(verts), np.tile(mesh["uv"], (x.shape[0], 1)), np.tile(mesh["f"], x.shape[0]), np.concatenate(tris)


# Views ---------------------------------------------------------------------------------------------------------------------

def view_basis(az_deg, el_deg):
    """Orthographic camera: the unit vectors screen right, screen up and towards the camera, in x, y, z with y up. The camera stands
    on the horizontal side (sin az, cos az) of the cell, az from +z towards +x, el above the horizon."""
    a = math.radians(az_deg)
    e = math.radians(el_deg)
    right = np.array([math.cos(a), 0.0, -math.sin(a)])
    up = np.array([-math.sin(e) * math.sin(a), math.cos(e), -math.sin(e) * math.cos(a)])
    toward = np.array([math.cos(e) * math.sin(a), math.sin(e), math.cos(e) * math.cos(a)])
    return right, up, toward


def views(cfg):
    """(azimuth, elevation) of tile (column, row): row 0 is the first elevation."""
    step = 360.0 / int(cfg["azimuths"])
    return [(col * step, el) for el in cfg["elevations_deg"] for col in range(int(cfg["azimuths"]))]


def measure_frame(spec, entry, verts, tris):
    """The frame of one impostor, the same for its 16 views: width from the widest silhouette at any azimuth, from the lowest to the
    highest visible point of any view for the height (parts under the ground are hidden by the lid, so they do not count), a texel of
    margin around. Returns width_m, height_m, y_bottom, y_top (screen y of the bottom and top edge, 0 = the ground at the cell centre)."""
    cfg = spec["impostor"]
    tw, th = cfg["tile"]
    sink = float(cfg["sink_m"])
    # Points along the edges of every blade quad, rows r to r + 1 on each side, not only the vertices: the foot is under the ground.
    mesh = tuft_mesh(spec["tuft_mesh"])
    n = mesh["f"].shape[0]
    pts = []
    for t in range(verts.shape[0] // n):
        v = verts[t * n:(t + 1) * n]
        for b in range(int(spec["tuft_mesh"]["blades"])):
            rows = len(spec["tuft_mesh"]["along"])
            for r in range(rows - 1):
                for s in range(2):
                    i0 = b * rows * 2 + 2 * r + s
                    a, c = v[i0], v[i0 + 2]
                    for k in range(SUBSTEPS + 1):
                        pts.append(a + (c - a) * (k / SUBSTEPS))
    pts = np.array(pts)
    pts = pts[pts[:, 1] >= 0.0]
    xmax = 0.0
    ylo = 1e9
    yhi = -1e9
    for az, el in views(cfg):
        right, up, _ = view_basis(az, el)
        xmax = max(xmax, float(np.abs(pts @ right).max()))
        sy = pts @ up
        ylo = min(ylo, float(sy.min()))
        yhi = max(yhi, float(sy.max()))
    width = round(2.0 * xmax * tw / (tw - 2.0), 6)
    height = round((yhi - ylo) * th / (th - 2.0), 6)
    pad = 0.5 * (height - (yhi - ylo))
    return width, height, round(ylo - pad, 6), round(ylo - pad + height, 6)


def rasterise(px, attr, size):
    """Triangles of screen pixel coordinates px (n, 3, 2) with per-vertex attributes attr (n, 3, k) onto a size (w, h) grid, pixel
    centres at +0.5. Returns the winner of every covered pixel (the one nearest the camera: the LAST attribute is the depth towards
    the camera, larger is nearer): (flat pixel index, interpolated attributes). No triangle is culled and nothing is smoothed here."""
    w, h = size
    n = px.shape[0]
    a, b, c = px[:, 0], px[:, 1], px[:, 2]
    den = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    ok = np.abs(den) > 1e-12
    lo = np.minimum(np.minimum(a, b), c)
    hi = np.maximum(np.maximum(a, b), c)
    x0 = np.clip(np.ceil(lo[:, 0] - 0.5 - 1e-9), 0, w - 1).astype(np.int64)
    x1 = np.clip(np.floor(hi[:, 0] - 0.5 + 1e-9), 0, w - 1).astype(np.int64)
    y0 = np.clip(np.ceil(lo[:, 1] - 0.5 - 1e-9), 0, h - 1).astype(np.int64)
    y1 = np.clip(np.floor(hi[:, 1] - 0.5 + 1e-9), 0, h - 1).astype(np.int64)
    bw = np.maximum(x1 - x0 + 1, 0)
    bh = np.maximum(y1 - y0 + 1, 0)
    count = np.where(ok & (hi[:, 0] >= 0) & (hi[:, 1] >= 0) & (lo[:, 0] <= w) & (lo[:, 1] <= h), bw * bh, 0)
    total = int(count.sum())
    k = attr.shape[2]
    if total == 0:
        return np.zeros(0, dtype=np.int64), np.zeros((0, k))
    tri = np.repeat(np.arange(n), count)
    local = np.arange(total) - np.repeat(np.cumsum(count) - count, count)
    ix = x0[tri] + local % bw[tri]
    iy = y0[tri] + local // bw[tri]
    qx = ix + 0.5 - a[tri, 0]
    qy = iy + 0.5 - a[tri, 1]
    ex, ey = b[tri, 0] - a[tri, 0], b[tri, 1] - a[tri, 1]
    fx, fy = c[tri, 0] - a[tri, 0], c[tri, 1] - a[tri, 1]
    w1 = (qx * fy - qy * fx) / den[tri]
    w2 = (ex * qy - ey * qx) / den[tri]
    w0 = 1.0 - w1 - w2
    inside = (w0 >= -1e-9) & (w1 >= -1e-9) & (w2 >= -1e-9)
    tri, ix, iy, w0, w1, w2 = tri[inside], ix[inside], iy[inside], w0[inside], w1[inside], w2[inside]
    val = w0[:, None] * attr[tri, 0] + w1[:, None] * attr[tri, 1] + w2[:, None] * attr[tri, 2]
    return iy * w + ix, val


def nearest(pix, val):
    """The nearest fragment of each pixel (ties by triangle order, so it is the same on every run)."""
    if pix.shape[0] == 0:
        return pix, val
    order = np.lexsort((-val[:, -1], pix))
    pix = pix[order]
    first = np.concatenate([[True], pix[1:] != pix[:-1]])
    return pix[first], val[order][first]


def sample_ribbon(ribbon, u, v):
    """Bilinear, clamped at the edges, UV.y 0 at the tip = row 0."""
    h, w, _ = ribbon.shape
    x = np.clip(u * w - 0.5, 0.0, w - 1.0)
    y = np.clip(v * h - 0.5, 0.0, h - 1.0)
    x0 = np.minimum(np.floor(x).astype(np.int64), w - 2)
    y0 = np.minimum(np.floor(y).astype(np.int64), h - 2)
    fx = (x - x0)[:, None]
    fy = (y - y0)[:, None]
    return (ribbon[y0, x0] * (1 - fx) * (1 - fy) + ribbon[y0, x0 + 1] * fx * (1 - fy)
            + ribbon[y0 + 1, x0] * (1 - fx) * fy + ribbon[y0 + 1, x0 + 1] * fx * fy)


def dilate(rgb, alpha, texels):
    """Texels with no coverage take the mean colour of their covered 8-neighbours, `texels` rounds, so the colour reaches that far
    out of every edge; what is still empty then takes the mean colour of the covered texels (a view with nothing in it: 0.5)."""
    h, w, _ = rgb.shape
    have = alpha > 0.0
    out = rgb.copy()
    for _ in range(texels):
        s = np.zeros_like(out)
        n = np.zeros((h, w))
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy == 0 and dx == 0:
                    continue
                ys = slice(max(dy, 0), h + min(dy, 0))
                yd = slice(max(-dy, 0), h + min(-dy, 0))
                xs = slice(max(dx, 0), w + min(dx, 0))
                xd = slice(max(-dx, 0), w + min(-dx, 0))
                s[yd, xd] += np.where(have[ys, xs, None], out[ys, xs], 0.0)
                n[yd, xd] += have[ys, xs]
        grow = ~have & (n > 0)
        out[grow] = s[grow] / n[grow, None]
        have = have | grow
    mean = out[alpha > 0.0].mean(axis=0) if np.any(alpha > 0.0) else np.full(3, 0.5)
    out[~have] = mean
    return out


def render_view(spec, ribbon, verts, uv, f, tris, frame, az, el):
    """One tile: (th, tw, 4) float, RGB the shaded ribbon, A the coverage, and the mean coverage."""
    cfg = spec["impostor"]
    tw, th = cfg["tile"]
    ss = int(cfg["supersample"])
    width, height, y_bottom, y_top = frame
    right, up, toward = view_basis(az, el)
    sx = verts @ right
    sy = verts @ up
    px = np.stack([(sx + 0.5 * width) / width * tw * ss, (y_top - sy) / height * th * ss], axis=1)
    attr = np.concatenate([uv, f[:, None], verts[:, 1:2], (verts @ toward)[:, None]], axis=1)   # u, v, f, world y, depth
    pix, val = rasterise(px[tris], attr[tris], (tw * ss, th * ss))
    keep = val[:, 3] >= 0.0                    # under the ground the lid hides the blade
    pix, val = nearest(pix[keep], val[keep])
    rgb = sample_ribbon(ribbon, val[:, 0], val[:, 1]) * shade_at(cfg, val[:, 2])[:, None]
    cover = np.zeros(tw * ss * th * ss)
    cover[pix] = 1.0
    colour = np.zeros((tw * ss * th * ss, 3))
    colour[pix] = rgb
    cover = cover.reshape(th, ss, tw, ss).sum(axis=(1, 3))
    colour = colour.reshape(th, ss, tw, ss, 3).sum(axis=(1, 3))
    out = np.zeros((th, tw, 4))
    seen = cover > 0
    out[seen, :3] = colour[seen] / cover[seen, None]
    out[..., 3] = cover / float(ss * ss)
    out[..., :3] = dilate(np.clip(out[..., :3], 0.0, 1.0), out[..., 3], int(cfg["dilate_texels"]))
    return out


def bake(spec, entry, ribbon):
    """One impostor: the (th * rows, tw * columns, 4) float atlas and its sidecar entry."""
    cfg = spec["impostor"]
    tw, th = cfg["tile"]
    verts, uv, f, tris = cell_geometry(spec, entry)
    width, height, y_bottom, y_top = measure_frame(spec, entry, verts, tris)
    frame = (width, height, y_bottom, y_top)
    cols = int(cfg["azimuths"])
    rows = len(cfg["elevations_deg"])
    atlas = np.zeros((th * rows, tw * cols, 4))
    cover = [[0.0] * cols for _ in range(rows)]
    for i, (az, el) in enumerate(views(cfg)):
        r, c = divmod(i, cols)
        tile = render_view(spec, ribbon, verts, uv, f, tris, frame, az, el)
        atlas[r * th:(r + 1) * th, c * tw:(c + 1) * tw] = tile
        cover[r][c] = round(float(tile[..., 3].mean()), 4)
    info = {"look": entry["look"], "look_id": entry["look_id"], "stage": entry["stage"], "layer": entry["layer"],
            "file": impostor_name(entry["look"], entry["stage"]), "h_ref_m": entry["h_ref_m"],
            "width_m": width, "height_m": height, "foot_offset_m": round(-y_bottom, 6), "coverage": cover}
    return atlas, info


def sidecar_body(spec, infos):
    cfg = spec["impostor"]
    return {"format": SIDECAR_FORMAT, "tile": list(cfg["tile"]), "azimuths": int(cfg["azimuths"]),
            "elevations_deg": list(cfg["elevations_deg"]), "cell_m": float(cfg["cell_m"]),
            "atlas": [int(cfg["tile"][0]) * int(cfg["azimuths"]), int(cfg["tile"][1]) * len(cfg["elevations_deg"])],
            "impostors": infos}


def build(spec=None, out_dir=ca.OUT, looks_path=ca.LOOKS, ribbon_dir=None, only=None):
    """Writes impostor_<look>_<stage>.png and impostors.json. The ribbons are read from ribbon_dir (default out_dir: build those
    first). `only` is a list of (look, stage) for a test; the sidecar then lists only those. Returns the sidecar entries."""
    spec = spec or ca.load_spec()
    ribbon_dir = ribbon_dir or out_dir
    os.makedirs(out_dir, exist_ok=True)
    cache = {}
    infos = []
    for entry in entries(looks_path):
        if only is not None and (entry["look"], entry["stage"]) not in only:
            continue
        if entry["layer"] not in cache:
            cache[entry["layer"]] = ca.read_png(os.path.join(ribbon_dir, "ribbon_%s.png" % entry["layer"])).astype(np.float64) / 255.0
        atlas, info = bake(spec, entry, cache[entry["layer"]])
        ca.write_png(os.path.join(out_dir, info["file"]), ca.to_bytes(atlas))
        infos.append(info)
    with open(os.path.join(out_dir, SIDECAR), "w", encoding="utf8", newline="\n") as f:
        json.dump(sidecar_body(spec, infos), f, indent=1)
        f.write("\n")
    return infos


# Checks: each reports a list of what is wrong ------------------------------------------------------------------------------

def check_view_coverage(name, cover, h_ref_m=1.0):
    low = COVER_MIN_LOW if h_ref_m < LOW_M else COVER_MIN
    return ["%s: view %d has mean coverage %.3f, outside (%.3f, %.2f)" % (name, i, c, low, COVER_MAX)
            for i, c in enumerate(np.asarray(cover).ravel()) if not (low < c < COVER_MAX)]


def check_edges(name, px):
    """No texel without coverage is black: the colour of the edge reaches into it, so filtering does not darken the silhouette."""
    empty = px[..., 3] == 0
    black = empty & (px[..., :3].sum(axis=2) == 0)
    return [] if not black.any() else ["%s: %d empty texels are black (no dilation)" % (name, int(black.sum()))]


def validate(out_dir=ca.OUT, looks_path=ca.LOOKS, spec_path=ca.SPEC):
    spec = ca.load_spec(spec_path)
    cfg = spec["impostor"]
    tw, th = cfg["tile"]
    shape = (th * len(cfg["elevations_deg"]), tw * int(cfg["azimuths"]), 4)
    bad = []
    path = os.path.join(out_dir, SIDECAR)
    if not os.path.exists(path):
        return ["impostors are not built (no %s)" % SIDECAR]
    with open(path, encoding="utf8") as f:
        side = json.load(f)
    if side.get("format") != SIDECAR_FORMAT:
        bad.append("%s: format %s" % (SIDECAR, side.get("format")))
    if side.get("tile") != list(cfg["tile"]) or side.get("azimuths") != int(cfg["azimuths"]) or side.get("elevations_deg") != list(cfg["elevations_deg"]):
        bad.append("%s: the view grid is not the spec's" % SIDECAR)
    listed = {(e["look"], e["stage"]): e for e in side.get("impostors", [])}
    want = entries(looks_path)
    for e in want:
        key = (e["look"], e["stage"])
        name = impostor_name(*key)
        if key not in listed:
            bad.append("%s is not in %s" % (name, SIDECAR))
            continue
        s = listed[key]
        if s["layer"] != e["layer"] or s["look_id"] != e["look_id"] or abs(s["h_ref_m"] - e["h_ref_m"]) > 1e-6:
            bad.append("%s: sidecar layer/id/h_ref_m differ from crop_looks.json (build again)" % name)
        if s["width_m"] <= 0 or s["height_m"] <= 0:
            bad.append("%s: quad %s x %s" % (name, s["width_m"], s["height_m"]))
        p = os.path.join(out_dir, name)
        if not os.path.exists(p):
            bad.append("%s is not built" % name)
            continue
        px = ca.read_png(p)
        if px.shape != shape:
            bad.append("%s: size %s, wanted %s" % (name, px.shape, shape))
            continue
        bad += check_edges(name, px)
        mean = px[..., 3].astype(np.float64).reshape(len(cfg["elevations_deg"]), th, int(cfg["azimuths"]), tw).mean(axis=(1, 3)) / 255.0
        bad += check_view_coverage(name, mean, e["h_ref_m"])
        if np.abs(mean - np.array(s["coverage"])).max() > COVER_TOL:
            bad.append("%s: the sidecar's coverage differs from the file's alpha" % name)
    for k in listed:
        if k not in {(e["look"], e["stage"]) for e in want}:
            bad.append("%s is listed in %s but crop_looks.json has no such stage" % (impostor_name(*k), SIDECAR))
    for n in sorted(os.listdir(out_dir)):
        if n.startswith("impostor_") and n.endswith(".png") and n not in {impostor_name(*k) for k in listed}:
            bad.append("%s is in no sidecar entry" % n)
    return bad
