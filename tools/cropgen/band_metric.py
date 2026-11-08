"""The handover band metric of the field tiers (docs/fields_plan.md 2.6, F5): how much the swap from tufts to billboard clumps shows
while the camera moves, inside the band against the strips beside it.

    python tools/cropgen/band_metric.py <walk.json> [plane_m [base_walk.json]]      # prints one JSON object

game/scripts/field_f5_measure.gd (mode band) walks the camera slowly into a field and writes, next to <walk.json>, as 8-bit
luminance at full resolution (a screen-fixed dither is a pixel pattern), frames x height x width bytes:
  frames_file  the walk's frames
  swaps_file   from the second frame on, the same camera rendered once more with the band read from the last frame's eye (the
               global field_band_eye): it differs from the frame only where a crop part swapped in that step
  bare_file    the first frame with every crop part hidden
walk.json holds the camera: size, vertical fov, basis (columns x, y, z of the Godot camera, world), height over the ground, the step
between frames along the horizontal forward, the band, the strip width.

The surface the camera sees is the stand's top, not the ground: from a seat a ray that grazes a 0.8 m crop at 15 m meets the ground
past 30 m. So every pixel below the horizon is put on a level plane at a height z, binned by the distance the band reads for that
point (camera to the point's ground position, with the camera's height: field_crop.gdshaderinc), and the previous frame is warped
onto the current one through the same plane (the camera only moves forward): what moves with the scene cancels, what changes on it
stays. z is fitted per walk (unless given): the height in 0 .. 1.2 m that leaves the least change over the pixels whose ground point
lies in the near strip, which holds tufts only and is the same in every band mode.
Per 1 m bin, over the walk:
  t      mean |L_k - warp(L_k-1)| over the bin's pixels: what changes on the screen from one frame to the next beyond the motion,
         the swaps among it, and a screen-fixed pattern crawling over the moving plants
  s      mean |L_k - swapped_k|: the step's swaps alone. Per plant they spread over the band, a hard switch puts them in one bin
  grain  mean |L - box3x3(L)|: the picture's fine texture (reported: tufts are grainy and the clumps smooth, so the grain falls over
         the band)
  cover  share of the bin's pixels that the crop changes (the first frame against the bare one)
  base   mean |swapped_k - warp(L_k-1)| of the base walk (the per-plant walk of the same field and path; a walk is its own base
         when none is given): the change the motion alone leaves, no swap and no screen pattern, since both renders read the band
         from the same eye. The stand's own texture and the plane's parallax residual differ between the band's distances and the
         strips' and between fields, by more than a hard switch adds, so every score is taken against it bin by bin.
Over three-bin means, r = t / base per bin, and against the strips' bins (strip_m beside the band on both sides):
  temporal  the band's peak r over the strips' mean r: the frame-to-frame change inside the band against the same change outside
            it, each against what the motion alone makes there
  swap      the band's peak s over the strips' mean t (reported: how much of the change one place owes to swaps)
far_gap_m (walk.json, default 0): the far strip starts this far beyond the band. A band close to the camera needs it: a clump
standing in the band is tall against the eye (1 m over a 1.6 m eye covers the ground out to 2.7 times its distance), so the
ground bins just beyond the band show the band's own swaps; the harness sets it for a band that ends within 20 m.
Bins with fewer than MIN_PIXELS pixels are left out. The plane is the base walk's, so the bins match. Numpy and the standard
library only.
"""
import json
import math
import os
import sys

import numpy as np

MIN_PIXELS = 400
PLANE_HEIGHTS = [0.1 * i for i in range(13)]
CALIBRATION_EVERY = 5


def high_pass(img):
    """|L - its 3 x 3 box mean|, the picture's grain (edges are left at 0)."""
    out = np.zeros_like(img)
    c = np.cumsum(np.cumsum(np.pad(img, ((1, 0), (1, 0))), axis=0), axis=1)
    box = (c[3:, 3:] - c[:-3, 3:] - c[3:, :-3] + c[:-3, :-3]) / 9.0
    out[1:-1, 1:-1] = np.abs(img[1:-1, 1:-1] - box)
    return out


def rays(meta):
    w, h = meta["width"], meta["height"]
    tan_v = math.tan(math.radians(meta["fov_v_deg"]) * 0.5)
    tan_h = tan_v * w / h
    xs = (np.arange(w) + 0.5) / w * 2.0 - 1.0
    ys = 1.0 - (np.arange(h) + 0.5) / h * 2.0
    nx, ny = np.meshgrid(xs * tan_h, ys * tan_v)
    basis = np.array(meta["basis"], dtype=np.float64).T  # columns x, y, z
    local = np.stack([nx, ny, -np.ones_like(nx)], axis=-1)
    return local @ basis.T, basis, tan_h, tan_v


class Warp:
    """Bins and the previous frame's sample point of every used pixel (the middle 60 % of the columns), for a plane z m over the
    ground."""

    def __init__(self, meta, z):
        w, h = meta["width"], meta["height"]
        d, basis, tan_h, tan_v = rays(meta)
        cam_h = meta["height_m"]
        below = d[..., 1] < -1e-4
        t = np.where(below, (cam_h - z) / np.maximum(-d[..., 1], 1e-9), 0.0)
        p = d * t[..., None]                     # the plane point from the eye
        horiz = np.hypot(p[..., 0], p[..., 2])
        dist = np.sqrt(horiz * horiz + cam_h * cam_h)
        self.nbins = int(math.ceil(meta["max_m"]))
        bins = np.where(below & (dist < meta["max_m"]), dist.astype(np.int64), -1)
        cols = np.zeros((h, w), dtype=bool)
        cols[:, w // 5: w * 4 // 5] = True
        q = p + meta["step_m"] * np.array(meta["forward"], dtype=np.float64)
        loc = q @ basis
        with np.errstate(divide="ignore", invalid="ignore"):
            sx = ((loc[..., 0] / -loc[..., 2]) / tan_h + 1.0) * 0.5 * w - 0.5
            sy = (1.0 - (loc[..., 1] / -loc[..., 2]) / tan_v) * 0.5 * h - 0.5
        ok = below & cols & (bins >= 0) & (loc[..., 2] < 0.0) & (sx >= 0) & (sx <= w - 1.001) & (sy >= 0) & (sy <= h - 1.001)
        self.idx = np.nonzero(ok)
        self.b = bins[self.idx]
        self.x0 = np.floor(sx[self.idx]).astype(np.int64)
        self.y0 = np.floor(sy[self.idx]).astype(np.int64)
        self.fx = (sx[self.idx] - self.x0).astype(np.float32)
        self.fy = (sy[self.idx] - self.y0).astype(np.float32)
        self.count = np.bincount(self.b, minlength=self.nbins).astype(np.float64)

    def change(self, cur, prev):
        x0, y0, fx, fy = self.x0, self.y0, self.fx, self.fy
        warped = (prev[y0, x0] * (1 - fx) * (1 - fy) + prev[y0, x0 + 1] * fx * (1 - fy)
                  + prev[y0 + 1, x0] * (1 - fx) * fy + prev[y0 + 1, x0 + 1] * fx * fy)
        return np.bincount(self.b, weights=np.abs(cur[self.idx] - warped), minlength=self.nbins)

    def binned(self, img):
        return np.bincount(self.b, weights=img[self.idx], minlength=self.nbins)


def load(meta_path):
    with open(meta_path, encoding="utf-8") as f:
        meta = json.load(f)
    base = os.path.dirname(meta_path)
    w, h, n = meta["width"], meta["height"], meta["frames"]
    frames = np.fromfile(os.path.join(base, meta["frames_file"]), dtype=np.uint8).reshape(n, h, w).astype(np.float32) / 255.0
    swaps = np.fromfile(os.path.join(base, meta["swaps_file"]), dtype=np.uint8).reshape(n - 1, h, w).astype(np.float32) / 255.0
    bare = np.fromfile(os.path.join(base, meta["bare_file"]), dtype=np.uint8).reshape(h, w).astype(np.float32) / 255.0
    return meta, frames, swaps, bare


def fit_plane(meta, frames):
    """The plane height that leaves the least change over one fixed set of pixels: those whose ground point lies in the near strip
    (tufts only). The set must not follow z, or a high plane would win by moving the far, smooth crop into it."""
    start, strip = meta["band"][0], meta["strip_m"]
    ground = Warp(meta, 0.0)
    near = (ground.b >= max(start - strip, 0.0)) & (ground.b + 1 <= start)
    pick = np.zeros((meta["height"], meta["width"]), dtype=bool)
    pick[ground.idx[0][near], ground.idx[1][near]] = True
    best = (float("inf"), 0.0)
    for z in PLANE_HEIGHTS:
        wp = Warp(meta, z)
        sel = pick[wp.idx]
        if sel.sum() < MIN_PIXELS:
            continue
        x0, y0, fx, fy = wp.x0[sel], wp.y0[sel], wp.fx[sel], wp.fy[sel]
        rows, cols = wp.idx[0][sel], wp.idx[1][sel]
        total = 0.0
        used = 0
        for k in range(1, len(frames), CALIBRATION_EVERY):
            prev = frames[k - 1]
            warped = (prev[y0, x0] * (1 - fx) * (1 - fy) + prev[y0, x0 + 1] * fx * (1 - fy)
                      + prev[y0 + 1, x0] * (1 - fx) * fy + prev[y0 + 1, x0 + 1] * fx * fy)
            total += float(np.abs(frames[k][rows, cols] - warped).mean())
            used += 1
        r = total / max(used, 1)
        if r < best[0]:
            best = (r, z)
    return best[1]


def motion_change(meta_path, z):
    """Per-bin mean of the base walk's motion-only change and the pixel counts."""
    meta, frames, swaps, _ = load(meta_path)
    wp = Warp(meta, z)
    total = np.zeros(wp.nbins)
    for k in range(1, len(frames)):
        total += wp.change(swaps[k - 1], frames[k - 1])
    return total / np.maximum(wp.count, 1.0) / max(len(frames) - 1, 1)


def smooth3(v):
    out = v.copy()
    out[1:-1] = (v[:-2] + v[1:-1] + v[2:]) / 3.0
    return out


def analyse(meta_path, z=None, base_path=None):
    meta, frames, swaps, bare = load(meta_path)
    if z is None:
        z = fit_plane(*load(base_path)[:2]) if base_path else fit_plane(meta, frames)
    wp = Warp(meta, z)
    n, nb = len(frames), wp.nbins
    t_sum = np.zeros(nb)
    s_sum = np.zeros(nb)
    e_sum = np.zeros(nb)
    for k in range(n):
        e_sum += wp.binned(high_pass(frames[k]))
        if k > 0:
            t_sum += wp.change(frames[k], frames[k - 1])
            s_sum += wp.binned(np.abs(frames[k] - swaps[k - 1]))
    count = wp.count
    tv = t_sum / np.maximum(count, 1.0) / max(n - 1, 1)
    sv = s_sum / np.maximum(count, 1.0) / max(n - 1, 1)
    ev = e_sum / np.maximum(count, 1.0) / n
    cover = wp.binned((np.abs(frames[0] - bare) > 0.02).astype(np.float32)) / np.maximum(count, 1.0)
    base = motion_change(base_path or meta_path, z)

    start, end, strip = meta["band"][0], meta["band"][1], meta["strip_m"]
    gap = meta.get("far_gap_m", 0.0)
    used = count >= MIN_PIXELS
    centres = np.arange(nb) + 0.5
    in_band = used & (centres >= start) & (centres <= end)
    in_strip = used & (((centres >= start - strip) & (centres < start)) | ((centres > end + gap) & (centres <= end + gap + strip)))

    def peak(v):
        band_idx = np.nonzero(in_band)[0]
        best = 0.0
        for i in band_idx:
            lo, hi = max(i - 1, band_idx[0]), min(i + 1, band_idx[-1])
            best = max(best, float(v[lo:hi + 1].mean()))
        return best

    out = float(tv[in_strip].mean()) if in_strip.any() else float("nan")
    sp = peak(sv)
    r = smooth3(tv) / np.maximum(smooth3(base), 1e-9)
    band_r = float(r[in_band].max()) if in_band.any() else float("nan")
    strip_r = float(r[in_strip].mean()) if in_strip.any() else float("nan")
    span = in_band | in_strip
    return {
        "plane_m": round(z, 2),
        "temporal": band_r / max(strip_r, 1e-9), "swap": sp / max(out, 1e-9), "band_r": band_r, "strips_r": strip_r,
        "swap_peak": sp, "strips_t": out,
        "cover_min": float(cover[span].min()) if span.any() else 0.0,
        "band_bins": int(in_band.sum()), "strip_bins": int(in_strip.sum()),
        "profile": [[round(float(centres[i]), 1), int(count[i]), round(float(tv[i]), 5), round(float(sv[i]), 5), round(float(ev[i]), 5),
                     round(float(cover[i]), 3), round(float(base[i]), 5)] for i in range(nb) if used[i]],
    }


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) not in (1, 2, 3):
        sys.exit(__doc__)
    print(json.dumps(analyse(argv[0], float(argv[1]) if len(argv) >= 2 else None, argv[2] if len(argv) == 3 else None)))


if __name__ == "__main__":
    main()
