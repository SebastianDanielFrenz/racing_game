"""Contact sheet of the F5 field shots (docs/fields_plan.md F5): one row per view, one column per tier, labelled.

    python tools/cropgen/contact_sheet.py out/field_shots/f5_1280x720 [-o out/field_shots/f5_1280x720_sheet.png] [--width 640]
    python tools/cropgen/contact_sheet.py out/field_shots/f5_1280x720 --compare seat:billboard,medium [--width 960]

--compare VIEW:TIER,TIER writes <dir>_<view>_compare.png: one view of the named tiers side by side at the given width each.

Reads <dir>/<tier>_<view>.png as game/scripts/field_f5_measure.gd writes them (mode shots). Unlike crop_art.py this needs Pillow:
it reads the engine's PNGs and draws the labels; it is a dev tool and writes nothing the game loads.
"""
import argparse
import os
import sys

try:
    from PIL import Image, ImageDraw
except ImportError:  # pragma: no cover
    sys.exit("contact_sheet.py needs Pillow (pip install pillow)")

TIERS = ["billboard", "medium", "high"]
VIEWS = ["seat", "edge", "low", "drone"]
LABEL_H = 22


def build(directory, out_path, width):
    cells = {}
    for tier in TIERS:
        for view in VIEWS:
            path = os.path.join(directory, "%s_%s.png" % (tier, view))
            if os.path.exists(path):
                cells[(tier, view)] = Image.open(path).convert("RGB")
    if not cells:
        sys.exit("no shots in %s" % directory)
    first = next(iter(cells.values()))
    height = round(first.height * width / first.width)
    sheet = Image.new("RGB", (len(TIERS) * width, len(VIEWS) * (height + LABEL_H)), (24, 24, 24))
    draw = ImageDraw.Draw(sheet)
    for r, view in enumerate(VIEWS):
        for c, tier in enumerate(TIERS):
            x = c * width
            y = r * (height + LABEL_H)
            draw.text((x + 6, y + 4), "%s / %s" % (tier, view), fill=(230, 230, 230))
            img = cells.get((tier, view))
            if img is None:
                draw.text((x + 6, y + LABEL_H + 6), "missing", fill=(230, 80, 80))
                continue
            sheet.paste(img.resize((width, height), Image.LANCZOS), (x, y + LABEL_H))
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    sheet.save(out_path)
    print("contact sheet %s (%d shots)" % (out_path, len(cells)))


def compare(directory, out_path, view, tiers, width):
    imgs = []
    for tier in tiers:
        path = os.path.join(directory, "%s_%s.png" % (tier, view))
        if not os.path.exists(path):
            sys.exit("missing %s" % path)
        imgs.append(Image.open(path).convert("RGB"))
    height = round(imgs[0].height * width / imgs[0].width)
    sheet = Image.new("RGB", (len(tiers) * width, height + LABEL_H), (24, 24, 24))
    draw = ImageDraw.Draw(sheet)
    for c, (tier, img) in enumerate(zip(tiers, imgs)):
        draw.text((c * width + 6, 4), "%s / %s  (%dx%d)" % (tier, view, img.width, img.height), fill=(230, 230, 230))
        sheet.paste(img.resize((width, height), Image.LANCZOS), (c * width, LABEL_H))
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    sheet.save(out_path)
    print("comparison %s" % out_path)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("directory")
    ap.add_argument("-o", "--out")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--compare", help="VIEW:TIER,TIER - one view of these tiers side by side")
    a = ap.parse_args(argv)
    if a.compare:
        view, _, names = a.compare.partition(":")
        compare(a.directory, a.out or "%s_%s_compare.png" % (os.path.normpath(a.directory), view), view, names.split(","), a.width)
        return
    build(a.directory, a.out or os.path.normpath(a.directory) + "_sheet.png", a.width)


if __name__ == "__main__":
    main()
