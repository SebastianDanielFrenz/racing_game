"""Contact sheet of the F5 field shots (docs/fields_plan.md F5): one row per view, one column per tier, labelled.

    python tools/cropgen/contact_sheet.py out/field_shots/f5_1280x720 [-o out/field_shots/f5_1280x720_sheet.png] [--width 640]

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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("directory")
    ap.add_argument("-o", "--out")
    ap.add_argument("--width", type=int, default=640)
    a = ap.parse_args(argv)
    build(a.directory, a.out or os.path.normpath(a.directory) + "_sheet.png", a.width)


if __name__ == "__main__":
    main()
