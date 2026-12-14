#!/usr/bin/env python3
"""Render high-resolution KiCad-style PNG previews of hardware/jtag_hs3.kicad_pcb
(Combined, F.Cu Top, and B.Cu Bottom) for visual engineering inspection.
"""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
PCB = ROOT / "hardware" / "jtag_hs3.kicad_pcb"
OUT_DIR = ROOT / "hardware" / "preview"

SCALE = 32  # pixels per mm -> 60x30mm = 1920x960 px
MARGIN = 40


def px(x: float) -> int:
    return int(round(x * SCALE)) + MARGIN


def py(y: float) -> int:
    return int(round(y * SCALE)) + MARGIN


def parse_pcb(text: str):
    edges = []
    for m in re.finditer(r'\(gr_line\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\).*?\(layer\s+"Edge\.Cuts"\)', text):
        edges.append(tuple(map(float, m.groups())))

    segs = []
    for m in re.finditer(r'\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+\(width\s+([-\d.]+)\)\s+\(layer\s+"([^"]+)"\)\s+\(net\s+(\d+)\)', text):
        segs.append((float(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4)), float(m.group(5)), m.group(6), int(m.group(7))))

    vias = []
    for m in re.finditer(r'\(via\s+\(at\s+([-\d.]+)\s+([-\d.]+)\)\s+\(size\s+([-\d.]+)\)\s+\(drill\s+([-\d.]+)\)', text):
        vias.append(tuple(map(float, m.groups())))

    # Footprints & pads
    fps = []
    fp_blocks = text.split('\n  (footprint "')[1:]
    for blk in fp_blocks:
        layer_m = re.search(r'\(layer\s+"([^"]+)"\)', blk)
        at_m = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', blk)
        ref_m = re.search(r'\(fp_text\s+reference\s+"([^"]+)"', blk)
        if not (layer_m and at_m):
            continue
        fl = layer_m.group(1)
        fx, fy = float(at_m.group(1)), float(at_m.group(2))
        frot = float(at_m.group(3)) if at_m.group(3) else 0.0
        ref = ref_m.group(1) if ref_m else ""
        rad = math.radians(frot)
        c, s = math.cos(rad), math.sin(rad)

        pads = []
        for pm in re.finditer(r'\(pad\s+"([^"]*)"\s+(smd|thru_hole|np_thru_hole)\s+\w+\s+\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+[-\d.]+)?\)\s+\(size\s+([-\d.]+)\s+([-\d.]+)\)', blk):
            lx, ly = float(pm.group(3)), float(pm.group(4))
            rx, ry = lx * c + ly * s, -lx * s + ly * c
            pw, ph = float(pm.group(5)), float(pm.group(6))
            if abs(frot % 180) == 90:
                pw, ph = ph, pw
            pads.append((fx + rx, fy + ry, pw, ph, pm.group(2)))
        fps.append((ref, fl, fx, fy, pads))
    return edges, segs, vias, fps


def render(mode: str, edges, segs, vias, fps, out_dir: Path = OUT_DIR) -> Path:
    w_mm = max(max(e[0], e[2]) for e in edges)
    h_mm = max(max(e[1], e[3]) for e in edges)
    img = Image.new("RGB", (int(w_mm * SCALE) + 2 * MARGIN, int(h_mm * SCALE) + 2 * MARGIN), (20, 22, 26))
    dr = ImageDraw.Draw(img)

    # Board outline
    for x1, y1, x2, y2 in edges:
        dr.line((px(x1), py(y1), px(x2), py(y2)), fill=(235, 210, 60), width=3)

    # Draw B.Cu traces first (blue), then F.Cu traces (red)
    for target_layer, color in [("B.Cu", (55, 130, 235)), ("F.Cu", (225, 65, 65))]:
        if mode == "F" and target_layer != "F.Cu":
            continue
        if mode == "B" and target_layer != "B.Cu":
            continue
        for x1, y1, x2, y2, w, lyr, _ in segs:
            if lyr != target_layer:
                continue
            pw = max(2, int(round(w * SCALE)))
            dr.line((px(x1), py(y1), px(x2), py(y2)), fill=color, width=pw)
            r = pw // 2
            dr.ellipse((px(x1) - r, py(y1) - r, px(x1) + r, py(y1) + r), fill=color)
            dr.ellipse((px(x2) - r, py(y2) - r, px(x2) + r, py(y2) + r), fill=color)

    # Pads
    for ref, fl, fx, fy, pads in fps:
        if mode == "F" and fl != "F.Cu" and not any(p[4] == "thru_hole" for p in pads):
            continue
        if mode == "B" and fl != "B.Cu" and not any(p[4] == "thru_hole" for p in pads):
            continue
        for x, y, pw, ph, ptype in pads:
            col = (230, 195, 70) if ptype == "thru_hole" else ((240, 130, 90) if fl == "F.Cu" else (110, 175, 245))
            dr.rectangle((px(x - pw / 2), py(y - ph / 2), px(x + pw / 2), py(y + ph / 2)), fill=col, outline=(30, 30, 30))
            if ptype == "thru_hole":
                hr = max(3, int(0.35 * SCALE))
                dr.ellipse((px(x) - hr, py(y) - hr, px(x) + hr, py(y) + hr), fill=(20, 22, 26))
        if (mode == "ALL" and fl == "F.Cu") or (mode == "F" and fl == "F.Cu") or (mode == "B" and fl == "B.Cu"):
            dr.text((px(fx) - 10, py(fy) - 6), ref, fill=(245, 245, 245))

    # Vias
    for vx, vy, sz, drill in vias:
        vr = max(3, int(round((sz / 2) * SCALE)))
        dr_r = max(2, int(round((drill / 2) * SCALE)))
        dr.ellipse((px(vx) - vr, py(vy) - vr, px(vx) + vr, py(vy) + vr), fill=(200, 205, 215))
        dr.ellipse((px(vx) - dr_r, py(vy) - dr_r, px(vx) + dr_r, py(vy) + dr_r), fill=(25, 28, 32))

    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"pcb_preview_{mode}.png"
    img.save(out)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="Render PCB PNG previews.")
    parser.add_argument("--out", default=str(OUT_DIR), help="Output directory")
    args = parser.parse_args()
    out_dir = Path(args.out)
    text = PCB.read_text(encoding="utf-8")
    parsed = parse_pcb(text)
    for m in ("ALL", "F", "B"):
        p = render(m, *parsed, out_dir=out_dir)
        print(f"Rendered: {p}")


if __name__ == "__main__":
    main()
