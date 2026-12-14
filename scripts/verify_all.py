#!/usr/bin/env python3
"""Comprehensive static & geometric validator for all generated KiCad 10 project files."""

from __future__ import annotations

import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HW = ROOT / "hardware"


def check_sexp_balance(path: Path) -> None:
    s = path.read_text(encoding="utf-8")
    bal = 0
    in_q = False
    esc = False
    for c in s:
        if esc:
            esc = False
            continue
        if c == "\\" and in_q:
            esc = True
            continue
        if c == '"':
            in_q = not in_q
            continue
        if not in_q:
            if c == "(":
                bal += 1
            elif c == ")":
                bal -= 1
                assert bal >= 0, f"Negative paren balance in {path}"
    assert not in_q, f"Unterminated string in {path}"
    assert bal == 0, f"Unbalanced parens ({bal}) in {path}"


def main() -> None:
    # 1. JSON check on .kicad_pro
    pro = json.loads((HW / "jtag_hs3.kicad_pro").read_text(encoding="utf-8"))
    assert pro["meta"]["filename"] == "jtag_hs3.kicad_pro"

    # 2. S-expression balance on all KiCad files
    sexp_files = [
        HW / "sym-lib-table",
        HW / "fp-lib-table",
        HW / "libraries" / "jtag_hs3.kicad_sym",
        HW / "jtag_hs3.kicad_sch",
        HW / "jtag_hs3.kicad_pcb",
        *sorted((HW / "libraries" / "jtag_hs3.pretty").glob("*.kicad_mod")),
    ]
    for p in sexp_files:
        check_sexp_balance(p)
    print(f"OK: {len(sexp_files)} KiCad S-expression files + .kicad_pro JSON are syntactically balanced.")

    # 3. Verify every footprint referenced in schematic exists in local .pretty AND appears on PCB
    nl = json.loads((ROOT / "scripts" / "netlist.json").read_text(encoding="utf-8"))
    pcb_text = (HW / "jtag_hs3.kicad_pcb").read_text(encoding="utf-8")
    # Guard against (justify ...) accidentally placed inside (font ...) & duplicate UUIDs!
    assert not re.search(r'\(font\s+[^)]*\(thickness\s+[^)]+\)\s+\(justify', pcb_text), "Invalid (justify) inside (font)!"
    all_uuids = re.findall(r'\(uuid\s+"([^"]+)"\)', pcb_text)
    assert len(all_uuids) == len(set(all_uuids)), f"Duplicate UUIDs found in PCB ({len(all_uuids) - len(set(all_uuids))})!"
    for c in nl["components"]:
        fp_file = HW / "libraries" / "jtag_hs3.pretty" / f"{c['footprint']}.kicad_mod"
        assert fp_file.exists(), f"Missing footprint file: {fp_file}"
        assert f'(fp_text reference "{c["ref"]}"' in pcb_text, f"Missing component {c['ref']} on PCB"

    # 4. Verify via-to-via clearance across different nets
    net_names = {int(m.group(1)): m.group(2) for m in re.finditer(r'\(net\s+(\d+)\s+"([^"]*)"\)', pcb_text)}
    vias = []
    for m in re.finditer(r'\(via\s+\(at\s+([-\d.]+)\s+([-\d.]+)\)\s+\(size\s+([-\d.]+)\).*\(net\s+(\d+)\)', pcb_text):
        vias.append((float(m.group(1)), float(m.group(2)), float(m.group(3)), int(m.group(4))))
    min_via_clr = 99.0
    for i in range(len(vias)):
        x1, y1, s1, n1 = vias[i]
        for j in range(i + 1, len(vias)):
            x2, y2, s2, n2 = vias[j]
            if n1 == n2:
                continue
            clr = math.hypot(x1 - x2, y1 - y2) - (s1 + s2) / 2.0
            if clr < 0.15:
                print(f"  TIGHT VIA ({clr:.3f}mm): {net_names[n1]}@({x1},{y1}) vs {net_names[n2]}@({x2},{y2})")
            if clr < min_via_clr:
                min_via_clr = clr
    assert min_via_clr >= 0.12, f"Via-to-via clearance violation: {min_via_clr:.3f}mm"
    print(f"OK: All {len(nl['components'])} components synced Sch<->PCB, {len(vias)} vias checked (min via-to-via clearance = {min_via_clr:.3f} mm).")

    # 5. STRICT KiCad-exact connectivity check directly parsed from .kicad_pcb (NO loose circular tolerance!)
    #    - Segment connects to pad ONLY if an endpoint (or segment) intersects the EXACT pad rectangle on the same layer
    #    - Segment connects to segment ONLY if they share an endpoint within 0.01mm on the same layer (or intersect)
    #    - Via connects to segment ONLY if via center is within 0.02mm of segment
    segs_by_net: dict[int, list[tuple[float, float, float, float, str]]] = {}
    for m in re.finditer(
        r'\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+\(width\s+[-\d.]+\)\s+\(layer\s+"([^"]+)"\)\s+\(net\s+(\d+)\)',
        pcb_text,
    ):
        nid = int(m.group(6))
        segs_by_net.setdefault(nid, []).append((float(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4)), m.group(5)))

    vias_by_net: dict[int, list[tuple[float, float]]] = {}
    for vx, vy, sz, nid in vias:
        vias_by_net.setdefault(nid, []).append((vx, vy))

    pads_by_net: dict[int, list[tuple[str, str, float, float, float, float, str, bool]]] = {}
    for blk in pcb_text.split('\n  (footprint "')[1:]:
        fl = re.search(r'\(layer\s+"([^"]+)"\)', blk).group(1)
        at_m = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', blk)
        ref = re.search(r'\(fp_text\s+reference\s+"([^"]+)"', blk).group(1)
        fx, fy = float(at_m.group(1)), float(at_m.group(2))
        frot = float(at_m.group(3)) if at_m.group(3) else 0.0
        rad = math.radians(frot)
        c, s_ang = math.cos(rad), math.sin(rad)
        for pm in re.finditer(
            r'\(pad\s+"([^"]*)"\s+(smd|thru_hole)\s+\w+\s+\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+[-\d.]+)?\)\s+\(size\s+([-\d.]+)\s+([-\d.]+)\).*?\(net\s+(\d+)\s+"([^"]*)"\)',
            blk,
        ):
            lx, ly = float(pm.group(3)), float(pm.group(4))
            rx, ry = lx * c + ly * s_ang, -lx * s_ang + ly * c
            pw, ph = float(pm.group(5)), float(pm.group(6))
            if abs(frot % 180) == 90:
                pw, ph = ph, pw
            nid = int(pm.group(7))
            pads_by_net.setdefault(nid, []).append((ref, pm.group(1), fx + rx, fy + ry, pw, ph, fl, pm.group(2) == "thru_hole"))

    def pt_in_rect(px, py, cx, cy, rw, rh) -> bool:
        return abs(px - cx) <= rw / 2.0 + 0.01 and abs(py - cy) <= rh / 2.0 + 0.01

    def seg_hits_rect(x1, y1, x2, y2, cx, cy, rw, rh) -> bool:
        # Sample segment tightly
        steps = max(2, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / 0.05)))
        for k in range(steps + 1):
            t = k / steps
            if pt_in_rect(x1 + t * (x2 - x1), y1 + t * (y2 - y1), cx, cy, rw, rh):
                return True
        return False

    def pt_seg_d(px, py, x1, y1, x2, y2) -> float:
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        if l2 < 1e-9:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    unrouted_nets = 0
    for nid, plist in sorted(pads_by_net.items()):
        if len(plist) < 2:
            continue
        slist = segs_by_net.get(nid, [])
        vlist = vias_by_net.get(nid, [])
        par: dict[int, int] = {}

        def find(a: int) -> int:
            while par.get(a, a) != a:
                par[a] = par.get(par[a], par[a])
                a = par[a]
            return a

        def union(a: int, b: int) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                par[ra] = rb

        so = len(plist)
        vo = so + len(slist)
        for i, (ref, pnum, px, py, pw, ph, pl, is_tht) in enumerate(plist):
            for j, (x1, y1, x2, y2, sl) in enumerate(slist):
                if (is_tht or pl == sl) and seg_hits_rect(x1, y1, x2, y2, px, py, pw, ph):
                    union(i, so + j)
            for k, (vx, vy) in enumerate(vlist):
                if pt_in_rect(vx, vy, px, py, pw, ph):
                    union(i, vo + k)
        for j1 in range(len(slist)):
            x1, y1, x2, y2, l1 = slist[j1]
            for j2 in range(j1 + 1, len(slist)):
                a1, b1, a2, b2, l2 = slist[j2]
                if l1 != l2:
                    continue
                if min(pt_seg_d(x1, y1, a1, b1, a2, b2), pt_seg_d(x2, y2, a1, b1, a2, b2), pt_seg_d(a1, b1, x1, y1, x2, y2), pt_seg_d(a2, b2, x1, y1, x2, y2)) <= 0.002:
                    union(so + j1, so + j2)
        for k, (vx, vy) in enumerate(vlist):
            for j, (x1, y1, x2, y2, sl) in enumerate(slist):
                if pt_seg_d(vx, vy, x1, y1, x2, y2) <= 0.005:
                    union(vo + k, so + j)

        clusters: dict[int, list[str]] = {}
        for i, (ref, pnum, *_rest) in enumerate(plist):
            clusters.setdefault(find(i), []).append(f"{ref}.{pnum}")
        # ALSO check that EVERY via of this net is connected to the SAME single copper cluster (no floating stitch vias!)
        for k, (vx, vy) in enumerate(vlist):
            clusters.setdefault(find(vo + k), []).append(f"VIA({vx},{vy})")
        if len(clusters) > 1:
            unrouted_nets += 1
            print(f"STRICT UNROUTED NET {net_names[nid]}: {len(clusters)} clusters -> {list(clusters.values())[:6]}")
    assert unrouted_nets == 0, f"STRICT KiCad connectivity FAILED on {unrouted_nets} nets!"
    print(f"OK: STRICT KiCad-exact copper connectivity PASSED (0 ratlines across all {len(pads_by_net)} nets, incl. all vias)!")


if __name__ == "__main__":
    main()
