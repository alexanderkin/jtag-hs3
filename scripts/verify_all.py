#!/usr/bin/env python3
"""Comprehensive static & geometric validator for all generated KiCad 10 project files.

Supports both legacy KiCad 8/9 S-expressions (integer net IDs, fp_text reference)
and native KiCad 10 S-expressions (string net names, property "Reference", multi-line blocks).
"""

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


def iter_top_level_blocks(text: str, prefix: str):
    """Yield every balanced S-expression block starting with `prefix` (e.g. '(footprint ')."""
    n = len(text)
    i = 0
    plen = len(prefix)
    while i < n:
        idx = text.find(prefix, i)
        if idx == -1:
            break
        # Ensure it's preceded by whitespace or start-of-file
        if idx > 0 and text[idx - 1] not in " \t\r\n":
            i = idx + plen
            continue
        bal = 0
        in_q = False
        esc = False
        j = idx
        while j < n:
            c = text[j]
            if esc:
                esc = False
            elif c == "\\" and in_q:
                esc = True
            elif c == '"':
                in_q = not in_q
            elif not in_q:
                if c == "(":
                    bal += 1
                elif c == ")":
                    bal -= 1
                    if bal == 0:
                        yield text[idx : j + 1]
                        j += 1
                        break
            j += 1
        i = j


def extract_net_name(blk: str, id_to_name: dict[int, str]) -> str | None:
    """Parse `(net "NAME")`, `(net ID "NAME")`, or `(net ID)` from an S-expression block."""
    m = re.search(r'\(net\s+(?:(\d+)\s+)?"([^"]*)"\)', blk)
    if m:
        return m.group(2)
    m2 = re.search(r'\(net\s+(\d+)\)', blk)
    if m2:
        return id_to_name.get(int(m2.group(1)), "")
    return None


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

    id_to_name: dict[int, str] = {}
    for m in re.finditer(r'^\s*\(net\s+(\d+)\s+"([^"]*)"\)\s*$', pcb_text, re.MULTILINE):
        id_to_name[int(m.group(1))] = m.group(2)

    fp_refs_on_pcb: set[str] = set()
    pads_by_net: dict[str, list[tuple[str, str, float, float, float, float, str, bool]]] = {}

    for blk in iter_top_level_blocks(pcb_text, "(footprint "):
        fl_m = re.search(r'\(layer\s+"([^"]+)"\)', blk)
        at_m = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', blk)
        ref_m = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', blk) or re.search(r'\(fp_text\s+reference\s+"([^"]+)"', blk)
        assert fl_m and at_m and ref_m, f"Malformed footprint block: {blk[:160]}"
        fl = fl_m.group(1)
        ref = ref_m.group(1)
        fp_refs_on_pcb.add(ref)
        fx, fy = float(at_m.group(1)), float(at_m.group(2))
        frot = float(at_m.group(3)) if at_m.group(3) else 0.0
        rad = math.radians(frot)
        c, s_ang = math.cos(rad), math.sin(rad)

        for pblk in iter_top_level_blocks(blk[1:], "(pad "):
            hdr = re.match(r'\(pad\s+"([^"]*)"\s+(smd|thru_hole|np_thru_hole)\s+\w+', pblk)
            if not hdr or hdr.group(2) == "np_thru_hole":
                continue
            pnum, ptype = hdr.group(1), hdr.group(2)
            pat = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', pblk)
            psz = re.search(r'\(size\s+([-\d.]+)\s+([-\d.]+)\)', pblk)
            net_name = extract_net_name(pblk, id_to_name)
            if not pat or not psz or not net_name:
                continue
            lx, ly = float(pat.group(1)), float(pat.group(2))
            rx, ry = lx * c + ly * s_ang, -lx * s_ang + ly * c
            pw, ph = float(psz.group(1)), float(psz.group(2))
            if abs(frot % 180) == 90:
                pw, ph = ph, pw
            pads_by_net.setdefault(net_name, []).append(
                (ref, pnum, fx + rx, fy + ry, pw, ph, fl, ptype == "thru_hole")
            )

    for c in nl["components"]:
        fp_file = HW / "libraries" / "jtag_hs3.pretty" / f"{c['footprint']}.kicad_mod"
        assert fp_file.exists(), f"Missing footprint file: {fp_file}"
        assert c["ref"] in fp_refs_on_pcb, f"Missing component {c['ref']} on PCB"

    # 4. Verify via-to-via clearance across different nets
    vias: list[tuple[float, float, float, str]] = []
    for vblk in iter_top_level_blocks(pcb_text, "(via"):
        if not re.match(r'\(via(?:\s|$)', vblk):
            continue
        vat = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)\)', vblk)
        vsz = re.search(r'\(size\s+([-\d.]+)\)', vblk)
        vnet = extract_net_name(vblk, id_to_name)
        if vat and vsz and vnet is not None:
            vias.append((float(vat.group(1)), float(vat.group(2)), float(vsz.group(1)), vnet))

    min_via_clr = 99.0
    for i in range(len(vias)):
        x1, y1, s1, n1 = vias[i]
        for j in range(i + 1, len(vias)):
            x2, y2, s2, n2 = vias[j]
            if n1 == n2:
                continue
            clr = math.hypot(x1 - x2, y1 - y2) - (s1 + s2) / 2.0
            if clr < 0.15:
                print(f"  TIGHT VIA ({clr:.3f}mm): {n1}@({x1},{y1}) vs {n2}@({x2},{y2})")
            if clr < min_via_clr:
                min_via_clr = clr
    assert min_via_clr >= 0.12, f"Via-to-via clearance violation: {min_via_clr:.3f}mm"
    print(f"OK: All {len(nl['components'])} components synced Sch<->PCB, {len(vias)} vias checked (min via-to-via clearance = {min_via_clr:.3f} mm).")

    # 5. STRICT KiCad-exact connectivity check directly parsed from .kicad_pcb (NO loose circular tolerance!)
    segs_by_net: dict[str, list[tuple[float, float, float, float, str]]] = {}
    for sblk in iter_top_level_blocks(pcb_text, "(segment"):
        if not re.match(r'\(segment(?:\s|$)', sblk):
            continue
        st = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', sblk)
        en = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', sblk)
        ly = re.search(r'\(layer\s+"([^"]+)"\)', sblk)
        sn = extract_net_name(sblk, id_to_name)
        if st and en and ly and sn is not None:
            segs_by_net.setdefault(sn, []).append(
                (float(st.group(1)), float(st.group(2)), float(en.group(1)), float(en.group(2)), ly.group(1))
            )
    for ablk in iter_top_level_blocks(pcb_text, "(arc"):
        if not re.match(r'\(arc(?:\s|$)', ablk):
            continue
        st = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', ablk)
        md = re.search(r'\(mid\s+([-\d.]+)\s+([-\d.]+)\)', ablk)
        en = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', ablk)
        ly = re.search(r'\(layer\s+"([^"]+)"\)', ablk)
        sn = extract_net_name(ablk, id_to_name)
        if st and md and en and ly and sn is not None:
            sx, sy = float(st.group(1)), float(st.group(2))
            mx, my = float(md.group(1)), float(md.group(2))
            ex, ey = float(en.group(1)), float(en.group(2))
            segs_by_net.setdefault(sn, []).append((sx, sy, mx, my, ly.group(1)))
            segs_by_net.setdefault(sn, []).append((mx, my, ex, ey, ly.group(1)))

    vias_by_net: dict[str, list[tuple[float, float]]] = {}
    for vx, vy, _sz, vnet in vias:
        vias_by_net.setdefault(vnet, []).append((vx, vy))

    # Detect solid inner-layer copper plane zones (In1.Cu / In2.Cu) so 4-layer GND / +3V3 planes are recognized
    plane_zone_nets: set[str] = set()
    for zblk in iter_top_level_blocks(pcb_text, "(zone"):
        if not re.match(r'\(zone(?:\s|$)', zblk):
            continue
        zly = re.search(r'\(layer\s+"(In1\.Cu|In2\.Cu)"\)', zblk)
        if not zly:
            continue
        zn_m = re.search(r'\(net_name\s+"([^"]+)"\)', zblk)
        znet = zn_m.group(1) if zn_m else extract_net_name(zblk, id_to_name)
        if znet:
            plane_zone_nets.add(znet)

    def pt_in_rect(px, py, cx, cy, rw, rh) -> bool:
        return abs(px - cx) <= rw / 2.0 + 0.01 and abs(py - cy) <= rh / 2.0 + 0.01

    def seg_hits_rect(x1, y1, x2, y2, cx, cy, rw, rh) -> bool:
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
    for net_name, plist in sorted(pads_by_net.items()):
        if len(plist) < 2:
            continue
        slist = segs_by_net.get(net_name, [])
        vlist = vias_by_net.get(net_name, [])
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
        plane_node = vo + len(vlist)
        for i, (ref, pnum, px, py, pw, ph, pl, is_tht) in enumerate(plist):
            if net_name in plane_zone_nets and is_tht:
                union(i, plane_node)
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
                if min(
                    pt_seg_d(x1, y1, a1, b1, a2, b2),
                    pt_seg_d(x2, y2, a1, b1, a2, b2),
                    pt_seg_d(a1, b1, x1, y1, x2, y2),
                    pt_seg_d(a2, b2, x1, y1, x2, y2),
                ) <= 0.002:
                    union(so + j1, so + j2)
        for k, (vx, vy) in enumerate(vlist):
            if net_name in plane_zone_nets:
                union(vo + k, plane_node)
            for j, (x1, y1, x2, y2, sl) in enumerate(slist):
                if pt_seg_d(vx, vy, x1, y1, x2, y2) <= 0.005:
                    union(vo + k, so + j)

        clusters: dict[int, list[str]] = {}
        for i, (ref, pnum, *_rest) in enumerate(plist):
            clusters.setdefault(find(i), []).append(f"{ref}.{pnum}")
        for k, (vx, vy) in enumerate(vlist):
            clusters.setdefault(find(vo + k), []).append(f"VIA({vx},{vy})")
        if len(clusters) > 1:
            unrouted_nets += 1
            print(f"STRICT UNROUTED NET {net_name}: {len(clusters)} clusters -> {list(clusters.values())[:6]}")
    assert unrouted_nets == 0, f"STRICT KiCad connectivity FAILED on {unrouted_nets} nets!"
    print(f"OK: STRICT KiCad-exact copper connectivity PASSED (0 ratlines across all {len(pads_by_net)} nets, incl. all vias)!")


if __name__ == "__main__":
    main()
