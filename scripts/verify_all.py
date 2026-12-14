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


if __name__ == "__main__":
    main()
