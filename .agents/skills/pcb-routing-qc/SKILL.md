---
name: pcb-routing-qc
description: >-
  Run comprehensive KiCad 10 PCB routing, geometry, angle, track-width, via,
  pad-center, 3D STEP, and DRC quality checks for hardware/jtag_hs3.kicad_pcb.
  Use this skill after EVERY PCB routing, placement, or cleanup modification
  before reporting results or committing to Git.
---

# PCB Routing & Geometry Quality Control (QC)

This skill enforces all hardware routing standards defined in [AGENTS.md](../../../AGENTS.md) on `hardware/jtag_hs3.kicad_pcb`.

## Mandatory QC Procedure

After making any modification to the PCB, run the unified audit script with KiCad 10's bundled Python and `--drc`:

```powershell
& 'D:\Program Files\KiCad\10.0\bin\python.exe' 'C:\Users\lt\Desktop\jtag-hs3\.agents\skills\pcb-routing-qc\scripts\audit_pcb_qc.py' --drc
```

*(Run with `BypassSandbox: true` because KiCad 10 binaries reside in `D:\Program Files\KiCad\10.0\bin\`.)*

Also run the repository netlist & syntax cross-check:

```powershell
python scripts/verify_all.py
```

## Checked Quality Gates (All Must Be `0` Violations)

1. **KiCad 10 DRC (`--drc`)**: `0` error-severity violations and `0` unconnected items (`kicad-cli pcb drc --severity-error`).
2. **Via Size, Spacing, Cleanliness & Non-BGA Policy**:
   - `0` vias smaller than `0.20 / 0.40 mm` (`drill >= 0.20 mm`, `pad >= 0.40 mm`).
   - `0` overlapping/close same-net vias (`< 0.50 mm`), `0` diff-net close drills (`< 0.25 mm` drill wall).
   - `0` dead single-layer vias (`<= 1` connected copper layer), `0` floating `0`-layer orphan vias.
   - `0` SMD pad-touching vias (`non_bga_inside = 0`, `non_bga_edge = 0`) across all non-BGA hand-solder footprints.
3. **Duplicates, Overlaps & Dangling Stubs**: `0` exact/near-duplicate tracks, `0` genuine same-net crossings/overlaps/`0°` fold-backs, `0` redundant same-layer signal cycles, `0` dangling dead-end stubs (`残线 = 0`).
4. **Pad-Center Termination**: `100%` of connected pads terminate within `<= 0.015 mm` of pad center (`0` off-center edge-grazing tracks).
5. **Track Width Continuity**: `0` mid-run shared-vertex width jumps, `0` near-endpoint (`<= 0.25 mm`) mismatches, `0` same-pad mismatches; every net uses a single uniform track width (only `GND` / `+3V3` may hold multi-island tiers if strictly separate).
6. **Angle & Topology Discipline**:
   - `0` non-octilinear straight segments (`100%` of straight `PCB_TRACK` segments MUST be `0° / 45° / 90° / 135°` — `120°` Y-tees and off-angle lines are strictly forbidden; smooth tangent-continuous `PCB_ARC` curves are permitted for length matching).
   - `0` bare free-space `90°` right-angle bends (`88.5°..91.5°`).
   - `0` free-space acute bends (`< 88.5°`).
   - `0` un-gusseted free-space 3+-way acute or `90°` junctions (every unavoidable free-space T / 45°-Y `90°` inner corner MUST carry a compact solid `45°`/octilinear triangular gusset with `d <= 1.70 × w` at uniform width `w`).
7. **3D Model Integrity**: `0` broken/missing `.step` file paths; all 84 physical footprints (excluding `MH*` mounting holes & `TP*` test pads) covered.

## Additional Engineering Audit Reports (`[8]`–`[11]`)

`audit_pcb_qc.py` also automatically reports four engineering metrics on every run:
- **`[8]` True Net Connectivity**: Exact union-find completion rate across all `>=2`-pin nets (`USB_HS`, `JTAG`, `UART`, `POWER`, `OTHER`), verifying `100.0%` bare-routing physical connectivity.
- **`[9]` Hand-Solder SMD Via Clearance Audit**: Verifies `0` via-in-pad and `0` SMD edge-touching vias.
- **`[10]` High-Speed USB 2.0 HS Diff-Pair Skew & JTAG Length Audit**: Intra-pair skew (`<= 0.25 mm`) for `USB_DP/USB_DN` and `USB_DP_CON/USB_DN_CON` (plus total USB path skew), and JTAG/XTAL trace length summary.
- **`[11]` Routing Aesthetics & Coupling**: H/V vs 45° ratio, median bends per signal net, and USB differential pair coupling percentage.

## Remediation Guidelines

- **Any non-zero gate blocks commit**: Diagnose and fix the root cause (never suppress rules or accept partial fixes), then re-run `audit_pcb_qc.py --drc` until exit code is **`0` (`ALL PCB QC GATES PASSED`)**.
- **4-Layer Outer Bare-Routing Review Mode**: Keep outer layers (`F.Cu`, `B.Cu`) free of copper pours until bare-routing quality is approved; inner layers carry solid filled `In1.Cu` (`GND`) and `In2.Cu` (`+3V3`) planes so outer layers remain clean signal routing.
- **For multi-branch pad convergence / unavoidable T-junctions**: Avoid free-space 3-way splits when daisy-chaining or via-branching fits. When unavoidable, route strictly orthogonal (`0°/90°`) and add compact solid `45°` triangular gussets (`d ≈ 1.45 × w`, uniform width `w`) across the inner `90°` corners.
