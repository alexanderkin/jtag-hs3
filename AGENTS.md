# Xilinx JTAG + UART Debugger (jtag-hs3) — Permanent Hardware & PCB Quality Rules

These rules apply to all schematic, layout, and routing work in this repository (`jtag-hs3`).

## 1. Workflow & Stage Gates
- **Schematic Freeze**: Do NOT alter the finalized schematic netlist (`hardware/jtag_hs3.kicad_sch` / `scripts/netlist.json`) unless explicitly requested; PCB modifications must stay 100% synchronized with all 89 components and 59 nets.
- **4-Layer Stackup & Outer Bare-Routing Review Mode**:
  - Standard 4-layer FR4 stackup (`60 mm × 30 mm`, `1.6 mm` JLC04161H-7628): `F.Cu` (Signal) / `In1.Cu` (`GND` solid plane) / `In2.Cu` (`+3V3` solid plane) / `B.Cu` (Signal).
  - Keep outer signal layers (`F.Cu` and `B.Cu`) in **Bare-Routing Review Mode** (NO outer-layer copper pours) until the user approves bare-routing quality and requests tape-out/Gerbers. Inner planes (`In1.Cu` = `GND`, `In2.Cu` = `+3V3`) carry solid filled copper zones so power/ground pins fan out with short direct vias rather than cluttering outer routing channels.
- **Mandatory Post-Edit Verification**: After EVERY modification to `hardware/jtag_hs3.kicad_pcb`, you MUST invoke the `pcb-routing-qc` skill (`.agents/skills/pcb-routing-qc/SKILL.md`) and run `audit_pcb_qc.py --drc` (plus `scripts/verify_all.py`) to verify **0 KiCad 10 DRC violations**, **0 unconnected items**, and **0 geometric/routing defects** before reporting or committing.
- **KiCad 10 SWIG Safety**: Never call `board.GetTracks()` again after `board.Remove()` or `board.Add()` in the same Python process; snapshot track/via lists once up front and apply removals/additions in a single final batch.

## 2. Hard PCB Routing Quality Standards (Zero-Tolerance Gates)
1. **No Duplicate, Overlapping, Redundant, or Dangling Tracks**:
   - `0` exact/near-duplicate track segments.
   - `0` same-net crossing, overlapping, or `0°` hairpin fold-back track pairs.
   - `0` redundant same-layer signal cycles/loops.
   - `0` dangling dead-end stub tracks/arcs (`残线 = 0`).
2. **Via Discipline & Cleanliness (100% Hand-Solder Non-BGA Policy)**:
   - **Minimum Via Size**: Strictly `>= 0.20 / 0.40 mm` (standard `0.30 mm` drill / `0.55–0.60 mm` pad).
   - `0` overlapping or close same-net vias (`>= 0.50 mm` center-to-center).
   - `0` close different-net drills (`>= 0.25 mm` drill-wall-to-drill-wall).
   - **No Dead or Redundant Vias**: `0` single-layer dead-end signal vias (`<= 1` connected copper layer), `0` floating `0`-layer orphan plane vias, and prune unnecessary double-via layer hops / same-island duplicate vias.
   - **No Via-Bridging Same-Layer Pads**: Never drop vias to bridge two pads on the same layer when a clean direct same-layer trace fits.
   - **Zero Via-in-Pad / Edge-Touching Vias on SMD Pads**: This board has **no BGA packages** (100% hand-solder LQFP-64 / TSSOP-14 / SOT-23 / 0603 / THT). Keep `non_bga_inside = 0` and `non_bga_edge = 0` so no via touches or wicks solder from any SMD pad.
3. **100% Pad-Center Termination**:
   - Every track connecting to a pad MUST terminate at the exact pad center (`<= 0.015 mm`), NEVER merely grazing the pad edge.
4. **Track Width Consistency**:
   - Every signal, USB differential, and power net MUST use **one single uniform track width** across the entire net (no fanout-vs-trunk width mismatch).
   - **Zero Width Jumps**: `0` mid-run shared-vertex width changes, `0` near-endpoint (`<= 0.25 mm`) width mismatches, and `0` same-pad same-layer width mismatches.
5. **Strict Routing Angle & Topology Discipline**:
   - **Pure Octilinear Only (`0° / 45° / 90° / 135°`, 横平竖直 + 45°)**: `100%` of all track segments across all layers MUST be `0°`, `45°`, `90°`, or `135°` (`±1.5°`). Arbitrary off-angle lines AND `120°` (`30°/60°`) Y-tees are **strictly forbidden** (`0` allowed).
   - **No Bare Right-Angle (`90°`), Fake-`90°` Micro-Chamfers, or Acute (`< 90°`) Bends**: `0` free-space `90°` L-corners, `0` via `90°` corners, and `0` free-space acute bends (`< 88.5°`). Grow `H-45°-V` corners proportionally (`0.50–1.10 mm` visible `45°` bevels) and keep bends per signal net minimal.
   - **Zero/Minimal Free-Space 3-Way T-Junctions**: With dedicated `In1.Cu` (`GND`) and `In2.Cu` (`+3V3`) planes, route signals strictly pad-to-pad / via-to-via (`0` free-space 90° T-junctions on signal nets). If an unavoidable 3-way 90° junction ever arises, reinforce every inner `90°` corner with a compact solid `45°` triangular gusset (`d ≈ 1.45 × w <= 1.70 × w` at uniform width `w`).
   - **Minimize Bends & Eliminate Short-Range Zigzags**: Keep traces as straight and direct as possible (`0` redundant `180°` collinear splits).
6. **High-Speed USB 2.0 HS Differential-Pair & SI Discipline**:
   - Route `USB_DP / USB_DN` (and `USB_DP_CON / USB_DN_CON`) planar on `F.Cu` (`0` vias) directly over the unbroken `In1.Cu` `GND` reference plane, tightly coupled, with intra-pair skew `<= 0.25 mm` and uniform net width (`0.20 mm`) respecting `USB_Diff_90R` netclass clearance (`>= 0.20 mm` to foreign nets).
   - Keep `In1.Cu` directly underneath the USB 2.0 HS differential pair and `12 MHz` crystal `Y1` 100% unbroken.
7. **3D Mechanical & DRC Compliance**:
   - `100%` of physical components (84 footprints; only mounting holes `MH*` & flat test pads `TP*` exempt) must have valid KiCad 10 `.step` 3D models (`0` missing / `0` broken paths).
   - `0` courtyard overlaps and `>= 0.30 mm` copper-to-board-edge clearance.
   - KiCad 10 DRC (`kicad-cli pcb drc --severity-error`) MUST report **`0` violations** and **`0` unconnected_items**.
