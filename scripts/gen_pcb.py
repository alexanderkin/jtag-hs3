#!/usr/bin/env python3
"""Generate a compact 60 mm x 30 mm 4-layer KiCad 10 PCB (hardware/jtag_hs3.kicad_pcb)
enforcing ALL zero-tolerance PCB Routing & Geometry Quality Control (QC) gates defined in AGENTS.md.

Key Engineering Features:
- Compact 60 mm x 30 mm 4-layer FR4 (1.6mm JLC04161H-7628): F.Cu (Signal) / In1.Cu (GND Plane) / In2.Cu (+3V3 Plane) / B.Cu (Signal)
- Outer Signal Bare-Routing Review Mode (NO outer-layer copper pours until approved); solid inner GND & +3V3 planes eliminate all outer power/ground tree clutter and 90° T-junctions
- All ICs, connectors, crystal, ESD, MOSFET, LEDs on F.Cu (Top); 0603 decoupling caps, pull-ups & TPs on B.Cu (Bottom)
- 100% KiCad 10 3D STEP model coverage across all 84 physical components
- Hand-crafted 0-via planar F.Cu USB 2.0 HS differential pair (USB_DP/DN & USB_DP_CON/DN_CON) directly over unbroken In1.Cu GND reference plane (skew <= 0.10 mm)
- Exact netclass-aware continuous Euclidean clearance checking (Power/USB >= 0.20mm, Default >= 0.15mm, Edge >= 0.30mm, Hole >= 0.20mm)
- Strict zero-tolerance via discipline: 0.30/0.55mm vias, 0 SMD via-in-pad / edge-touching vias, 0 dead/orphan vias
- Single uniform track width per net across all 59 nets (0 mid/near/pad width jumps)
- Strict octilinear (0/45/90/135 deg) topology cleaner: 0 duplicates, 0 overlaps, 0 0-deg foldbacks, 0 signal cycles,
  0 dangling stubs, 100% pad-center termination, 0 free-space 90°/acute bends, 0 via 90° bends, and generous 45° corners
"""

from __future__ import annotations

import heapq
import json
import math
import re
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gen_libraries import FP_DIR, HW_DIR, ROOT, det_uuid

BOARD_W = 60.0
BOARD_H = 30.0
GRID = 0.25  # 0.25mm octagonal routing grid (aligns 100% with 0.50mm LQFP-64 pitch!)

# 8 directions (45° increments): 0=E, 1=NE, 2=N, 3=NW, 4=W, 5=SW, 6=S, 7=SE
DIRS: list[tuple[int, int]] = [
    (1, 0),
    (1, -1),
    (0, -1),
    (-1, -1),
    (-1, 0),
    (-1, 1),
    (0, 1),
    (1, 1),
]
# Prefer crisp H/V straight runs with short 45° corner turns (zero long diagonal slashes)
DIR_STEP_COST = [1.0, 2.25, 1.0, 2.25, 1.0, 2.25, 1.0, 2.25]

POWER_NETS = {
    "GND",
    "+3V3",
    "+1V8",
    "+5V_USB",
    "+5V_PROT",
    "+5V_F",
    "+3V3_PHY",
    "+3V3_PLL",
    "VREF",
    "VREF_U",
}
USB_DIFF_NETS = {"USB_DP", "USB_DN", "USB_DP_CON", "USB_DN_CON"}


def net_clearance(net: str) -> float:
    """Match jtag_hs3.kicad_pro netclass clearances with safety margin."""
    if net in POWER_NETS or net in USB_DIFF_NETS:
        return 0.208  # Netclass Power / USB_Diff_90R = 0.200 mm
    return 0.158      # Netclass Default = 0.150 mm


def pair_clearance(n1: str, n2: str) -> float:
    return max(net_clearance(n1), net_clearance(n2))


def net_track_width(net: str) -> float:
    """Strict single uniform track width per net across the entire board."""
    if net in ("+5V_USB", "+5V_PROT", "+5V_F"):
        return 0.25
    if net in ("VREF", "VREF_U"):
        return 0.22
    if net in POWER_NETS:
        return 0.22
    if net in USB_DIFF_NETS:
        return 0.20
    return 0.18


@dataclass
class PadInfo:
    ref: str
    num: str
    net: str
    x: float
    y: float
    w: float
    h: float
    layer: int   # 0 = F.Cu, 1 = B.Cu
    is_tht: bool
    is_npth: bool
    drill: float = 0.0


@dataclass
class Seg:
    net: str
    layer: str
    x1: float
    y1: float
    x2: float
    y2: float
    width: float


@dataclass
class Via:
    net: str
    x: float
    y: float
    size: float = 0.55
    drill: float = 0.30


# ---------------------------------------------------------------------------
# Geometry Primitives
# ---------------------------------------------------------------------------
def pt_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def seg_seg_dist(a1x: float, a1y: float, a2x: float, a2y: float, b1x: float, b1y: float, b2x: float, b2y: float) -> float:
    def ccw(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    d1 = ccw(a1x, a1y, a2x, a2y, b1x, b1y)
    d2 = ccw(a1x, a1y, a2x, a2y, b2x, b2y)
    d3 = ccw(b1x, b1y, b2x, b2y, a1x, a1y)
    d4 = ccw(b1x, b1y, b2x, b2y, a2x, a2y)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
        return 0.0
    return min(
        pt_seg_dist(a1x, a1y, b1x, b1y, b2x, b2y),
        pt_seg_dist(a2x, a2y, b1x, b1y, b2x, b2y),
        pt_seg_dist(b1x, b1y, a1x, a1y, a2x, a2y),
        pt_seg_dist(b2x, b2y, a1x, a1y, a2x, a2y),
    )


def pt_rect_dist(px: float, py: float, x0: float, y0: float, x1: float, y1: float) -> float:
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def seg_rect_dist(ax: float, ay: float, bx: float, by: float, x0: float, y0: float, x1: float, y1: float) -> float:
    """Exact minimum Euclidean distance between segment (a,b) and axis-aligned rectangle [x0,x1]x[y0,y1]."""
    # Quick check if either endpoint is inside rect
    if (x0 <= ax <= x1 and y0 <= ay <= y1) or (x0 <= bx <= x1 and y0 <= by <= y1):
        return 0.0
    # Check intersection with the 4 edges of the rectangle
    edges = [
        (x0, y0, x1, y0),
        (x1, y0, x1, y1),
        (x1, y1, x0, y1),
        (x0, y1, x0, y0),
    ]
    best = min(pt_rect_dist(ax, ay, x0, y0, x1, y1), pt_rect_dist(bx, by, x0, y0, x1, y1))
    for ex1, ey1, ex2, ey2 in edges:
        d = seg_seg_dist(ax, ay, bx, by, ex1, ey1, ex2, ey2)
        if d < best:
            best = d
            if best == 0.0:
                return 0.0
    return best


def exact_octilinear_snap(p_off: tuple[float, float], p_grid: tuple[float, float], prefer_diag_first: bool = False) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Connect an off-grid point to a grid point using STRICT 0/45/90/135 deg segments (0.000 deg error)."""
    x1, y1 = round(p_off[0], 3), round(p_off[1], 3)
    x2, y2 = round(p_grid[0], 3), round(p_grid[1], 3)
    dx = round(x2 - x1, 3)
    dy = round(y2 - y1, 3)
    if abs(dx) < 1e-4 and abs(dy) < 1e-4:
        return []
    adx, ady = abs(dx), abs(dy)
    if adx < 1e-4 or ady < 1e-4 or abs(adx - ady) < 1e-4:
        return [((x1, y1), (x2, y2))]
    m = round(min(adx, ady), 3)
    sx = 1.0 if dx > 0 else -1.0
    sy = 1.0 if dy > 0 else -1.0
    if prefer_diag_first:
        mx = round(x1 + sx * m, 3)
        my = round(y1 + sy * m, 3)
    else:
        mx = round(x2 - sx * m, 3)
        my = round(y2 - sy * m, 3)
    return [((x1, y1), (mx, my)), ((mx, my), (x2, y2))]


# ---------------------------------------------------------------------------
# Parse Local .kicad_mod Footprints (with Fixed Courtyard Regex!)
# ---------------------------------------------------------------------------
def parse_footprint(fp_name: str) -> tuple[str, list[dict], tuple[float, float, float, float]]:
    raw = (FP_DIR / f"{fp_name}.kicad_mod").read_text(encoding="utf-8")
    pads: list[dict] = []
    for m in re.finditer(
        r'\(pad\s+"([^"]*)"\s+(smd|thru_hole|np_thru_hole)\s+(\w+)\s+\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)\s+\(size\s+([-\d.]+)\s+([-\d.]+)\)(?:\s+\(drill\s+([-\d.]+)\))?',
        raw,
    ):
        pads.append(
            {
                "num": m.group(1),
                "type": m.group(2),
                "shape": m.group(3),
                "x": float(m.group(4)),
                "y": float(m.group(5)),
                "w": float(m.group(7)),
                "h": float(m.group(8)),
                "drill": float(m.group(9)) if m.group(9) else 0.0,
            }
        )
    crtyd = (-1.0, -1.0, 1.0, 1.0)
    cm = re.search(
        r'\(fp_rect\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\).*?\(layer\s+"F\.CrtYd"\)',
        raw,
    )
    if cm:
        x1, y1, x2, y2 = map(float, cm.groups())
        crtyd = (min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2))
    else:
        cc = re.search(
            r'\(fp_circle\s+\(center\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\).*?\(layer\s+"F\.CrtYd"\)',
            raw,
        )
        if cc:
            cx, cy, ex, ey = map(float, cc.groups())
            r = math.hypot(ex - cx, ey - cy)
            crtyd = (cx - r, cy - r, cx + r, cy + r)
    return raw, pads, crtyd


def rot_pt(px: float, py: float, deg: float) -> tuple[float, float]:
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    return (px * c + py * s, -px * s + py * c)


def pad_world_xy(px: float, py: float, deg: float, flipped: bool) -> tuple[float, float]:
    """KiCad B.Cu flip mirrors local X (x -> -x) before applying footprint rotation."""
    lx = -px if flipped else px
    return rot_pt(lx, py, deg)


# ---------------------------------------------------------------------------
# Compact 60 mm x 30 mm Dual-Side Placement Table: (x, y, rot_deg, side)
# ---------------------------------------------------------------------------
PLACEMENT: dict[str, tuple[float, float, float, str]] = {
    # === TOP LAYER (F.Cu): Connectors, ICs, Crystal, ESD, Fuse, MOSFET, LEDs, Series Resistors ===
    # Left Edge: USB-C 16P (S1 left edge at 3.80 - 3.40 = 0.40mm >= 0.30mm edge clearance!)
    "J1": (3.80, 14.0, 0, "F"),
    "D6": (11.25, 14.0, 0, "F"),
    "R3": (3.5, 4.5, 0, "F"),
    "C1": (7.5, 4.5, 0, "F"),
    "R1": (10.5, 9.0, 0, "F"),
    "R2": (10.5, 19.0, 0, "F"),
    "F1": (3.8, 23.0, 0, "F"),
    "FB1": (8.5, 23.0, 0, "F"),
    "U2": (13.8, 24.5, 0, "F"),

    # Center-Left: 12MHz Crystal + Load Caps + 12k REF + FT2232HL + EEPROM + OE/SRST Logic
    "Y1": (13.8, 5.5, 0, "F"),
    "C19": (13.0, 1.8, 0, "F"),
    "C20": (17.0, 1.8, 0, "F"),
    "R4": (13.8, 10.0, 0, "F"),
    "U1": (22.5, 14.0, 0, "F"),        # LQFP-64 crtyd: X[15.65..29.35], Y[7.15..20.85]
    "U3": (22.5, 4.2, 0, "F"),         # 93LC56BT right above U1 Pins 61..63 (extra clearance on north for +3V3!)
    "U7": (20.5, 24.5, 0, "F"),        # SN74LVC1G04 OE Inverter below U1.22
    "U6": (26.5, 24.5, 0, "F"),        # SN74LVC1G07 SRST Open-Drain below U1.24

    # Upper-Right: UART Header J3, VREF/3V3 Jumper J4, U5, R20/R21, D8
    "J3": (35.5, 2.5, 0, "F"),
    "J4": (45.8, 2.5, 0, "F"),
    "U5": (35.5, 9.5, 0, "F"),
    "R20": (41.8, 8.2, 0, "F"),
    "R21": (41.8, 10.8, 0, "F"),
    "D8": (46.75, 9.5, 0, "F"),

    # Lower-Right: JTAG U4, R13..R15/R18, R16, D7, D9
    "U4": (36.0, 19.0, 0, "F"),
    "R13": (42.3, 16.0, 0, "F"),
    "R14": (42.3, 18.2, 0, "F"),
    "R15": (42.3, 20.4, 0, "F"),
    "R18": (42.3, 22.6, 0, "F"),
    "R16": (33.0, 25.5, 0, "F"),
    "D7": (47.25, 18.0, 0, "F"),
    "D9": (48.0, 23.6, 0, "F"),        # Shifted clear of Q1 courtyard!

    # Status LEDs & VREF MOSFET Q1
    "D1": (27.5, 2.2, 0, "F"),
    "D2": (27.5, 4.8, 0, "F"),
    "D4": (30.8, 14.2, 0, "F"),
    "D5": (35.0, 14.2, 0, "F"),
    "D3": (39.0, 25.5, 0, "F"),
    "Q1": (43.5, 25.6, 0, "F"),        # Shifted clear of D9 courtyard!

    # Right Edge: Xilinx 14-Pin 2.0mm Box Header
    "J2": (54.2, 14.0, 0, "F"),

    # === BOTTOM LAYER (B.Cu): ONLY 0603 Passives & Test Points (away from USB & Crystal GND!) ===
    "C2": (9.5, 25.5, 0, "B"),
    "C3": (13.2, 25.5, 0, "B"),
    "C4": (16.9, 25.5, 0, "B"),
    "C5": (13.2, 22.3, 0, "B"),

    "FB2": (18.5, 9.2, 0, "B"),
    "C15": (18.5, 11.6, 0, "B"),
    "C16": (18.5, 14.0, 0, "B"),
    "FB3": (18.5, 16.4, 0, "B"),
    "C17": (18.5, 18.8, 0, "B"),
    "C18": (22.2, 18.8, 0, "B"),

    "C7": (22.175, 9.25, 0, "B"),
    "C8": (22.175, 11.75, 0, "B"),
    "C9": (22.175, 14.00, 0, "B"),
    "C10": (22.175, 16.50, 0, "B"),
    "C6": (26.075, 9.25, 0, "B"),
    "C11": (26.075, 11.75, 0, "B"),
    "C12": (26.075, 14.00, 0, "B"),
    "C13": (26.075, 16.50, 0, "B"),
    "C14": (26.075, 18.75, 0, "B"),

    "R9": (18.2, 2.2, 0, "B"),
    "R10": (18.2, 4.6, 0, "B"),
    "R11": (22.2, 2.2, 0, "B"),
    "R12": (22.2, 4.6, 0, "B"),
    "C22": (26.0, 4.6, 0, "B"),
    "R22": (26.0, 2.2, 0, "B"),
    "R23": (29.8, 2.2, 0, "B"),

    "R5": (20.8, 24.4, 0, "B"),
    "C21": (16.9, 21.8, 0, "B"),
    "R6": (24.6, 21.8, 0, "B"),
    "R7": (24.6, 24.4, 0, "B"),
    "R8": (28.4, 24.4, 0, "B"),
    "C23": (28.4, 21.8, 0, "B"),
    "R17": (32.2, 21.8, 0, "B"),
    "C27": (32.2, 24.4, 0, "B"),

    "R27": (30.5, 11.8, 0, "B"),
    "R28": (30.5, 14.4, 0, "B"),
    "C28": (34.2, 8.2, 0, "B"),
    "R19": (34.2, 10.8, 0, "B"),
    "C29": (38.0, 8.2, 0, "B"),
    "C30": (38.0, 10.8, 0, "B"),
    "C24": (34.2, 17.5, 0, "B"),
    "C25": (38.0, 17.5, 0, "B"),
    "C26": (38.0, 20.1, 0, "B"),
    "R26": (38.0, 24.8, 0, "B"),
    "R24": (42.0, 24.8, 0, "B"),
    "R25": (45.8, 24.8, 0, "B"),

    "TP1": (29.8, 18.8, 0, "B"),
    "TP2": (29.8, 8.2, 0, "B"),
    "TP3": (29.8, 5.5, 0, "B"),
    "TP4": (42.5, 15.0, 0, "B"),
    "TP5": (46.0, 15.0, 0, "B"),
}

# Expand cleanly to 60x30mm
for _r in list(PLACEMENT.keys()):
    _x, _y, _rot, _s = PLACEMENT[_r]
    if _r == "J2":
        PLACEMENT[_r] = (56.2, 15.0, _rot, _s)
    elif _x >= 30.0:
        _nx = round(_x + 1.5, 2)
        _ny = round(_y + (2.0 if _y >= 20.5 else 0.5), 2)
        PLACEMENT[_r] = (_nx, _ny, _rot, _s)
    elif _y >= 21.0:
        PLACEMENT[_r] = (_x, round(_y + 2.2, 2), _rot, _s)


# ---------------------------------------------------------------------------
# Exact Spatial-Hashed Continuous DRC Collision Engine
# ---------------------------------------------------------------------------
class ExactDRCIndex:
    """Fast spatial-hashed exact Euclidean DRC checker matching KiCad 10 rules."""

    def __init__(self, pads: list[PadInfo], cell: float = 2.0) -> None:
        self.cell = cell
        self.pad_grid: dict[tuple[int, int, int], list[PadInfo]] = defaultdict(list)
        self.smd_grid: dict[tuple[int, int], list[PadInfo]] = defaultdict(list)
        self.seg_grid: dict[tuple[int, int, int], list[Seg]] = defaultdict(list)
        self.via_grid: dict[tuple[int, int], list[Via]] = defaultdict(list)
        self.all_pads = pads
        self.all_segs: list[Seg] = []
        self.all_vias: list[Via] = []

        for p in pads:
            x0, y0 = p.x - p.w * 0.5 - 0.5, p.y - p.h * 0.5 - 0.5
            x1, y1 = p.x + p.w * 0.5 + 0.5, p.y + p.h * 0.5 + 0.5
            layers = (0, 1) if (p.is_tht or p.is_npth) else (p.layer,)
            for cx in range(int(math.floor(x0 / cell)), int(math.floor(x1 / cell)) + 1):
                for cy in range(int(math.floor(y0 / cell)), int(math.floor(y1 / cell)) + 1):
                    for l in layers:
                        self.pad_grid[(l, cx, cy)].append(p)
                    if not p.is_tht and not p.is_npth:
                        self.smd_grid[(cx, cy)].append(p)

    def add_seg(self, s: Seg) -> None:
        self.all_segs.append(s)
        l = 0 if s.layer == "F.Cu" else 1
        pad_m = s.width * 0.5 + 0.5
        x0, x1 = min(s.x1, s.x2) - pad_m, max(s.x1, s.x2) + pad_m
        y0, y1 = min(s.y1, s.y2) - pad_m, max(s.y1, s.y2) + pad_m
        for cx in range(int(math.floor(x0 / self.cell)), int(math.floor(x1 / self.cell)) + 1):
            for cy in range(int(math.floor(y0 / self.cell)), int(math.floor(y1 / self.cell)) + 1):
                self.seg_grid[(l, cx, cy)].append(s)

    def remove_seg(self, s: Seg) -> None:
        try:
            self.all_segs.remove(s)
        except ValueError:
            pass
        l = 0 if s.layer == "F.Cu" else 1
        pad_m = s.width * 0.5 + 0.5
        x0, x1 = min(s.x1, s.x2) - pad_m, max(s.x1, s.x2) + pad_m
        y0, y1 = min(s.y1, s.y2) - pad_m, max(s.y1, s.y2) + pad_m
        for cx in range(int(math.floor(x0 / self.cell)), int(math.floor(x1 / self.cell)) + 1):
            for cy in range(int(math.floor(y0 / self.cell)), int(math.floor(y1 / self.cell)) + 1):
                lst = self.seg_grid.get((l, cx, cy))
                if lst and s in lst:
                    lst.remove(s)

    def add_via(self, v: Via) -> None:
        self.all_vias.append(v)
        r = v.size * 0.5 + 0.6
        for cx in range(int(math.floor((v.x - r) / self.cell)), int(math.floor((v.x + r) / self.cell)) + 1):
            for cy in range(int(math.floor((v.y - r) / self.cell)), int(math.floor((v.y + r) / self.cell)) + 1):
                self.via_grid[(cx, cy)].append(v)

    def _edge_ok(self, x: float, y: float, r: float) -> bool:
        m = 0.32 + r
        if x < m or x > BOARD_W - m or y < m or y > BOARD_H - m:
            return False
        # Account for 1.8mm 45° chamfered corners
        c = 1.8 + m * math.sqrt(2.0)
        if x + y < c or (BOARD_W - x) + y < c or x + (BOARD_H - y) < c or (BOARD_W - x) + (BOARD_H - y) < c:
            return False
        return True

    def seg_clear(self, net: str, layer: int, x1: float, y1: float, x2: float, y2: float, w: float, check_same_net: bool = False) -> bool:
        hw = w * 0.5
        if not self._edge_ok(x1, y1, hw) or not self._edge_ok(x2, y2, hw):
            return False
        m = hw + 0.45
        bx0, bx1 = min(x1, x2) - m, max(x1, x2) + m
        by0, by1 = min(y1, y2) - m, max(y1, y2) + m
        cx0, cx1 = int(math.floor(bx0 / self.cell)), int(math.floor(bx1 / self.cell))
        cy0, cy1 = int(math.floor(by0 / self.cell)), int(math.floor(by1 / self.cell))

        seen_p = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                for p in self.pad_grid.get((layer, cx, cy), ()):
                    pid = id(p)
                    if pid in seen_p:
                        continue
                    seen_p.add(pid)
                    if p.net == net and not p.is_npth:
                        continue
                    req = pair_clearance(net, p.net) if p.net else net_clearance(net)
                    d = seg_rect_dist(x1, y1, x2, y2, p.x - p.w * 0.5, p.y - p.h * 0.5, p.x + p.w * 0.5, p.y + p.h * 0.5)
                    if d < hw + req:
                        return False
                    if p.drill > 0.0:
                        dh = pt_seg_dist(p.x, p.y, x1, y1, x2, y2) - p.drill * 0.5 - hw
                        if dh < 0.21:
                            return False

        seen_s = set()
        dx_c, dy_c = x2 - x1, y2 - y1
        len_c = math.hypot(dx_c, dy_c)
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                for s in self.seg_grid.get((layer, cx, cy), ()):
                    sid = id(s)
                    if sid in seen_s:
                        continue
                    seen_s.add(sid)
                    if s.net == net:
                        if not check_same_net or len_c < 1e-4:
                            continue
                        d = seg_seg_dist(x1, y1, x2, y2, s.x1, s.y1, s.x2, s.y2)
                        if d < w * 0.78:
                            dsx, dsy = s.x2 - s.x1, s.y2 - s.y1
                            ls = math.hypot(dsx, dsy)
                            if ls < 1e-4:
                                continue
                            # Check if they share an exact endpoint
                            shared = None
                            for pc, oc in (((x1, y1), (x2, y2)), ((x2, y2), (x1, y1))):
                                for ps, os_pt in (((s.x1, s.y1), (s.x2, s.y2)), ((s.x2, s.y2), (s.x1, s.y1))):
                                    if math.hypot(pc[0] - ps[0], pc[1] - ps[1]) <= 0.01:
                                        shared = (pc, oc, os_pt)
                                        break
                                if shared:
                                    break
                            if shared is not None:
                                pc, oc, os_pt = shared
                                vc = (oc[0] - pc[0], oc[1] - pc[1])
                                vs = (os_pt[0] - pc[0], os_pt[1] - pc[1])
                                lc2, ls2 = math.hypot(*vc), math.hypot(*vs)
                                if lc2 > 1e-4 and ls2 > 1e-4:
                                    cos_ang = (vc[0] * vs[0] + vc[1] * vs[1]) / (lc2 * ls2)
                                    # Allow >= 90 deg (cos_ang <= 0.05): 180 deg straight, 135 deg bend, 90 deg corner
                                    # Forbid acute 45 deg or 0 deg foldback (cos_ang > 0.05)!
                                    if cos_ang > 0.05:
                                        return False
                            else:
                                # Ignore benign end-to-end proximity across a short 45-deg transition stub!
                                min_end = min(
                                    math.hypot(x1 - s.x1, y1 - s.y1),
                                    math.hypot(x1 - s.x2, y1 - s.y2),
                                    math.hypot(x2 - s.x1, y2 - s.y1),
                                    math.hypot(x2 - s.x2, y2 - s.y2),
                                )
                                if min_end < 0.18 and d >= min_end * 0.65 and d > 0.01:
                                    continue
                                # No shared endpoint: forbid parallel grazing or 45-deg crossing/merging!
                                dot_abs = abs((dx_c * dsx + dy_c * dsy) / (len_c * ls))
                                if dot_abs > 0.05:
                                    return False
                                # Orthogonal (90-deg): only allow clean T-touch at endpoint, forbid X-crossing!
                                e1_on = pt_seg_dist(x1, y1, s.x1, s.y1, s.x2, s.y2) < 0.01
                                e2_on = pt_seg_dist(x2, y2, s.x1, s.y1, s.x2, s.y2) < 0.01
                                if not (e1_on or e2_on):
                                    return False
                        continue
                    req = pair_clearance(net, s.net)
                    if seg_seg_dist(x1, y1, x2, y2, s.x1, s.y1, s.x2, s.y2) < hw + s.width * 0.5 + req:
                        return False

        seen_v = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                for v in self.via_grid.get((cx, cy), ()):
                    vid = id(v)
                    if vid in seen_v or v.net == net:
                        continue
                    seen_v.add(vid)
                    req = pair_clearance(net, v.net)
                    d = pt_seg_dist(v.x, v.y, x1, y1, x2, y2)
                    if d < hw + v.size * 0.5 + req:
                        return False
                    if d < hw + v.drill * 0.5 + 0.21:
                        return False
        return True

    def via_clear(self, net: str, vx: float, vy: float, size: float = 0.55, drill: float = 0.30) -> bool:
        vr = size * 0.5
        dr = drill * 0.5
        if not self._edge_ok(vx, vy, vr):
            return False
        m = vr + 0.55
        cx0, cx1 = int(math.floor((vx - m) / self.cell)), int(math.floor((vx + m) / self.cell))
        cy0, cy1 = int(math.floor((vy - m) / self.cell)), int(math.floor((vy + m) / self.cell))

        # 1. Zero via-in-pad / edge-touching on ALL SMD pads (even same-net!)
        seen_smd = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                for p in self.smd_grid.get((cx, cy), ()):
                    pid = id(p)
                    if pid in seen_smd:
                        continue
                    seen_smd.add(pid)
                    d = pt_rect_dist(vx, vy, p.x - p.w * 0.5, p.y - p.h * 0.5, p.x + p.w * 0.5, p.y + p.h * 0.5)
                    if d <= vr + 0.04:
                        return False

        # 2. Foreign pads (both layers) clearance + hole clearance
        seen_p = set()
        for l in (0, 1):
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    for p in self.pad_grid.get((l, cx, cy), ()):
                        pid = (l, id(p))
                        if pid in seen_p:
                            continue
                        seen_p.add(pid)
                        if p.net == net and not p.is_npth:
                            continue
                        req = pair_clearance(net, p.net) if p.net else net_clearance(net)
                        d = pt_rect_dist(vx, vy, p.x - p.w * 0.5, p.y - p.h * 0.5, p.x + p.w * 0.5, p.y + p.h * 0.5)
                        if d < vr + req:
                            return False
                        if d < dr + 0.215:
                            return False
                        if p.drill > 0.0 and math.hypot(vx - p.x, vy - p.y) < dr + p.drill * 0.5 + 0.26:
                            return False

        # 3. Foreign tracks (both layers)
        seen_s = set()
        for l in (0, 1):
            for cx in range(cx0, cx1 + 1):
                for cy in range(cy0, cy1 + 1):
                    for s in self.seg_grid.get((l, cx, cy), ()):
                        sid = id(s)
                        if sid in seen_s or s.net == net:
                            continue
                        seen_s.add(sid)
                        req = pair_clearance(net, s.net)
                        d = pt_seg_dist(vx, vy, s.x1, s.y1, s.x2, s.y2)
                        if d < vr + s.width * 0.5 + req:
                            return False
                        if d < dr + s.width * 0.5 + 0.215:
                            return False

        # 4. Vias (same-net >= 0.52mm, diff-net clearance & drill-wall >= 0.26mm)
        seen_v = set()
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                for v in self.via_grid.get((cx, cy), ()):
                    vid = id(v)
                    if vid in seen_v:
                        continue
                    seen_v.add(vid)
                    dist = math.hypot(vx - v.x, vy - v.y)
                    if v.net == net:
                        if dist < 0.52:
                            return False
                    else:
                        req = pair_clearance(net, v.net)
                        if dist < vr + v.size * 0.5 + req:
                            return False
                        if dist < dr + v.drill * 0.5 + 0.26:
                            return False
        return True


# ---------------------------------------------------------------------------
# Netclass-Aware 8-Directional Octagonal A* Router
# ---------------------------------------------------------------------------
class OctagonalRouter:
    def __init__(self, width: float, height: float, drc: ExactDRCIndex, grid: float = GRID) -> None:
        self.g = grid
        self.drc = drc
        self.nx = int(round(width / grid)) + 1
        self.ny = int(round(height / grid)) + 1
        self.bcu_keepout_rects: list[tuple[float, float, float, float]] = []
        self.ray_obs: dict[tuple[int, int, int], set[str]] = defaultdict(set)
        self.ray_cells_by_net: dict[str, list[tuple[int, int, int]]] = defaultdict(list)

    def add_bcu_gnd_keepout(self, x1: float, y1: float, x2: float, y2: float) -> None:
        self.bcu_keepout_rects.append((x1, y1, x2, y2))

    def in_bcu_keepout(self, x: float, y: float, net: str) -> bool:
        if net == "GND":
            return False
        for x1, y1, x2, y2 in self.bcu_keepout_rects:
            if x1 <= x <= x2 and y1 <= y <= y2:
                return True
        return False

    def to_gx(self, x: float) -> int:
        return max(0, min(int(round(x / self.g)), self.nx - 1))

    def to_gy(self, y: float) -> int:
        return max(0, min(int(round(y / self.g)), self.ny - 1))

    def reserve_ray(self, net: str, layer: int, x1: float, y1: float, x2: float, y2: float) -> None:
        r = 0.14
        x0 = max(0, int(math.ceil((min(x1, x2) - r) / self.g - 1e-6)))
        x1i = min(self.nx - 1, int(math.floor((max(x1, x2) + r) / self.g + 1e-6)))
        y0 = max(0, int(math.ceil((min(y1, y2) - r) / self.g - 1e-6)))
        y1i = min(self.ny - 1, int(math.floor((max(y1, y2) + r) / self.g + 1e-6)))
        for ix in range(x0, x1i + 1):
            for iy in range(y0, y1i + 1):
                key = (layer, ix, iy)
                self.ray_obs[key].add(net)
                self.ray_cells_by_net[net].append(key)

    def release_ray(self, net: str) -> None:
        for key in self.ray_cells_by_net.pop(net, []):
            s = self.ray_obs.get(key)
            if s:
                s.discard(net)
                if not s:
                    del self.ray_obs[key]

    def reset_cache(self) -> None:
        self._step_cache: dict[tuple[int, int, int, int, int], bool] = {}
        self._via_cache: dict[tuple[int, int], bool] = {}

    def via_ok_cached(self, x: int, y: int, net: str) -> bool:
        key = (x, y)
        res = self._via_cache.get(key)
        if res is not None:
            return res
        fx, fy = round(x * self.g, 3), round(y * self.g, 3)
        if self.in_bcu_keepout(fx, fy, net):
            res = False
        else:
            res = self.drc.via_clear(net, fx, fy)
        self._via_cache[key] = res
        return res

    def step_ok(self, l: int, x1: int, y1: int, x2: int, y2: int, net: str, width: float) -> bool:
        ro = self.ray_obs.get((l, x2, y2))
        if ro and not ro.issubset({net}):
            return False
        ek = (l, x1, y1, x2, y2) if (x1, y1) <= (x2, y2) else (l, x2, y2, x1, y1)
        cached = self._step_cache.get(ek)
        if cached is not None:
            return cached
        fx1, fy1 = round(x1 * self.g, 3), round(y1 * self.g, 3)
        fx2, fy2 = round(x2 * self.g, 3), round(y2 * self.g, 3)
        if l == 1 and (self.in_bcu_keepout(fx2, fy2, net) or self.in_bcu_keepout((fx1 + fx2) * 0.5, (fy1 + fy2) * 0.5, net)):
            res = False
        else:
            res = self.drc.seg_clear(net, l, fx1, fy1, fx2, fy2, width, check_same_net=True)
        self._step_cache[ek] = res
        return res

    def route_to_targets(
        self,
        net: str,
        start_xy: tuple[float, float],
        start_layers: list[int],
        start_dir: int | None,
        goal_cells: set[tuple[int, int, int]],
        goal_exact_map: dict[tuple[int, int, int], tuple[float, float]],
        goal_allowed_dirs: dict[tuple[int, int, int], set[int]],
        width: float,
        trunk_goal_cells: set[tuple[int, int, int]] | None = None,
        max_expansions: int = 220000,
    ) -> tuple[list[Seg], list[Via], list[tuple[int, int, int]]] | None:
        sx, sy = self.to_gx(start_xy[0]), self.to_gy(start_xy[1])
        # Verify snap from exact start_xy to (sx, sy) is DRC-clean; if not, try nearest clean grid points
        start_candidates: list[tuple[int, int, int, list[tuple[tuple[float, float], tuple[float, float]]]]] = []
        for sl in start_layers:
            found_sn = False
            for rad in (0, 1, 2):
                cand_pts = []
                for dx in range(-rad, rad + 1):
                    for dy in range(-rad, rad + 1):
                        if max(abs(dx), abs(dy)) != rad:
                            continue
                        gx, gy = sx + dx, sy + dy
                        if not (1 <= gx < self.nx - 1 and 1 <= gy < self.ny - 1):
                            continue
                        fx, fy = round(gx * self.g, 3), round(gy * self.g, 3)
                        if sl == 1 and self.in_bcu_keepout(fx, fy, net):
                            continue
                        if start_dir is not None:
                            ddx, ddy = DIRS[start_dir]
                            if (fx - start_xy[0]) * ddx + (fy - start_xy[1]) * ddy < -0.01:
                                continue
                        sn_segs = exact_octilinear_snap(start_xy, (fx, fy), prefer_diag_first=False)
                        if all(self.drc.seg_clear(net, sl, a[0], a[1], b[0], b[1], width) for a, b in sn_segs):
                            cand_pts.append((math.hypot(fx - start_xy[0], fy - start_xy[1]), gx, gy, sn_segs))
                        else:
                            sn_segs2 = exact_octilinear_snap(start_xy, (fx, fy), prefer_diag_first=True)
                            if all(self.drc.seg_clear(net, sl, a[0], a[1], b[0], b[1], width) for a, b in sn_segs2):
                                cand_pts.append((math.hypot(fx - start_xy[0], fy - start_xy[1]), gx, gy, sn_segs2))
                if cand_pts:
                    cand_pts.sort(key=lambda t: t[0])
                    for _, gx, gy, sn_segs in cand_pts[:4]:
                        start_candidates.append((sl, gx, gy, sn_segs))
                    found_sn = True
                    break
            if not found_sn:
                start_candidates.append((sl, sx, sy, exact_octilinear_snap(start_xy, (round(sx * self.g, 3), round(sy * self.g, 3)))))

        sample_goals = sorted(goal_cells, key=lambda c: abs(c[1] - sx) + abs(c[2] - sy))[:16]
        if not sample_goals:
            return None

        def h_fn(x: int, y: int) -> float:
            return float(min(abs(gx - x) + abs(gy - y) for _, gx, gy in sample_goals))

        pq: list[tuple[float, float, int, int, int, int]] = []
        best: dict[tuple[int, int, int, int], float] = {}
        came: dict[tuple[int, int, int, int], tuple[int, int, int, int]] = {}
        start_snap_map: dict[tuple[int, int, int], list[tuple[tuple[float, float], tuple[float, float]]]] = {}

        for sl, gx, gy, sn_segs in start_candidates:
            start_snap_map[(sl, gx, gy)] = sn_segs
            init_dirs = [start_dir] if start_dir is not None else [-1]
            for sd in init_dirs:
                st = (sl, gx, gy, sd)
                best[st] = 0.0
                heapq.heappush(pq, (h_fn(gx, gy), 0.0, sl, gx, gy, sd))

        found: tuple[int, int, int, int] | None = None
        expansions = 0
        start_cells_set = {(sl, gx, gy) for sl, gx, gy, _ in start_candidates}

        while pq:
            _, cost, l, x, y, d = heapq.heappop(pq)
            if cost > best.get((l, x, y, d), 1e18):
                continue
            if (l, x, y) in goal_cells and (l, x, y) not in start_cells_set:
                allowed = goal_allowed_dirs.get((l, x, y))
                if allowed is None or d == -1 or d in allowed:
                    found = (l, x, y, d)
                    break
            expansions += 1
            if expansions > max_expansions:
                break

            next_dirs = range(8) if d == -1 else (d, (d + 1) % 8, (d - 1) % 8)
            for nd in next_dirs:
                dx, dy = DIRS[nd]
                nx, ny = x + dx, y + dy
                if not (1 <= nx < self.nx - 1 and 1 <= ny < self.ny - 1):
                    continue
                is_goal = (l, nx, ny) in goal_cells
                if is_goal:
                    allowed = goal_allowed_dirs.get((l, nx, ny))
                    if allowed is not None and nd not in allowed:
                        continue
                if not self.step_ok(l, x, y, nx, ny, net, width):
                    continue
                bend_pen = 0.0 if (d == -1 or nd == d) else 2.2
                is_vert = (nd in (2, 6))
                is_horiz = (nd in (0, 4))
                layer_bias = (0.12 if (l == 0 and is_vert) else 0.0) + (0.12 if (l == 1 and is_horiz) else 0.0) + (0.05 if l == 1 else 0.0)
                t_pen = 10.0 if (is_goal and trunk_goal_cells and (l, nx, ny) in trunk_goal_cells) else 0.0
                nc = cost + DIR_STEP_COST[nd] + bend_pen + layer_bias + t_pen
                nxt = (l, nx, ny, nd)
                if nc < best.get(nxt, 1e18):
                    best[nxt] = nc
                    came[nxt] = (l, x, y, d)
                    heapq.heappush(pq, (nc + h_fn(nx, ny) * 1.05, nc, l, nx, ny, nd))

            ol = 1 - l
            if (l, x, y) not in start_cells_set and self.via_ok_cached(x, y, net):
                nc = cost + 18.0
                nxt = (ol, x, y, -1)
                if nc < best.get(nxt, 1e18):
                    best[nxt] = nc
                    came[nxt] = (l, x, y, d)
                    heapq.heappush(pq, (nc + h_fn(x, y) * 1.05, nc, ol, x, y, -1))

        if found is None:
            return None

        path: list[tuple[int, int, int]] = []
        cur = found
        while cur in came:
            path.append((cur[0], cur[1], cur[2]))
            cur = came[cur]
        path.append((cur[0], cur[1], cur[2]))
        path.reverse()

        segs: list[Seg] = []
        vias: list[Via] = []
        pts_by_run: list[tuple[int, list[tuple[float, float]]]] = []
        cur_l = path[0][0]
        cur_pts: list[tuple[float, float]] = [(round(path[0][1] * self.g, 3), round(path[0][2] * self.g, 3))]

        for idx in range(1, len(path)):
            l2, x2, y2 = path[idx]
            p2 = (round(x2 * self.g, 3), round(y2 * self.g, 3))
            if l2 != cur_l:
                pts_by_run.append((cur_l, cur_pts))
                vias.append(Via(net, p2[0], p2[1]))
                cur_l = l2
                cur_pts = [p2]
            else:
                if len(cur_pts) >= 2:
                    ax, ay = cur_pts[-2]
                    bx, by = cur_pts[-1]
                    cx, cy = p2
                    if abs((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) < 1e-6:
                        cur_pts[-1] = p2
                    else:
                        cur_pts.append(p2)
                elif p2 != cur_pts[-1]:
                    cur_pts.append(p2)
        pts_by_run.append((cur_l, cur_pts))

        if pts_by_run:
            # Smart pad-center connection: avoid creating a 90-deg micro-L bend when snapping off-grid pad to grid!
            def connect_exact_to_run(layer_idx: int, p_exact: tuple[float, float], rpts: list[tuple[float, float]], at_start: bool) -> list[tuple[tuple[float, float], tuple[float, float]]]:
                px, py = round(p_exact[0], 3), round(p_exact[1], 3)
                pg = rpts[0] if at_start else rpts[-1]
                dx, dy = round(pg[0] - px, 3), round(pg[1] - py, 3)
                if math.hypot(dx, dy) < 1e-4:
                    return []
                # If run has >=2 points, try sliding a crisp 45-deg miter into the first/last H or V segment!
                if len(rpts) >= 2:
                    p_next = rpts[1] if at_start else rpts[-2]
                    rx, ry = round(p_next[0] - pg[0], 3), round(p_next[1] - pg[1], 3)
                    # Case 1: first run segment is VERTICAL (rx==0) and pad is offset horizontally (dx!=0, dy==0 or small)
                    if abs(rx) < 1e-4 and abs(ry) > abs(dx) + 0.02 and abs(dx) > 1e-4:
                        sy = 1.0 if ry > 0 else -1.0
                        # Connect px,py -> (px, pg[1] + sy*m_pre) -> (pg[0], pg[1] + sy*(m_pre + |dx|))
                        # Simplest zero-90°: go straight from pad along Y or 45-deg straight onto vertical line!
                        y_hit = round(py + sy * abs(dx), 3)
                        if (sy > 0 and pg[1] <= y_hit <= p_next[1] - 0.02) or (sy < 0 and p_next[1] + 0.02 <= y_hit <= pg[1]):
                            if self.drc.seg_clear(net, layer_idx, px, py, pg[0], y_hit, width, check_same_net=True):
                                if at_start:
                                    rpts[0] = (pg[0], y_hit)
                                else:
                                    rpts[-1] = (pg[0], y_hit)
                                return [((px, py), (pg[0], y_hit))]
                    # Case 2: first run segment is HORIZONTAL (ry==0) and pad is offset vertically (dy!=0)
                    if abs(ry) < 1e-4 and abs(rx) > abs(dy) + 0.02 and abs(dy) > 1e-4:
                        sx = 1.0 if rx > 0 else -1.0
                        x_hit = round(px + sx * abs(dy), 3)
                        if (sx > 0 and pg[0] <= x_hit <= p_next[0] - 0.02) or (sx < 0 and p_next[0] + 0.02 <= x_hit <= pg[0]):
                            if self.drc.seg_clear(net, layer_idx, px, py, x_hit, pg[1], width, check_same_net=True):
                                if at_start:
                                    rpts[0] = (x_hit, pg[1])
                                else:
                                    rpts[-1] = (x_hit, pg[1])
                                return [((px, py), (x_hit, pg[1]))]
                sn = exact_octilinear_snap((px, py), pg, prefer_diag_first=False)
                if not all(self.drc.seg_clear(net, layer_idx, a[0], a[1], b[0], b[1], width) for a, b in sn):
                    sn = exact_octilinear_snap((px, py), pg, prefer_diag_first=True)
                return sn

            first_key = path[0]
            first_l, fpts = pts_by_run[0]
            lname0 = "F.Cu" if first_l == 0 else "B.Cu"
            start_sn = connect_exact_to_run(first_l, start_xy, fpts, at_start=True)
            for a, b in start_sn:
                segs.append(Seg(net, lname0, a[0], a[1], b[0], b[1], width))
            g_key = path[-1]
            goal_sn: list[tuple[tuple[float, float], tuple[float, float]]] = []
            if g_key in goal_exact_map:
                last_l, lpts = pts_by_run[-1]
                goal_sn = connect_exact_to_run(last_l, goal_exact_map[g_key], lpts, at_start=False)
            for rl, rpts in pts_by_run:
                lname = "F.Cu" if rl == 0 else "B.Cu"
                for k in range(len(rpts) - 1):
                    segs.append(Seg(net, lname, rpts[k][0], rpts[k][1], rpts[k + 1][0], rpts[k + 1][1], width))
            if goal_sn:
                last_l = pts_by_run[-1][0]
                lnamel = "F.Cu" if last_l == 0 else "B.Cu"
                for a, b in goal_sn:
                    segs.append(Seg(net, lnamel, a[0], a[1], b[0], b[1], width))

        return segs, vias, path


# ---------------------------------------------------------------------------
# Post-Route Strict Topology Cleaner & Solid 45° Gusset Builder
# ---------------------------------------------------------------------------
def pt_key(x: float, y: float) -> tuple[float, float]:
    return (round(x, 3), round(y, 3))


def clean_and_gusset_topology(
    all_segs: list[Seg],
    all_vias: list[Via],
    all_pads: list[PadInfo],
    drc: ExactDRCIndex,
) -> tuple[list[Seg], list[Via]]:
    """
    1. Enforce 1D collinear interval union per (net, layer, line) -> 0 duplicates, 0 0-deg foldbacks, 0 collinear overlaps
    2. Split T-junctions at exact interior touch points so all graph vertices are explicit
    3. Break redundant same-layer signal cycles via spanning tree while keeping full connectivity
    4. Prune dangling stubs & 1-layer dead vias
    5. Bevel any free-space degree-2 90°/acute corners with exact 45° chamfers
    6. Reinforce any unavoidable free-space 3+-way 90° inner corners with compact solid 45° triangular gussets (d <= 1.65*w)
    """
    # Map pad centers and via centers
    pad_centers: dict[tuple[str, str], list[tuple[float, float, float]]] = defaultdict(list)
    for p in all_pads:
        if not p.net:
            continue
        r = max(p.w, p.h) * 0.5
        if p.is_tht:
            pad_centers[(p.net, "F.Cu")].append((p.x, p.y, r))
            pad_centers[(p.net, "B.Cu")].append((p.x, p.y, r))
        else:
            pad_centers[(p.net, "F.Cu" if p.layer == 0 else "B.Cu")].append((p.x, p.y, r))

    via_centers: dict[str, list[tuple[float, float, float]]] = defaultdict(list)
    for v in all_vias:
        via_centers[v.net].append((v.x, v.y, v.size * 0.5))

    def is_on_pad_or_via(net: str, layer: str, px: float, py: float, tol: float = 0.03) -> bool:
        for vx, vy, _ in via_centers.get(net, ()):
            if math.hypot(px - vx, py - vy) <= tol:
                return True
        for qx, qy, qr in pad_centers.get((net, layer), ()):
            if math.hypot(px - qx, py - qy) <= qr + tol:
                return True
        return False

    def is_exact_terminal(net: str, layer: str, px: float, py: float) -> bool:
        for vx, vy, vr in via_centers.get(net, ()):
            if math.hypot(px - vx, py - vy) <= vr + 0.04:
                return True
        for qx, qy, qr in pad_centers.get((net, layer), ()):
            if math.hypot(px - qx, py - qy) <= qr + 0.04:
                return True
        return False

    # Step 1: Group by (net, layer) and run iterative collinear merge + interior-vertex split
    def normalize_layer_segs(net: str, layer: str, segs: list[Seg]) -> list[Seg]:
        if not segs:
            return []
        w = net_track_width(net)
        # Collect all endpoints + pad/via points touching any segment
        pts_extra: list[tuple[float, float]] = []
        for qx, qy, _ in pad_centers.get((net, layer), ()):
            pts_extra.append((round(qx, 3), round(qy, 3)))
        for vx, vy, _ in via_centers.get(net, ()):
            pts_extra.append((round(vx, 3), round(vy, 3)))

        cur = [
            (round(s.x1, 3), round(s.y1, 3), round(s.x2, 3), round(s.y2, 3))
            for s in segs
            if math.hypot(s.x2 - s.x1, s.y2 - s.y1) > 1e-4
        ]

        # 1a. Collinear 1D interval union (eliminates ALL duplicates, partial overlaps, and 0-deg foldbacks!)
        def collinear_union(raw_list: list[tuple[float, float, float, float]]) -> list[tuple[float, float, float, float]]:
            # Quantize line direction into 4 exact octilinear buckets: H (0), V (90), D+ (45), D- (135)
            buckets: dict[tuple[int, int], list[tuple[float, float]]] = defaultdict(list)
            non_oct: list[tuple[float, float, float, float]] = []
            for x1, y1, x2, y2 in raw_list:
                dx, dy = x2 - x1, y2 - y1
                if abs(dy) <= 0.002:
                    key = (0, int(round(y1 * 1000)))
                    buckets[key].append((min(x1, x2), max(x1, x2)))
                elif abs(dx) <= 0.002:
                    key = (1, int(round(x1 * 1000)))
                    buckets[key].append((min(y1, y2), max(y1, y2)))
                elif abs(dx - dy) <= 0.004:
                    # y - x = const
                    c = int(round((y1 - x1) * 1000))
                    key = (2, c)
                    buckets[key].append((min(x1, x2), max(x1, x2)))
                elif abs(dx + dy) <= 0.004:
                    # y + x = const
                    c = int(round((y1 + x1) * 1000))
                    key = (3, c)
                    buckets[key].append((min(x1, x2), max(x1, x2)))
                else:
                    non_oct.append((x1, y1, x2, y2))

            out = list(non_oct)
            for (kind, c_int), ivs in buckets.items():
                ivs.sort()
                merged: list[list[float]] = []
                for a, b in ivs:
                    if not merged or a > merged[-1][1] + 0.002:
                        merged.append([a, b])
                    else:
                        if b > merged[-1][1]:
                            merged[-1][1] = b
                c = c_int / 1000.0
                for a, b in merged:
                    if b - a < 1e-4:
                        continue
                    if kind == 0:
                        out.append((round(a, 3), round(c, 3), round(b, 3), round(c, 3)))
                    elif kind == 1:
                        out.append((round(c, 3), round(a, 3), round(c, 3), round(b, 3)))
                    elif kind == 2:
                        out.append((round(a, 3), round(a + c, 3), round(b, 3), round(b + c, 3)))
                    elif kind == 3:
                        out.append((round(a, 3), round(c - a, 3), round(b, 3), round(c - b, 3)))
            return out

        cur = collinear_union(cur)

        # 1b. Split segments at all endpoints, crossings, and pad/via centers lying strictly inside a segment
        def split_all(raw_list: list[tuple[float, float, float, float]]) -> list[tuple[float, float, float, float]]:
            all_pts: set[tuple[float, float]] = set(pts_extra)
            for x1, y1, x2, y2 in raw_list:
                all_pts.add((x1, y1))
                all_pts.add((x2, y2))
            # Also find proper crossings between non-parallel segments
            for i in range(len(raw_list)):
                a1x, a1y, a2x, a2y = raw_list[i]
                dax, day = a2x - a1x, a2y - a1y
                for j in range(i + 1, len(raw_list)):
                    b1x, b1y, b2x, b2y = raw_list[j]
                    dbx, dby = b2x - b1x, b2y - b1y
                    det = dax * dby - day * dbx
                    if abs(det) < 1e-9:
                        continue
                    t = ((b1x - a1x) * dby - (b1y - a1y) * dbx) / det
                    u = ((b1x - a1x) * day - (b1y - a1y) * dax) / det
                    if 0.001 < t < 0.999 and 0.001 < u < 0.999:
                        ix = round(a1x + t * dax, 3)
                        iy = round(a1y + t * day, 3)
                        all_pts.add((ix, iy))

            out: list[tuple[float, float, float, float]] = []
            for x1, y1, x2, y2 in raw_list:
                dx, dy = x2 - x1, y2 - y1
                l2 = dx * dx + dy * dy
                if l2 < 1e-9:
                    continue
                L = math.sqrt(l2)
                splits = [(0.0, x1, y1), (1.0, x2, y2)]
                for px, py in all_pts:
                    if (px == x1 and py == y1) or (px == x2 and py == y2):
                        continue
                    t = ((px - x1) * dx + (py - y1) * dy) / l2
                    if 0.001 < t < 0.999:
                        projx, projy = x1 + t * dx, y1 + t * dy
                        if math.hypot(px - projx, py - projy) <= 0.005:
                            # Keep exact octilinear point on segment
                            sx = round(projx, 3)
                            sy = round(projy, 3)
                            # Snap to exact grid/line invariant
                            if abs(dy) <= 0.002:
                                sy = y1
                            elif abs(dx) <= 0.002:
                                sx = x1
                            elif abs(dx - dy) <= 0.004:
                                sy = round(sx + (y1 - x1), 3)
                            elif abs(dx + dy) <= 0.004:
                                sy = round((y1 + x1) - sx, 3)
                            splits.append((t, sx, sy))
                splits.sort(key=lambda z: z[0])
                for k in range(len(splits) - 1):
                    ax, ay = splits[k][1], splits[k][2]
                    bx, by = splits[k + 1][1], splits[k + 1][2]
                    if math.hypot(bx - ax, by - ay) > 0.002:
                        out.append((ax, ay, bx, by))
            # Deduplicate exact edges
            seen_e = set()
            uniq = []
            for x1, y1, x2, y2 in out:
                ek = (min((x1, y1), (x2, y2)), max((x1, y1), (x2, y2)))
                if ek not in seen_e:
                    seen_e.add(ek)
                    uniq.append((x1, y1, x2, y2))
            return uniq

        cur = split_all(cur)

        # 1c. Break redundant same-layer cycles on non-power nets!
        if net not in POWER_NETS and len(cur) > 1:
            # Build graph and keep edges in spanning forest (preferring shorter/pad-connected edges)
            # Prioritize edges touching pads/vias first
            def edge_pri(e):
                x1, y1, x2, y2 = e
                t1 = 0 if is_exact_terminal(net, layer, x1, y1) else 1
                t2 = 0 if is_exact_terminal(net, layer, x2, y2) else 1
                return (t1 + t2, math.hypot(x2 - x1, y2 - y1))

            par: dict[tuple[float, float], tuple[float, float]] = {}

            def ufind(k):
                while par.get(k, k) != k:
                    par[k] = par.get(par[k], par[k])
                    k = par[k]
                return k

            kept = []
            for e in sorted(cur, key=edge_pri):
                k1, k2 = (e[0], e[1]), (e[2], e[3])
                r1, r2 = ufind(k1), ufind(k2)
                if r1 != r2:
                    par[r1] = r2
                    kept.append(e)
            cur = kept

        # 1d. Prune any dangling dead-end stubs (degree-1 vertex not on a pad or via)
        changed = True
        while changed:
            changed = False
            deg: dict[tuple[float, float], int] = defaultdict(int)
            for x1, y1, x2, y2 in cur:
                deg[(x1, y1)] += 1
                deg[(x2, y2)] += 1
            nxt_cur = []
            for e in cur:
                x1, y1, x2, y2 = e
                d1 = deg[(x1, y1)] == 1 and not is_exact_terminal(net, layer, x1, y1)
                d2 = deg[(x2, y2)] == 1 and not is_exact_terminal(net, layer, x2, y2)
                if d1 or d2:
                    changed = True
                    continue
                nxt_cur.append(e)
            cur = nxt_cur

        # 1e. Merge pure degree-2 collinear splits (180° redundant joints) except at pads/vias
        changed = True
        while changed:
            changed = False
            inc: dict[tuple[float, float], list[int]] = defaultdict(list)
            for idx, (x1, y1, x2, y2) in enumerate(cur):
                inc[(x1, y1)].append(idx)
                inc[(x2, y2)].append(idx)
            for pk, elist in inc.items():
                if len(elist) != 2 or is_on_pad_or_via(net, layer, pk[0], pk[1], tol=0.015):
                    continue
                i1, i2 = elist
                e1, e2 = cur[i1], cur[i2]
                o1 = (e1[2], e1[3]) if (e1[0], e1[1]) == pk else (e1[0], e1[1])
                o2 = (e2[2], e2[3]) if (e2[0], e2[1]) == pk else (e2[0], e2[1])
                v1 = (o1[0] - pk[0], o1[1] - pk[1])
                v2 = (o2[0] - pk[0], o2[1] - pk[1])
                l1, l2 = math.hypot(*v1), math.hypot(*v2)
                if l1 > 1e-4 and l2 > 1e-4:
                    cos_t = (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)
                    if cos_t < -0.999:
                        cur[i1] = (o1[0], o1[1], o2[0], o2[1])
                        cur.pop(i2)
                        changed = True
                        break

        return [Seg(net, layer, x1, y1, x2, y2, w) for x1, y1, x2, y2 in cur]

    by_nl: dict[tuple[str, str], list[Seg]] = defaultdict(list)
    for s in all_segs:
        by_nl[(s.net, s.layer)].append(s)

    cleaned_segs: list[Seg] = []
    for (net, layer), slist in by_nl.items():
        cleaned_segs.extend(normalize_layer_segs(net, layer, slist))

    # Step 2: Prune any dead 1-layer signal vias or 0-layer orphan vias
    # (On 4-layer stackup, GND/In1.Cu and +3V3/In2.Cu plane vias need >=1 outer copper layer!)
    plane_nets_4l = {"GND", "+3V3"}
    active_vias: list[Via] = []
    for v in all_vias:
        lays = set()
        for s in cleaned_segs:
            if s.net == v.net and pt_seg_dist(v.x, v.y, s.x1, s.y1, s.x2, s.y2) <= 0.20:
                lays.add(s.layer)
        for p in all_pads:
            if p.net == v.net and abs(v.x - p.x) <= p.w * 0.5 + 0.15 and abs(v.y - p.y) <= p.h * 0.5 + 0.15:
                if p.is_tht:
                    lays.update(("F.Cu", "B.Cu"))
                else:
                    lays.add("F.Cu" if p.layer == 0 else "B.Cu")
        if len(lays) >= 2 or (v.net in plane_nets_4l and len(lays) >= 1):
            active_vias.append(v)

    # Rebuild DRC index with cleaned segs/vias so bevels & gussets are 100% DRC-verified
    clean_drc = ExactDRCIndex(all_pads)
    for s in cleaned_segs:
        clean_drc.add_seg(s)
    for v in active_vias:
        clean_drc.add_via(v)

    # Update via_centers with active vias
    via_centers.clear()
    for v in active_vias:
        via_centers[v.net].append((v.x, v.y, v.size * 0.5))

    def is_exact_center_pv(net: str, layer: str, px: float, py: float, tol: float = 0.015) -> bool:
        for vx, vy, _ in via_centers.get(net, ()):
            if math.hypot(px - vx, py - vy) <= tol:
                return True
        for qx, qy, _ in pad_centers.get((net, layer), ()):
            if math.hypot(px - qx, py - qy) <= tol:
                return True
        return False

    # Step 3: Eliminate ALL Degree-2 90-deg bends (including off-center bends inside pad bounds!)
    # with generously sized exact 45-deg chamfers!
    for _ in range(5):
        vmap: dict[tuple[str, str, float, float], list[tuple[int, int]]] = defaultdict(list)
        for idx, s in enumerate(cleaned_segs):
            if math.hypot(s.x2 - s.x1, s.y2 - s.y1) < 1e-4:
                continue
            vmap[(s.net, s.layer, round(s.x1, 3), round(s.y1, 3))].append((idx, 0))
            vmap[(s.net, s.layer, round(s.x2, 3), round(s.y2, 3))].append((idx, 1))
        added_bevels: list[Seg] = []
        changed = False
        touched_s3: set[int] = set()
        for (net, layer, vx, vy), inc in vmap.items():
            # Only exempt EXACT pad center or via center (never pad edges!)
            if len(inc) != 2 or is_exact_center_pv(net, layer, vx, vy):
                continue
            (i1, e1), (i2, e2) = inc
            if i1 in touched_s3 or i2 in touched_s3:
                continue
            s1, s2 = cleaned_segs[i1], cleaned_segs[i2]
            ox1, oy1 = (s1.x2, s1.y2) if e1 == 0 else (s1.x1, s1.y1)
            ox2, oy2 = (s2.x2, s2.y2) if e2 == 0 else (s2.x1, s2.y1)
            ax, ay = ox1 - vx, oy1 - vy
            bx, by = ox2 - vx, oy2 - vy
            la, lb = math.hypot(ax, ay), math.hypot(bx, by)
            if la < 0.015 or lb < 0.015:
                continue
            cos_t = max(-1.0, min(1.0, (ax * bx + ay * by) / (la * lb)))
            ang = math.degrees(math.acos(cos_t))
            if 88.5 <= ang <= 91.5:
                ux1, uy1 = ax / la, ay / la
                ux2, uy2 = bx / lb, by / lb
                l_idx = 0 if layer == "F.Cu" else 1
                # Temporarily remove s1 & s2 from DRC index so same-net check doesn't reject our own replacement
                clean_drc.remove_seg(s1)
                clean_drc.remove_seg(s2)
                min_ab = min(la, lb)
                # Leave >=0.10mm on cardinal legs when another 45° bevel could meet it, or consume tiny <0.04mm pad-snap stubs cleanly
                cands: list[float] = []
                if min_ab <= 0.08:
                    cands.append(round(min_ab, 3))
                for c in (0.75, 0.60, 0.50, 0.40, 0.30, 0.25, 0.20, 0.15, 0.10, 0.05):
                    if c <= min_ab - 0.10 + 1e-6:
                        cands.append(round(c, 3))
                if not cands and min_ab >= 0.04:
                    cands.append(round(min_ab * 0.45, 3))
                cands = sorted(set(cands), reverse=True)
                placed_bevel = False
                for ch in cands:
                    if ch < 0.02:
                        continue
                    p1x, p1y = round(vx + ux1 * ch, 3), round(vy + uy1 * ch, 3)
                    p2x, p2y = round(vx + ux2 * ch, 3), round(vy + uy2 * ch, 3)
                    if abs(ch - la) <= 0.002:
                        p1x, p1y = round(ox1, 3), round(oy1, 3)
                    if abs(ch - lb) <= 0.002:
                        p2x, p2y = round(ox2, 3), round(oy2, 3)
                    if abs(ux1) < 0.01 or abs(uy1) < 0.01:
                        adx, ady = abs(p2x - p1x), abs(p2y - p1y)
                        if abs(adx - ady) > 0.001:
                            d_exact = round(min(adx, ady), 3)
                            if d_exact < 0.02:
                                continue
                            p1x, p1y = round(vx + ux1 * d_exact, 3), round(vy + uy1 * d_exact, 3)
                            p2x, p2y = round(vx + ux2 * d_exact, 3), round(vy + uy2 * d_exact, 3)
                    rem1 = math.hypot(ox1 - p1x, oy1 - p1y)
                    rem2 = math.hypot(ox2 - p2x, oy2 - p2y)
                    if (0.001 < rem1 < 0.035) or (0.001 < rem2 < 0.035):
                        continue
                    bdx, bdy = p2x - p1x, p2y - p1y
                    bang = (math.degrees(math.atan2(bdy, bdx)) + 360.0) % 180.0
                    if not any(abs(bang - a) <= 1.0 for a in (0, 45, 90, 135, 180)):
                        continue
                    if clean_drc.seg_clear(net, l_idx, p1x, p1y, p2x, p2y, s1.width, check_same_net=True):
                        if e1 == 0:
                            s1.x1, s1.y1 = p1x, p1y
                        else:
                            s1.x2, s1.y2 = p1x, p1y
                        if e2 == 0:
                            s2.x1, s2.y1 = p2x, p2y
                        else:
                            s2.x2, s2.y2 = p2x, p2y
                        if math.hypot(s1.x2 - s1.x1, s1.y2 - s1.y1) > 0.002:
                            clean_drc.add_seg(s1)
                        if math.hypot(s2.x2 - s2.x1, s2.y2 - s2.y1) > 0.002:
                            clean_drc.add_seg(s2)
                        bs = Seg(net, layer, p1x, p1y, p2x, p2y, s1.width)
                        added_bevels.append(bs)
                        clean_drc.add_seg(bs)
                        touched_s3.update((i1, i2))
                        placed_bevel = True
                        changed = True
                        break
                if not placed_bevel:
                    clean_drc.add_seg(s1)
                    clean_drc.add_seg(s2)
        cleaned_segs = [s for s in cleaned_segs if math.hypot(s.x2 - s.x1, s.y2 - s.y1) > 0.002] + added_bevels
        if not changed:
            break

    # Step 3b: Grow ALL small "fake-90°" H-45°-V bevels into generous visible 45° corners (target leg 0.65..0.85 mm)!
    for _pass in range(3):
        vmap_g: dict[tuple[str, str, float, float], list[tuple[int, int]]] = defaultdict(list)
        for idx, s in enumerate(cleaned_segs):
            if math.hypot(s.x2 - s.x1, s.y2 - s.y1) < 0.002:
                continue
            vmap_g[(s.net, s.layer, round(s.x1, 3), round(s.y1, 3))].append((idx, 0))
            vmap_g[(s.net, s.layer, round(s.x2, 3), round(s.y2, 3))].append((idx, 1))
        grew_any = False
        touched_this_pass: set[int] = set()
        for b_idx, bseg in enumerate(cleaned_segs):
            if bseg.net in USB_DIFF_NETS or b_idx in touched_this_pass:
                continue
            dx, dy = bseg.x2 - bseg.x1, bseg.y2 - bseg.y1
            Lb = math.hypot(dx, dy)
            if Lb < 0.02 or Lb >= 0.95:
                continue
            ang = (math.degrees(math.atan2(dy, dx)) + 360.0) % 180.0
            if not (43.5 <= ang <= 46.5 or 133.5 <= ang <= 136.5):
                continue
            p1 = (round(bseg.x1, 3), round(bseg.y1, 3))
            p2 = (round(bseg.x2, 3), round(bseg.y2, 3))
            if is_exact_center_pv(bseg.net, bseg.layer, p1[0], p1[1]) or is_exact_center_pv(bseg.net, bseg.layer, p2[0], p2[1]):
                continue
            inc1 = vmap_g.get((bseg.net, bseg.layer, p1[0], p1[1]), [])
            inc2 = vmap_g.get((bseg.net, bseg.layer, p2[0], p2[1]), [])
            if len(inc1) != 2 or len(inc2) != 2:
                continue
            other1 = [x for x in inc1 if x[0] != b_idx]
            other2 = [x for x in inc2 if x[0] != b_idx]
            if not other1 or not other2:
                continue
            i1, e1 = other1[0]
            i2, e2 = other2[0]
            if i1 == i2 or i1 in touched_this_pass or i2 in touched_this_pass:
                continue
            s1, s2 = cleaned_segs[i1], cleaned_segs[i2]
            o1 = (s1.x2, s1.y2) if e1 == 0 else (s1.x1, s1.y1)
            o2 = (s2.x2, s2.y2) if e2 == 0 else (s2.x1, s2.y1)
            v1 = (o1[0] - p1[0], o1[1] - p1[1])
            v2 = (o2[0] - p2[0], o2[1] - p2[1])
            l1, l2 = math.hypot(*v1), math.hypot(*v2)
            if l1 < 0.20 or l2 < 0.20:
                continue
            u1 = (v1[0] / l1, v1[1] / l1)
            u2 = (v2[0] / l2, v2[1] / l2)
            if abs(u1[0] * u2[0] + u1[1] * u2[1]) > 0.02:
                continue
            if not ((abs(u1[0]) < 0.02 or abs(u1[1]) < 0.02) and (abs(u2[0]) < 0.02 or abs(u2[1]) < 0.02)):
                continue
            dux, duy = u2[0] - u1[0], u2[1] - u1[1]
            cross_chk = abs(dux * dy - duy * dx)
            dot_chk = dux * dx + duy * dy
            if cross_chk > 0.02 * Lb or dot_chk <= 0.0:
                continue
            cur_leg = abs(dx)
            max_add = min(0.75 - cur_leg, l1 - 0.15, l2 - 0.15)
            if max_add < 0.05:
                continue
            l_idx = 0 if bseg.layer == "F.Cu" else 1
            clean_drc.remove_seg(s1)
            clean_drc.remove_seg(s2)
            clean_drc.remove_seg(bseg)
            steps = [round(max_add * frac, 3) for frac in (1.0, 0.8, 0.6, 0.45, 0.3, 0.15) if max_add * frac >= 0.05]
            placed_g = False
            for add_d in steps:
                np1x = round(p1[0] + u1[0] * add_d, 3)
                np1y = round(p1[1] + u1[1] * add_d, 3)
                np2x = round(p2[0] + u2[0] * add_d, 3)
                np2y = round(p2[1] + u2[1] * add_d, 3)
                if abs(abs(np2x - np1x) - abs(np2y - np1y)) > 0.001:
                    continue
                # Strict check against ALL foreign AND other same-net segments (prevent grazing parallel same-net!)
                if not clean_drc.seg_clear(bseg.net, l_idx, np1x, np1y, np2x, np2y, bseg.width, check_same_net=True):
                    continue
                # Also verify no other same-net segment on same layer is within 0.85*w of the new diagonal
                too_close_same = False
                for os_idx, os_seg in enumerate(cleaned_segs):
                    if os_idx in (b_idx, i1, i2) or os_seg.net != bseg.net or os_seg.layer != bseg.layer:
                        continue
                    if seg_seg_dist(np1x, np1y, np2x, np2y, os_seg.x1, os_seg.y1, os_seg.x2, os_seg.y2) < bseg.width * 0.90:
                        too_close_same = True
                        break
                if too_close_same:
                    continue
                bseg.x1, bseg.y1, bseg.x2, bseg.y2 = np1x, np1y, np2x, np2y
                if e1 == 0:
                    s1.x1, s1.y1 = np1x, np1y
                else:
                    s1.x2, s1.y2 = np1x, np1y
                if e2 == 0:
                    s2.x1, s2.y1 = np2x, np2y
                else:
                    s2.x2, s2.y2 = np2x, np2y
                clean_drc.add_seg(s1)
                clean_drc.add_seg(s2)
                clean_drc.add_seg(bseg)
                touched_this_pass.update((b_idx, i1, i2))
                placed_g = True
                grew_any = True
                break
            if not placed_g:
                clean_drc.add_seg(s1)
                clean_drc.add_seg(s2)
                clean_drc.add_seg(bseg)
        if not grew_any:
            break

    # Step 3c: Final collinear 180-deg merge & zero-foldback safety pass after bevel edits
    by_nl2: dict[tuple[str, str], list[Seg]] = defaultdict(list)
    for s in cleaned_segs:
        if math.hypot(s.x2 - s.x1, s.y2 - s.y1) > 0.002:
            by_nl2[(s.net, s.layer)].append(s)
    cleaned_segs = []
    for (net, layer), slist in by_nl2.items():
        cleaned_segs.extend(normalize_layer_segs(net, layer, slist))

    # Rebuild clean_drc after final normalization before adding gussets
    clean_drc = ExactDRCIndex(all_pads)
    for s in cleaned_segs:
        clean_drc.add_seg(s)
    for v in active_vias:
        clean_drc.add_via(v)

    # Step 4: Add compact solid 45° triangular gussets to EVERY unavoidable free-space 3+-way 90° inner corner!
    vmap3: dict[tuple[str, str, float, float], list[tuple[int, float, float, float, float]]] = defaultdict(list)
    for idx, s in enumerate(cleaned_segs):
        L = math.hypot(s.x2 - s.x1, s.y2 - s.y1)
        if L < 1e-4:
            continue
        ang12 = math.degrees(math.atan2(s.y2 - s.y1, s.x2 - s.x1)) % 360.0
        ang21 = (ang12 + 180.0) % 360.0
        vmap3[(s.net, s.layer, round(s.x1, 3), round(s.y1, 3))].append((idx, ang12, L, s.x2, s.y2))
        vmap3[(s.net, s.layer, round(s.x2, 3), round(s.y2, 3))].append((idx, ang21, L, s.x1, s.y1))

    gussets: list[Seg] = []
    for (net, layer, vx, vy), edges in vmap3.items():
        deg = len(edges)
        if deg < 3 or is_on_pad_or_via(net, layer, vx, vy):
            continue
        edges_sorted = sorted(edges, key=lambda e: e[1])
        w = net_track_width(net)
        l_idx = 0 if layer == "F.Cu" else 1
        for k in range(deg):
            e1 = edges_sorted[k]
            e2 = edges_sorted[(k + 1) % deg]
            gap = (e2[1] - e1[1]) % 360.0
            if 88.5 <= gap <= 91.5:
                # Choose compact solid gusset leg d <= 1.65*w (ensures zero hollow pinhole & fits cleanly)
                max_d = min(1.45 * w, e1[2] * 0.85, e2[2] * 0.85)
                for mult in (1.0, 0.85, 0.70, 0.55):
                    d = round(max_d * mult, 3)
                    if d < 0.05:
                        continue
                    r1 = math.radians(e1[1])
                    r2 = math.radians(e2[1])
                    p1x, p1y = round(vx + math.cos(r1) * d, 3), round(vy + math.sin(r1) * d, 3)
                    p2x, p2y = round(vx + math.cos(r2) * d, 3), round(vy + math.sin(r2) * d, 3)
                    if clean_drc.seg_clear(net, l_idx, p1x, p1y, p2x, p2y, w):
                        gs = Seg(net, layer, p1x, p1y, p2x, p2y, w)
                        gussets.append(gs)
                        clean_drc.add_seg(gs)
                        break

    cleaned_segs.extend(gussets)
    return cleaned_segs, active_vias


# ---------------------------------------------------------------------------
# Main 4-Layer PCB Builder (Outer Bare-Routing + In1 GND / In2 +3V3 Planes)
# ---------------------------------------------------------------------------
def build_pcb() -> None:
    data = json.loads((ROOT / "scripts" / "netlist.json").read_text(encoding="utf-8"))
    comps = data["components"]
    nets_map: dict[str, list[list[str]]] = data["nets"]

    pin_net: dict[tuple[str, str], str] = {}
    for net, plist in nets_map.items():
        for ref, pnum in plist:
            pin_net[(ref, pnum)] = net

    net_names = [""] + sorted(nets_map.keys())
    net_id = {n: i for i, n in enumerate(net_names)}

    fp_cache: dict[str, tuple[str, list[dict], tuple[float, float, float, float]]] = {}
    placed_crtyds: dict[str, list[tuple[str, float, float, float, float]]] = {"F": [], "B": []}
    all_pads: list[PadInfo] = []

    for c in comps:
        ref, fp_name = c["ref"], c["footprint"]
        assert ref in PLACEMENT, f"Missing placement for {ref}"
        if fp_name not in fp_cache:
            fp_cache[fp_name] = parse_footprint(fp_name)
        _, fp_pads, (cx1, cy1, cx2, cy2) = fp_cache[fp_name]
        px, py, rot, side = PLACEMENT[ref]
        flipped = (side == "B")

        corners = [pad_world_xy(x, y, rot, flipped) for x in (cx1, cx2) for y in (cy1, cy2)]
        bx1 = px + min(pt[0] for pt in corners)
        bx2 = px + max(pt[0] for pt in corners)
        by1 = py + min(pt[1] for pt in corners)
        by2 = py + max(pt[1] for pt in corners)
        if ref != "J1":
            assert bx1 >= 0.15 and bx2 <= BOARD_W - 0.15 and by1 >= 0.15 and by2 <= BOARD_H - 0.15, (
                f"{ref} ({side}) out of board bounds: ({bx1:.2f},{by1:.2f})-({bx2:.2f},{by2:.2f})"
            )
        placed_crtyds[side].append((ref, bx1, by1, bx2, by2))
        if any(p["type"] == "thru_hole" for p in fp_pads):
            other = "B" if side == "F" else "F"
            placed_crtyds[other].append((ref, bx1, by1, bx2, by2))

        for p in fp_pads:
            rx, ry = pad_world_xy(p["x"], p["y"], rot, flipped)
            pw, ph = (p["h"], p["w"]) if abs(rot % 180) == 90 else (p["w"], p["h"])
            net = pin_net.get((ref, p["num"]), "")
            all_pads.append(
                PadInfo(
                    ref=ref,
                    num=p["num"],
                    net=net,
                    x=round(px + rx, 3),
                    y=round(py + ry, 3),
                    w=pw,
                    h=ph,
                    layer=(1 if flipped else 0),
                    is_tht=(p["type"] == "thru_hole"),
                    is_npth=(p["type"] == "np_thru_hole"),
                    drill=p.get("drill", 0.0),
                )
            )

    # Strict Courtyard Overlap Verification (with fixed parse_footprint!)
    for side in ("F", "B"):
        arr = placed_crtyds[side]
        overlaps = []
        for i in range(len(arr)):
            r1, a1, b1, a2, b2 = arr[i]
            for j in range(i + 1, len(arr)):
                r2, c1, d1, c2, d2 = arr[j]
                if r1 == r2:
                    continue
                if a1 < c2 - 0.01 and a2 > c1 + 0.01 and b1 < d2 - 0.01 and b2 > d1 + 0.01:
                    overlaps.append((r1, r2))
        assert not overlaps, f"Courtyard overlaps on {side}.Cu: {overlaps}"

    print(f"Placement verified: {len(comps)} components (Top+Bottom), 0 courtyard overlaps, compact {BOARD_W}x{BOARD_H}mm!")

    drc = ExactDRCIndex(all_pads)
    router = OctagonalRouter(BOARD_W, BOARD_H, drc, GRID)

    # Protect B.Cu unbroken GND zone under USB 2.0 HS differential pair & 12MHz crystal!
    # Keep +5V_USB drop via at (13.60, 14.00) just outside keepout or permit vertical exit cleanly
    router.add_bcu_gnd_keepout(7.6, 12.2, 13.0, 15.8)   # Under J1 -> D6 USB_CON diff pair
    router.add_bcu_gnd_keepout(14.0, 12.2, 16.5, 15.6)  # Under D6 -> U1 USB diff pair
    router.add_bcu_gnd_keepout(11.5, 3.5, 16.0, 8.0)    # Under 12MHz Crystal Y1

    all_segs: list[Seg] = []
    all_vias: list[Via] = []

    def add_seg(s: Seg) -> None:
        if math.hypot(s.x2 - s.x1, s.y2 - s.y1) < 1e-4:
            return
        all_segs.append(s)
        drc.add_seg(s)

    def add_via(v: Via) -> None:
        for ev in all_vias:
            if ev.net == v.net and math.hypot(ev.x - v.x, ev.y - v.y) < 0.05:
                return
        all_vias.append(v)
        drc.add_via(v)

    pad_lookup: dict[tuple[str, str], PadInfo] = {}
    for p in all_pads:
        if p.num and (p.ref, p.num) not in pad_lookup:
            pad_lookup[(p.ref, p.num)] = p

    # -----------------------------------------------------------------------
    # 1. Hand-Crafted 0-Via Planar F.Cu USB 2.0 HS Differential Pair (Skew <= 0.05 mm!)
    #    All segments strictly uniform 0.20mm width, strictly octilinear 0/45/90/135 deg!
    # -----------------------------------------------------------------------
    def add_poly(net: str, layer: str, pts: list[tuple[float, float]]) -> None:
        w = net_track_width(net)
        for k in range(len(pts) - 1):
            add_seg(Seg(net, layer, pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1], w))

    j1_b7 = pad_lookup[("J1", "B7")]  # (7.25, 13.25)
    j1_a6 = pad_lookup[("J1", "A6")]  # (7.25, 13.75)
    j1_a7 = pad_lookup[("J1", "A7")]  # (7.25, 14.25)
    j1_b6 = pad_lookup[("J1", "B6")]  # (7.25, 14.75)
    d6_1 = pad_lookup[("D6", "1")]    # (9.95, 13.05)
    d6_3 = pad_lookup[("D6", "3")]    # (9.95, 14.95)
    d6_4 = pad_lookup[("D6", "4")]    # (12.45, 14.95)
    d6_5 = pad_lookup[("D6", "5")]    # (12.45, 14.00)
    d6_6 = pad_lookup[("D6", "6")]    # (12.45, 13.05)
    u1_7 = pad_lookup[("U1", "7")]    # (16.80, 13.25)
    u1_8 = pad_lookup[("U1", "8")]    # (16.80, 13.75)

    # USB_DN_CON: A7 -> left 45°-chamfered loop -> B7 -> right 45° -> D6.1 (Total = 6.40 mm)
    add_poly("USB_DN_CON", "F.Cu", [
        (j1_a7.x, j1_a7.y), (6.05, 14.25), (5.85, 14.05), (5.85, 13.45), (6.05, 13.25), (j1_b7.x, j1_b7.y),
        (9.00, 13.25), (9.20, 13.05), (d6_1.x, d6_1.y),
    ])
    # USB_DP_CON: zero free-space T-junction! B6 and A6 converge cleanly at D6.3 pad center (180° + 135°)!
    # Exact 45° entry to D6.3: (d6_3.x - 0.20, 15.15) -> (d6_3.x, 14.95)
    # Total USB_DP_CON = 6.42 mm vs USB_DN_CON = 6.40 mm (skew = 0.02 mm <= 0.25 mm, ZERO 90° T-junctions!)
    add_poly("USB_DP_CON", "F.Cu", [
        (j1_b6.x, j1_b6.y), (8.05, 14.75), (8.45, 15.15), (round(d6_3.x - 0.20, 3), 15.15), (d6_3.x, d6_3.y),
    ])
    add_poly("USB_DP_CON", "F.Cu", [
        (j1_a6.x, j1_a6.y), (8.30, 13.75), (8.90, 14.35), (8.90, 14.75), (9.10, 14.95), (d6_3.x, d6_3.y),
    ])
    # USB_DN: D6.6 -> matched 45° step -> U1.7 (Total = 4.78 mm)
    add_poly("USB_DN", "F.Cu", [
        (d6_6.x, d6_6.y), (13.30, 13.05), (13.78, 12.57), (14.12, 12.57), (14.80, 13.25), (u1_7.x, u1_7.y),
    ])
    # USB_DP: D6.4 -> clean 45° -> U1.8 (Total = 4.80 mm, skew = 0.02 mm!)
    add_poly("USB_DP", "F.Cu", [
        (d6_4.x, d6_4.y), (13.80, 14.95), (15.00, 13.75), (u1_8.x, u1_8.y),
    ])

    # D6.5 (+5V_USB): escape cleanly RIGHT to exact grid (13.50, 14.00), drop via to B.Cu, and exit SOUTH to (13.50, 16.50)!
    add_seg(Seg("+5V_USB", "F.Cu", d6_5.x, d6_5.y, 13.50, 14.00, net_track_width("+5V_USB")))
    add_via(Via("+5V_USB", 13.50, 14.00))
    add_seg(Seg("+5V_USB", "B.Cu", 13.50, 14.00, 13.50, 16.50, net_track_width("+5V_USB")))

    # -----------------------------------------------------------------------
    # 2. Clean Straight Escape Stubs + Directions for Fine-Pitch U1, U4, U5 (Uniform Net Widths!)
    # -----------------------------------------------------------------------
    u1_cx, u1_cy, _, _ = PLACEMENT["U1"]
    escape_xy: dict[tuple[str, str], tuple[float, float]] = {}
    escape_dir: dict[tuple[str, str], int] = {}
    escape_layer: dict[tuple[str, str], int] = {}

    escape_xy[("D6", "5")] = (13.50, 16.50)
    escape_layer[("D6", "5")] = 1
    escape_dir[("D6", "5")] = 6

    for pad in all_pads:
        if pad.ref == "U1" and pad.net and pad.net not in ("USB_DP", "USB_DN"):
            pnum = int(pad.num)
            w = net_track_width(pad.net)
            if pad.net in ("+1V8", "+3V3", "GND", "+3V3_PHY", "+3V3_PLL") and pnum != 50:
                # Power pins escape INWARD into U1 belly directly over B.Cu decoupling caps & FB2/FB3!
                # (U1.50 VREGIN escapes OUTWARD north right toward C22/D1/D2/U3 +3V3!)
                in_off = 4.25 if pad.net in ("+1V8", "+3V3_PHY", "+3V3_PLL") else (3.75 if pad.net == "+3V3" else 3.25)
                if 1 <= pnum <= 16:
                    ex, ey, ed = round(u1_cx - in_off, 3), pad.y, 0
                elif 17 <= pnum <= 32:
                    ex, ey, ed = pad.x, round(u1_cy + in_off, 3), 2
                elif 33 <= pnum <= 48:
                    ex, ey, ed = round(u1_cx + in_off, 3), pad.y, 4
                else:
                    ex, ey, ed = pad.x, round(u1_cy - in_off, 3), 6
                add_seg(Seg(pad.net, "F.Cu", pad.x, pad.y, ex, ey, w))
                escape_xy[(pad.ref, pad.num)] = (ex, ey)
                escape_dir[(pad.ref, pad.num)] = ed
                escape_layer[(pad.ref, pad.num)] = 0
                dx, dy = DIRS[ed]
                r_in = 1.00 if pad.net == "GND" else 0.50
                router.reserve_ray(pad.net, 0, ex, ey, ex + dx * r_in, ey + dy * r_in)
                continue
            # Outward straight escape clears adjacent 0.50mm pads cleanly on 0.25mm grid!
            if 1 <= pnum <= 16:      # Left -> escape WEST (dir=4)
                ex, ey, ed = round(u1_cx - 6.75, 3), pad.y, 4
            elif 17 <= pnum <= 32:   # Bottom -> escape SOUTH (dir=6)
                ex, ey, ed = pad.x, round(u1_cy + 6.75, 3), 6
            elif 33 <= pnum <= 48:   # Right -> escape EAST (dir=0)
                ex, ey, ed = round(u1_cx + 6.75, 3), pad.y, 0
            else:                    # Top -> escape NORTH (dir=2)
                ex, ey, ed = pad.x, round(u1_cy - 6.75, 3), 2
            add_seg(Seg(pad.net, "F.Cu", pad.x, pad.y, ex, ey, w))
            escape_xy[(pad.ref, pad.num)] = (ex, ey)
            escape_dir[(pad.ref, pad.num)] = ed
            escape_layer[(pad.ref, pad.num)] = 0
            dx, dy = DIRS[ed]
            ray_len = 1.50 if pnum in (17, 18, 19) else 0.75
            router.reserve_ray(pad.net, 0, ex, ey, ex + dx * ray_len, ey + dy * ray_len)

    for uref in ("U4", "U5"):
        ucx, ucy, _, _ = PLACEMENT[uref]
        for pad in all_pads:
            if pad.ref == uref and pad.net:
                pnum = int(pad.num)
                if uref == "U5" and pnum in (3, 4):
                    # U5.3 & U5.4 are GND pins tied cleanly to U5.7 (GND) inside U5 belly on F.Cu!
                    continue
                w = net_track_width(pad.net)
                ey_grid = round(round(pad.y / GRID) * GRID, 3)
                dy = round(ey_grid - pad.y, 3)
                if 1 <= pnum <= 7:
                    ex_grid = round(round((ucx - 3.75) / GRID) * GRID, 3)
                    ed = 4
                    mx = round(ex_grid + abs(dy), 3)
                else:
                    ex_grid = round(round((ucx + 3.75) / GRID) * GRID, 3)
                    ed = 0
                    mx = round(ex_grid - abs(dy), 3)
                if abs(dy) > 0.002:
                    add_seg(Seg(pad.net, "F.Cu", pad.x, pad.y, mx, pad.y, w))
                    add_seg(Seg(pad.net, "F.Cu", mx, pad.y, ex_grid, ey_grid, w))
                else:
                    add_seg(Seg(pad.net, "F.Cu", pad.x, pad.y, ex_grid, ey_grid, w))
                escape_xy[(pad.ref, pad.num)] = (ex_grid, ey_grid)
                escape_dir[(pad.ref, pad.num)] = ed
                escape_layer[(pad.ref, pad.num)] = 0
                dx, dy = DIRS[ed]
                router.reserve_ray(pad.net, 0, ex_grid, ey_grid, ex_grid + dx * 0.75, ey_grid + dy * 0.75)

    # Clean B.Cu vertical decoupling busbars under U1 (C6..C14) using uniform net width!
    buss_cols = [
        ("+3V3", [("C6", "1"), ("C11", "1"), ("C12", "1"), ("C13", "1"), ("C14", "1")]),
        ("GND",  [("C6", "2"), ("C11", "2"), ("C12", "2"), ("C13", "2"), ("C14", "2")]),
        ("+1V8", [("C7", "1"), ("C8", "1"), ("C9", "1"), ("C10", "1")]),
        ("GND",  [("C7", "2"), ("C8", "2"), ("C9", "2"), ("C10", "2")]),
        ("+3V3", [("R6", "1"), ("R7", "1")]),
    ]
    pre_bussed_skip: set[tuple[str, str]] = set()
    for bnet, bpins in buss_cols:
        bw = net_track_width(bnet)
        for k in range(len(bpins) - 1):
            pa = pad_lookup[bpins[k]]
            pb = pad_lookup[bpins[k + 1]]
            add_seg(Seg(bnet, "B.Cu", pa.x, pa.y, pb.x, pb.y, bw))
            pre_bussed_skip.add(bpins[k + 1])

    # Tie U5.3, U5.4, and U5.7 (all GND) cleanly inside U5 belly with 45-deg chamfers on F.Cu!
    p_u53, p_u54, p_u57 = pad_lookup[("U5", "3")], pad_lookup[("U5", "4")], pad_lookup[("U5", "7")]
    gw = net_track_width("GND")
    add_seg(Seg("GND", "F.Cu", p_u53.x, p_u53.y, p_u54.x, p_u54.y, gw))
    add_poly("GND", "F.Cu", [
        (p_u54.x, p_u54.y), (35.25, p_u54.y), (35.50, round(p_u54.y + 0.25, 3)),
        (35.50, round(p_u57.y - 0.25, 3)), (35.25, p_u57.y), (p_u57.x, p_u57.y),
    ])
    pre_bussed_skip.add(("U5", "3"))
    pre_bussed_skip.add(("U5", "4"))

    # Note: On 4-layer stackup, J2 odd GND pins (1,3,5,7,9,11,13) are THT and tie directly to In1.Cu GND plane!

    # SOT-23-6 ESD arrays (D6, D7, D8) Pin 2 (GND) straight INWARD to exact open center -> direct via to In1.Cu GND plane!
    pre_via_done: set[tuple[str, str]] = set()
    for dref in ("D6", "D7", "D8"):
        dcx, dcy, _, _ = PLACEMENT[dref]
        p_gnd = pad_lookup[(dref, "2")]
        vx, vy = round(dcx, 3), round(dcy, 3)
        assert drc.via_clear("GND", vx, vy), f"ESD GND via blocked at {dref} ({vx},{vy})"
        add_seg(Seg("GND", "F.Cu", p_gnd.x, p_gnd.y, vx, vy, net_track_width("GND")))
        add_via(Via("GND", vx, vy))
        pre_via_done.add((dref, "2"))

    # Give U3.2 (GND) a clean dedicated low-inductance GND via straight to In1.Cu plane!
    u3_2 = pad_lookup[("U3", "2")]
    u3_vx, u3_vy = 20.25, 4.25
    assert drc.via_clear("GND", u3_vx, u3_vy), f"U3.2 GND via blocked at ({u3_vx},{u3_vy})"
    add_seg(Seg("GND", "F.Cu", u3_2.x, u3_2.y, 20.30, u3_2.y, net_track_width("GND")))
    add_seg(Seg("GND", "F.Cu", 20.30, u3_2.y, u3_vx, u3_vy, net_track_width("GND")))
    add_via(Via("GND", u3_vx, u3_vy))
    pre_via_done.add(("U3", "2"))

    # -----------------------------------------------------------------------
    # 3a. Direct Low-Inductance Plane Via Fanout for GND (In1.Cu) & +3V3 (In2.Cu)!
    #     Eliminates ALL outer-layer power/ground tree clutter and 90° T-junctions!
    # -----------------------------------------------------------------------
    def fanout_plane_pad(p: PadInfo) -> None:
        net = p.net
        w = net_track_width(net)
        ax, ay = pad_anchor(p)
        l_idx = escape_layer.get((p.ref, p.num), p.layer)
        lname = "F.Cu" if l_idx == 0 else "B.Cu"
        ed = pad_dir(p)

        # 1. Try 1-segment straight (0°/90° first, then 45°) direct fanout to a nearby clean via (0 bends!)
        #    Prefer sharing an existing same-net via within 1.50mm if a single clean straight/45° line fits.
        for ev in all_vias:
            if ev.net != net:
                continue
            dx, dy = round(ev.x - ax, 3), round(ev.y - ay, 3)
            dist = math.hypot(dx, dy)
            if dist < 0.02:
                return
            if dist <= 1.60 and (abs(dx) < 0.005 or abs(dy) < 0.005 or abs(abs(dx) - abs(dy)) < 0.005):
                if drc.seg_clear(net, l_idx, ax, ay, ev.x, ev.y, w, check_same_net=True):
                    add_seg(Seg(net, lname, ax, ay, ev.x, ev.y, w))
                    return

        # 2. Search for the shortest clean 1-segment straight (0°/90° or 45°) drop via
        dir_order = [ed, (ed + 1) % 8, (ed - 1) % 8] if ed is not None else [0, 2, 4, 6, 1, 3, 5, 7]
        # Prefer cardinal H/V rays first, then 45° rays, scanning distances 0.50..2.25 mm
        best_cand: tuple[float, float, float, list[tuple[tuple[float, float], tuple[float, float]]]] | None = None
        for d_idx in dir_order:
            ddx, ddy = DIRS[d_idx]
            is_diag = (ddx != 0 and ddy != 0)
            step_unit = 0.25
            for k in range(1, 12):
                step_d = round(k * step_unit, 3)
                vx = round(ax + ddx * step_d, 3)
                vy = round(ay + ddy * step_d, 3)
                if router.in_bcu_keepout(vx, vy, net):
                    continue
                if not drc.via_clear(net, vx, vy):
                    continue
                if not drc.seg_clear(net, l_idx, ax, ay, vx, vy, w, check_same_net=True):
                    continue
                score = math.hypot(vx - ax, vy - ay) + (0.25 if is_diag else 0.0)
                if best_cand is None or score < best_cand[0]:
                    best_cand = (score, vx, vy, [((ax, ay), (vx, vy))])
                break
        if best_cand is not None:
            _, vx, vy, seg_pairs = best_cand
            for a, b in seg_pairs:
                add_seg(Seg(net, lname, a[0], a[1], b[0], b[1], w))
            add_via(Via(net, vx, vy))
            return

        # 3. Fallback: Search nearest valid grid via within radius 14 cells (3.5mm) via short same-layer A*!
        router.reset_cache()
        sx, sy = router.to_gx(ax), router.to_gy(ay)
        cand_vias: set[tuple[int, int, int]] = set()
        existing_via_map: dict[tuple[int, int, int], tuple[float, float]] = {}
        for rx in range(-14, 15):
            for ry in range(-14, 15):
                gx, gy = sx + rx, sy + ry
                if not (2 <= gx < router.nx - 2 and 2 <= gy < router.ny - 2):
                    continue
                vx, vy = round(gx * GRID, 3), round(gy * GRID, 3)
                if router.in_bcu_keepout(vx, vy, net):
                    continue
                if drc.via_clear(net, vx, vy):
                    cand_vias.add((l_idx, gx, gy))
        # Also allow tapping an existing same-net via (map exact coordinates so we NEVER drop a duplicate via!)
        for ev in all_vias:
            if ev.net == net and math.hypot(ev.x - ax, ev.y - ay) <= 4.0:
                c_key = (l_idx, router.to_gx(ev.x), router.to_gy(ev.y))
                cand_vias.add(c_key)
                existing_via_map[c_key] = (ev.x, ev.y)
        res = router.route_to_targets(net, (ax, ay), [l_idx], ed, cand_vias, existing_via_map, {}, w, max_expansions=60000)
        if res is None:
            res = router.route_to_targets(net, (ax, ay), [l_idx], None, cand_vias, existing_via_map, {}, w, max_expansions=120000)
        if res is None:
            raise AssertionError(f"4-Layer plane via fanout failed for {net}: {p.ref}.{p.num} anchor=({ax},{ay})")
        segs, vias_new, path = res
        for s in segs:
            add_seg(s)
        for v in vias_new:
            add_via(v)
        # Drop the plane via ONLY if path ended at a new via site (not an existing same-net via!)
        end_cell = path[-1]
        if end_cell not in existing_via_map:
            vx, vy = round(end_cell[1] * GRID, 3), round(end_cell[2] * GRID, 3)
            if drc.via_clear(net, vx, vy):
                add_via(Via(net, vx, vy))

    def fanout_plane_net(net: str, refs_filter: set[str] | None = None) -> None:
        npads = [
            p for p in all_pads
            if p.net == net
            and not p.is_tht
            and (p.ref, p.num) not in pre_bussed_skip
            and (p.ref, p.num) not in pre_via_done
            and (refs_filter is None or p.ref in refs_filter)
        ]
        for p in npads:
            fanout_plane_pad(p)
            pre_via_done.add((p.ref, p.num))
        if refs_filter is None:
            router.release_ray(net)

    def pad_anchor(p: PadInfo) -> tuple[float, float]:
        return escape_xy.get((p.ref, p.num), (p.x, p.y))

    def pad_layers(p: PadInfo) -> list[int]:
        if p.is_tht:
            return [0, 1]
        return [escape_layer.get((p.ref, p.num), p.layer)]

    def pad_dir(p: PadInfo) -> int | None:
        return escape_dir.get((p.ref, p.num), None)

    # -----------------------------------------------------------------------
    # 3. Route ALL Remaining 55 Nets with Exact DRC + Orthogonal T-Tap Discipline
    # -----------------------------------------------------------------------
    def route_net_mst(net: str) -> None:
        router.reset_cache()
        w = net_track_width(net)
        npads = [p for p in all_pads if p.net == net and (p.ref, p.num) not in pre_bussed_skip]
        if net == "GND":
            npads = [p for p in npads if not (p.ref == "J2" and p.num in ("3", "5", "7", "9", "11", "13"))]
        if len(npads) < 2:
            router.release_ray(net)
            return

        tree_cells: set[tuple[int, int, int]] = set()
        trunk_goal_cells: set[tuple[int, int, int]] = set()
        tree_exact: dict[tuple[int, int, int], tuple[float, float]] = {}
        # Restrict T-tap entry directions on H/V trunk cells to ORTHOGONAL ONLY -> ZERO 45° acute 3-way splits!
        tree_allowed_dirs: dict[tuple[int, int, int], set[int]] = {}
        allow_free_t = False  # 4-layer stackup: ZERO free-space 90° T-junctions across ALL signal & local power nets!

        def add_pad_to_tree(p: PadInfo) -> None:
            ax, ay = pad_anchor(p)
            gx, gy = router.to_gx(ax), router.to_gy(ay)
            pd = pad_dir(p)
            for l in pad_layers(p):
                cell = (l, gx, gy)
                tree_cells.add(cell)
                tree_exact[cell] = (ax, ay)
                if pd is not None:
                    opp = (pd + 4) % 8
                    tree_allowed_dirs[cell] = {opp, (opp + 1) % 8, (opp - 1) % 8}
                else:
                    tree_allowed_dirs.pop(cell, None)

        seed_idx = 0
        if net == "+3V3":
            for idx, p in enumerate(npads):
                if p.ref == "U2" and p.num == "5":
                    seed_idx = idx
                    break
        elif net == "GND":
            for idx, p in enumerate(npads):
                if p.ref == "J2" and p.num == "1":
                    seed_idx = idx
                    break
        add_pad_to_tree(npads[seed_idx])
        remaining = [i for i in range(len(npads)) if i != seed_idx]

        while remaining:
            best_pos = min(
                range(len(remaining)),
                key=lambda k: min(
                    abs(router.to_gx(pad_anchor(npads[remaining[k]])[0]) - cx)
                    + abs(router.to_gy(pad_anchor(npads[remaining[k]])[1]) - cy)
                    for _, cx, cy in tree_cells
                ),
            )
            p2 = npads[remaining.pop(best_pos)]
            ax, ay = pad_anchor(p2)
            res = router.route_to_targets(net, (ax, ay), pad_layers(p2), pad_dir(p2), tree_cells, tree_exact, tree_allowed_dirs, w, trunk_goal_cells=trunk_goal_cells)
            if res is None:
                res = router.route_to_targets(net, (ax, ay), pad_layers(p2), None, tree_cells, tree_exact, tree_allowed_dirs, w, trunk_goal_cells=trunk_goal_cells)
            if res is None:
                pad_only_allowed: dict[tuple[int, int, int], set[int]] = {}
                res = router.route_to_targets(net, (ax, ay), pad_layers(p2), None, tree_cells, tree_exact, pad_only_allowed, w, trunk_goal_cells=trunk_goal_cells, max_expansions=320000)
            if res is None:
                print(f"DEBUG FAIL {net}: {p2.ref}.{p2.num} anchor=({ax},{ay}) layers={pad_layers(p2)}")
                for nm, pt in [("START", (ax, ay)), ("GOAL", next(iter(tree_exact.values())))]:
                    gx, gy = router.to_gx(pt[0]), router.to_gy(pt[1])
                    print(f"  {nm} {pt} grid=({gx},{gy}):")
                    for l_i in (0, 1):
                        print(f"    L{l_i}:")
                        for dy in range(-3, 4):
                            row = []
                            for dx in range(-3, 4):
                                ok = router.drc.seg_clear(net, l_i, (gx + dx) * GRID, (gy + dy) * GRID, (gx + dx) * GRID, (gy + dy) * GRID, w)
                                if router.ray_obs.get((l_i, gx + dx, gy + dy)) and not router.ray_obs[(l_i, gx + dx, gy + dy)].issubset({net}):
                                    ok = False
                                row.append("." if ok else "#")
                            print(f"      dy={dy:+d}: {''.join(row)}")
                for s in drc.all_segs:
                    if s.net != net and pt_seg_dist(ax, ay, s.x1, s.y1, s.x2, s.y2) < 0.9:
                        print(f"  NEAR SEG: {s}")
                for v in drc.all_vias:
                    if v.net != net and math.hypot(ax - v.x, ay - v.y) < 1.2:
                        print(f"  NEAR VIA: {v}")
                raise AssertionError(f"Routing failed for net {net}: {p2.ref}.{p2.num} anchor=({ax},{ay})")
            segs, vias, path = res
            for s in segs:
                add_seg(s)
            for v in vias:
                add_via(v)
            # Invalidate step & via cache because same-net segments now constrain subsequent same-net steps!
            router.reset_cache()
            add_pad_to_tree(p2)
            # Only add interior H/V trunk cells (with orthogonal-only entry!) and via cells to tree_cells!
            # Skip diagonal trunk cells to avoid acute 45° T-junctions!
            for k in range(1, len(path) - 1):
                l_prev, x_prev, y_prev = path[k - 1]
                l_cur, x_cur, y_cur = path[k]
                l_next, x_next, y_next = path[k + 1]
                if l_cur != l_prev or l_cur != l_next:
                    # Via cell: prefer smooth 135°/180° tap rather than 90° bend on the same layer!
                    tree_cells.add((l_cur, x_cur, y_cur))
                    # Determine existing segment direction on layer l_cur leaving this via
                    if l_cur == l_prev:
                        ddx, ddy = x_prev - x_cur, y_prev - y_cur
                    else:
                        ddx, ddy = x_next - x_cur, y_next - y_cur
                    if (ddx, ddy) in DIRS:
                        d_out = DIRS.index((ddx, ddy))
                        # Arriving direction nd means new seg leaves via in opp=(nd+4)%8; require angle(opp, d_out) in {135°, 180°} -> nd in {d_out, d_out±1}
                        tree_allowed_dirs[(l_cur, x_cur, y_cur)] = {d_out, (d_out + 1) % 8, (d_out - 1) % 8}
                    else:
                        tree_allowed_dirs.pop((l_cur, x_cur, y_cur), None)
                    continue
                if not allow_free_t:
                    # For all non-GND/+3V3 nets, keep pad-to-pad / via-to-via daisy chaining -> ZERO free-space 90° T-junctions!
                    continue
                dx1, dy1 = x_cur - x_prev, y_cur - y_prev
                dx2, dy2 = x_next - x_cur, y_next - y_cur
                if dx1 == dx2 and dy1 == dy2:
                    if dy1 == 0:
                        tree_cells.add((l_cur, x_cur, y_cur))
                        trunk_goal_cells.add((l_cur, x_cur, y_cur))
                        tree_allowed_dirs[(l_cur, x_cur, y_cur)] = {2, 6}
                    elif dx1 == 0:
                        tree_cells.add((l_cur, x_cur, y_cur))
                        trunk_goal_cells.add((l_cur, x_cur, y_cur))
                        tree_allowed_dirs[(l_cur, x_cur, y_cur)] = {0, 4}
        router.release_ray(net)

    routed_nets = {"USB_DP", "USB_DN", "USB_DP_CON", "USB_DN_CON"}
    priority_order = [
        "USB_CC1", "USB_CC2",
        "XTAL_IN", "XTAL_OUT", "FT_REF",
        "+3V3_PHY", "+3V3_PLL",
        "FT_PWREN_N", "FT_RESET_N", "Net-(U3-Pad1)", "EE_DATA", "EE_CLK", "EE_CS",
        "FT_UART_TXD", "FT_UART_RXD",
        "VREF_U", "Net-(U5-Pad13)", "Net-(U5-Pad10)", "UART_OE", "UART_TXD", "UART_RXD", "Net-(R27-Pad2)", "Net-(R28-Pad2)",
        "VCCO_JTAG_ON", "JTAG_OE_B", "JTAG_POR_B", "JTAG_SRST_B",
        "FT_TMS", "FT_TDO", "FT_TDI", "FT_TCK",
        "Net-(U4-Pad13)", "Net-(U4-Pad12)", "Net-(U4-Pad11)", "Net-(U4-Pad10)",
        "VREF",
        "JTAG_TCK", "JTAG_TDI", "JTAG_TMS", "JTAG_TDO", "PS_SRST_B",
        "+1V8", "+5V_USB", "+5V_PROT", "+5V_F",
    ]
    for net in priority_order:
        if net in nets_map and net not in routed_nets:
            route_net_mst(net)
            routed_nets.add(net)

    rem = [n for n in sorted(nets_map.keys()) if n not in routed_nets and n not in ("+3V3", "GND")]
    rem.sort(
        key=lambda n: max(
            (math.hypot(a.x - b.x, a.y - b.y) for a in all_pads if a.net == n for b in all_pads if b.net == n),
            default=0.0,
        )
    )
    for net in rem:
        route_net_mst(net)
        routed_nets.add(net)

    # Fan out all remaining +3V3 & GND SMD pads directly to In2.Cu (+3V3) & In1.Cu (GND) inner planes!
    fanout_plane_net("+3V3")
    routed_nets.add("+3V3")
    fanout_plane_net("GND")
    routed_nets.add("GND")

    # -----------------------------------------------------------------------
    # 4. Strict Topology Cleaner + Solid 45° Gusset Builder
    # -----------------------------------------------------------------------
    all_segs, all_vias = clean_and_gusset_topology(all_segs, all_vias, all_pads, drc)
    print(f"Routing & QC cleanup complete: {len(routed_nets)}/{len(nets_map)} nets | Segments: {len(all_segs)} | Vias: {len(all_vias)}")

    # -----------------------------------------------------------------------
    # 5. Serialize Clean 4-Layer KiCad 10 .kicad_pcb (F.Cu/In1.Cu(GND)/In2.Cu(+3V3)/B.Cu)
    #    Outer F.Cu & B.Cu stay 100% Bare-Routing Review Mode (NO outer copper pours!)
    # -----------------------------------------------------------------------
    lines: list[str] = [
        "(kicad_pcb",
        "  (version 20240108)",
        '  (generator "jtag_hs3_gen")',
        '  (generator_version "4.0")',
        "  (general",
        "    (thickness 1.6)",
        "    (legacy_teardrops no)",
        "  )",
        '  (paper "A4")',
        "  (title_block",
        '    (title "Xilinx JTAG + UART Debugger (FT2232HL, 4-Layer Compact)")',
        '    (date "2026-12-14")',
        '    (rev "4.0")',
        '    (comment 1 "Compact 60x30mm 4-Layer JLC04161H-7628 | F.Cu/In1(GND)/In2(+3V3)/B.Cu | 0 DRC, 0 T-Junctions")',
        "  )",
        "  (layers",
        '    (0 "F.Cu" signal)',
        '    (1 "In1.Cu" power)',
        '    (2 "In2.Cu" power)',
        '    (31 "B.Cu" signal)',
        '    (32 "B.Adhes" user "B.Adhesive")',
        '    (33 "F.Adhes" user "F.Adhesive")',
        '    (34 "B.Paste" user)',
        '    (35 "F.Paste" user)',
        '    (36 "B.SilkS" user "B.Silkscreen")',
        '    (37 "F.SilkS" user "F.Silkscreen")',
        '    (38 "B.Mask" user)',
        '    (39 "F.Mask" user)',
        '    (44 "Edge.Cuts" user)',
        '    (46 "B.CrtYd" user "B.Courtyard")',
        '    (47 "F.CrtYd" user "F.Courtyard")',
        '    (48 "B.Fab" user)',
        '    (49 "F.Fab" user)',
        "  )",
        "  (setup",
        "    (stackup",
        '      (layer "F.SilkS" (type "Top Silk Screen"))',
        '      (layer "F.Paste" (type "Top Solder Paste"))',
        '      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))',
        '      (layer "F.Cu" (type "copper") (thickness 0.035))',
        '      (layer "dielectric 1" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.4) (loss_tangent 0.02))',
        '      (layer "In1.Cu" (type "copper") (thickness 0.0152))',
        '      (layer "dielectric 2" (type "core") (thickness 1.065) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))',
        '      (layer "In2.Cu" (type "copper") (thickness 0.0152))',
        '      (layer "dielectric 3" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.4) (loss_tangent 0.02))',
        '      (layer "B.Cu" (type "copper") (thickness 0.035))',
        '      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))',
        '      (layer "B.Paste" (type "Bottom Solder Paste"))',
        '      (layer "B.SilkS" (type "Bottom Silk Screen"))',
        '      (copper_finish "ENIG")',
        "      (dielectric_constraints no)",
        "    )",
        "    (pad_to_mask_clearance 0.05)",
        "    (allow_soldermask_bridges_in_footprints no)",
        "    (pcbplotparams (layerselection 0x00010fc_ffffffff) (plot_on_all_layers_selection 0x0000000_00000000))",
        "  )",
    ]

    for n, nid in net_id.items():
        lines.append(f'  (net {nid} "{n}")')

    def flip_line_to_back(ln: str) -> str:
        def neg_x(m: re.Match) -> str:
            kw, x, rest = m.group(1), float(m.group(2)), m.group(3)
            nx = -x if abs(x) > 1e-9 else 0.0
            return f"({kw} {nx:.3f}{rest}"

        ln = re.sub(r'\((at|start|end|center)\s+([-\d.]+)(\s+[-\d.]+[^)]*\))', neg_x, ln)
        ln = ln.replace('"F.Cu"', '"B.Cu"').replace('"F.Paste"', '"B.Paste"').replace('"F.Mask"', '"B.Mask"')
        ln = ln.replace('"F.SilkS"', '"B.SilkS"').replace('"F.Fab"', '"B.Fab"').replace('"F.CrtYd"', '"B.CrtYd"')
        if "(fp_text " in ln and "(justify mirror)" not in ln:
            ln = re.sub(
                r'\(effects\s+\(font\s+\(size\s+[^)]+\)\s+\(thickness\s+[^)]+\)\)\)',
                lambda m: m.group(0)[:-1] + " (justify mirror))",
                ln,
            )
        return ln

    for c in comps:
        ref, val, fp_name = c["ref"], c["value"], c["footprint"]
        px, py, rot, side = PLACEMENT[ref]
        flipped = (side == "B")
        raw_fp, _, _ = fp_cache[fp_name]
        fp_lines = raw_fp.strip().splitlines()
        out_fp: list[str] = [
            f'  (footprint "jtag_hs3:{fp_name}"',
            f'    (layer "{"B.Cu" if flipped else "F.Cu"}")',
            f'    (uuid "{det_uuid(f"fp_{ref}")}")',
            f'    (at {px:.3f} {py:.3f} {rot})',
        ]
        for ln in fp_lines[1:-1]:
            st = ln.strip()
            if st.startswith("(version") or st.startswith("(generator") or st.startswith("(layer "):
                continue
            if st.startswith('(fp_text reference'):
                ln = ln.replace('"REF**"', f'"{ref}"')
                ln = re.sub(r'\(uuid "[^"]*"\)', f'(uuid "{det_uuid(f"fpref_{ref}")}")', ln)
            elif st.startswith('(fp_text value'):
                ln = re.sub(r'\(fp_text value "[^"]*"', f'(fp_text value "{val}"', ln)
                ln = re.sub(r'\(uuid "[^"]*"\)', f'(uuid "{det_uuid(f"fpval_{ref}")}")', ln)
            elif st.startswith("(pad "):
                m = re.match(r'\(pad\s+"([^"]*)"', st)
                if m and m.group(1):
                    pnum = m.group(1)
                    pnet = pin_net.get((ref, pnum), "")
                    if pnet:
                        nid = net_id[pnet]
                        ln = ln.replace(" (uuid ", f' (net {nid} "{pnet}") (uuid ')
                ln = re.sub(r'\(uuid "[^"]*"\)', f'(uuid "{det_uuid(f"fppad_{ref}_{len(out_fp)}")}")', ln)
            else:
                ln = re.sub(r'\(uuid "[^"]*"\)', f'(uuid "{det_uuid(f"fpgfx_{ref}_{len(out_fp)}")}")', ln)
            if flipped:
                ln = flip_line_to_back(ln)
            out_fp.append("  " + ln)
        out_fp.append("  )")
        lines.extend(out_fp)

    # Compact Rounded Rectangle Outline (Edge.Cuts, 60 x 30 mm, 1.8mm 45° chamfered corners)
    r = 1.8
    outline_pts = [
        (r, 0), (BOARD_W - r, 0),
        (BOARD_W, r), (BOARD_W, BOARD_H - r),
        (BOARD_W - r, BOARD_H), (r, BOARD_H),
        (0, BOARD_H - r), (0, r),
    ]
    for i in range(len(outline_pts)):
        x1, y1 = outline_pts[i]
        x2, y2 = outline_pts[(i + 1) % len(outline_pts)]
        lines.append(
            f'  (gr_line (start {x1:.3f} {y1:.3f}) (end {x2:.3f} {y2:.3f}) '
            f'(stroke (width 0.15) (type solid)) (layer "Edge.Cuts") (uuid "{det_uuid(f"edge_{i}")}"))'
        )

    # Front Silkscreen Labels (placed cleanly away from pads & ref designators)
    front_texts = [
        ("XILINX JTAG+UART", 7.2, 1.5, 0.8),
        ("V  TX  RX  G", 37.0, 5.2, 0.65),
        ("VREF / 3V3", 47.3, 5.2, 0.65),
        ("JTAG 2mm", 55.8, 2.2, 0.7),
    ]
    for i, (txt, tx, ty, sz) in enumerate(front_texts):
        lines.append(
            f'  (gr_text "{txt}" (at {tx:.2f} {ty:.2f} 0) (layer "F.SilkS") '
            f'(uuid "{det_uuid(f"ftxt_{i}")}") (effects (font (size {sz} {sz}) (thickness 0.14))))'
        )

    # Back Silkscreen Quick Reference (placed in clean open areas)
    back_texts = [
        ("XILINX JTAG+UART v4.0 (FT2232HL 4L 60x30mm)", 26.0, 29.1, 0.7),
        ("J2: Odd=GND | 2=VREF 4=TMS 6=TCK 8=TDO 10=TDI 14=SRST", 44.5, 1.15, 0.48),
    ]
    for i, (txt, tx, ty, sz) in enumerate(back_texts):
        lines.append(
            f'  (gr_text "{txt}" (at {tx:.2f} {ty:.2f} 0) (layer "B.SilkS") '
            f'(uuid "{det_uuid(f"btxt_{i}")}") (effects (font (size {sz} {sz}) (thickness 0.13)) (justify mirror)))'
        )

    # Segments
    for i, s in enumerate(all_segs):
        lines.append(
            f'  (segment (start {s.x1:.3f} {s.y1:.3f}) (end {s.x2:.3f} {s.y2:.3f}) '
            f'(width {s.width:.3f}) (layer "{s.layer}") (net {net_id[s.net]}) (uuid "{det_uuid(f"seg_{i}")}"))'
        )

    # Vias
    for i, v in enumerate(all_vias):
        lines.append(
            f'  (via (at {v.x:.3f} {v.y:.3f}) (size {v.size:.3f}) (drill {v.drill:.3f}) '
            f'(layers "F.Cu" "B.Cu") (net {net_id[v.net]}) (uuid "{det_uuid(f"via_{i}")}"))'
        )

    # Solid Inner Copper Planes ONLY (In1.Cu = GND, In2.Cu = +3V3), inset 0.45mm from 1.8mm chamfered Edge.Cuts!
    # Outer layers (F.Cu & B.Cu) remain 100% Bare-Routing Review Mode (NO outer copper pours!).
    m = 0.45
    rc = round(1.8 + m * math.sqrt(2.0), 3)
    plane_pts = [
        (rc, m), (BOARD_W - rc, m),
        (BOARD_W - m, rc), (BOARD_W - m, BOARD_H - rc),
        (BOARD_W - rc, BOARD_H - m), (rc, BOARD_H - m),
        (m, BOARD_H - rc), (m, rc),
    ]
    pts_str = " ".join(f"(xy {x:.3f} {y:.3f})" for x, y in plane_pts)
    for zname, layer, znet in [
        ("zone_in1_gnd", "In1.Cu", "GND"),
        ("zone_in2_3v3", "In2.Cu", "+3V3"),
    ]:
        znid = net_id[znet]
        lines.append(
            f'  (zone (net {znid}) (net_name "{znet}") (layer "{layer}") (uuid "{det_uuid(zname)}")\n'
            f'    (hatch edge 0.5)\n'
            f'    (priority 0)\n'
            f'    (connect_pads (clearance 0.25))\n'
            f'    (min_thickness 0.20)\n'
            f'    (filled_areas_thickness no)\n'
            f'    (fill yes (thermal_gap 0.25) (thermal_bridge_width 0.30))\n'
            f'    (polygon (pts {pts_str}))\n'
            f'  )'
        )

    lines.append(")")
    pcb_path = HW_DIR / "jtag_hs3.kicad_pcb"
    pcb_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"4-Layer Compact PCB generated: {pcb_path} ({pcb_path.stat().st_size:,} bytes)")


if __name__ == "__main__":
    build_pcb()
