#!/usr/bin/env python3
"""Generate complete KiCad 10 compatible schematic (hardware/jtag_hs3.kicad_sch),
verified netlist JSON (scripts/netlist.json), and LCSC-ready BOM (manufacturing/bom.csv).
Also runs an automated electrical connectivity & ERC-rule checker on the generated output.
"""

from __future__ import annotations

import csv
import json
import math
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gen_libraries import HW_DIR, ROOT, build_all_symbols, det_uuid

ROOT_SHEET_UUID = det_uuid("root_sheet")
GRID = 2.54


def snap(v: float) -> float:
    return round(round(v / GRID) * GRID, 2)


@dataclass
class PlacedSym:
    ref: str
    lib_sym: str
    value: str
    footprint: str
    x: float
    y: float
    in_bom: bool = True
    on_board: bool = True
    is_power: bool = False
    lcsc: str = ""
    mpn: str = ""
    descr: str = ""
    pin_world: dict[str, tuple[float, float]] = field(default_factory=dict)


class SchematicBuilder:
    def __init__(self) -> None:
        self.syms_sexp, self.sym_pins = build_all_symbols()
        self.used_lib_syms: set[str] = set()
        self.placed: list[PlacedSym] = []
        self.wires: list[tuple[tuple[float, float], tuple[float, float]]] = []
        self.junctions: list[tuple[float, float]] = []
        self.labels: list[tuple[str, float, float, int]] = []
        self.no_connects: list[tuple[float, float]] = []
        self.texts: list[tuple[str, float, float, float]] = []
        self.boxes: list[tuple[float, float, float, float]] = []
        self._pwr_idx = 0
        self._flg_idx = 0

    def place(
        self,
        ref: str,
        lib_sym: str,
        value: str,
        x: float,
        y: float,
        footprint: str = "",
        in_bom: bool = True,
        on_board: bool = True,
        is_power: bool = False,
        lcsc: str = "",
        mpn: str = "",
        descr: str = "",
    ) -> PlacedSym:
        x, y = snap(x), snap(y)
        self.used_lib_syms.add(lib_sym)
        pcoords: dict[str, tuple[float, float]] = {}
        for pnum, (px, py) in self.sym_pins[lib_sym].items():
            # angle=0 transform: KiCad symbol +Y is UP, schematic +Y is DOWN
            pcoords[pnum] = (round(x + px, 2), round(y - py, 2))
        ps = PlacedSym(
            ref=ref,
            lib_sym=lib_sym,
            value=value,
            footprint=footprint,
            x=x,
            y=y,
            in_bom=in_bom,
            on_board=on_board,
            is_power=is_power,
            lcsc=lcsc,
            mpn=mpn,
            descr=descr,
            pin_world=pcoords,
        )
        self.placed.append(ps)
        return ps

    def pwr(self, net: str, x: float, y: float) -> PlacedSym:
        self._pwr_idx += 1
        ref = f"#PWR{self._pwr_idx:03d}"
        return self.place(ref, net, net, x, y, footprint="", in_bom=False, on_board=False, is_power=True)

    def pwr_flag(self, x: float, y: float) -> PlacedSym:
        self._flg_idx += 1
        ref = f"#FLG{self._flg_idx:03d}"
        return self.place(ref, "PWR_FLAG", "PWR_FLAG", x, y, footprint="", in_bom=False, on_board=False, is_power=True)

    def wire(self, p1: tuple[float, float], p2: tuple[float, float]) -> None:
        a = (round(p1[0], 2), round(p1[1], 2))
        b = (round(p2[0], 2), round(p2[1], 2))
        if a != b:
            self.wires.append((a, b))

    def ortho_wire(self, p1: tuple[float, float], p2: tuple[float, float], horiz_first: bool = True) -> None:
        a = (round(p1[0], 2), round(p1[1], 2))
        b = (round(p2[0], 2), round(p2[1], 2))
        if a[0] == b[0] or a[1] == b[1]:
            self.wire(a, b)
        elif horiz_first:
            mid = (b[0], a[1])
            self.wire(a, mid)
            self.wire(mid, b)
        else:
            mid = (a[0], b[1])
            self.wire(a, mid)
            self.wire(mid, b)

    def label(self, name: str, x: float, y: float, angle: int = 0) -> None:
        self.labels.append((name, round(x, 2), round(y, 2), angle))

    def nc(self, pt: tuple[float, float]) -> None:
        self.no_connects.append((round(pt[0], 2), round(pt[1], 2)))

    def stub_label(self, sym: PlacedSym, pin: str, net: str, side: str = "right", length: float = 5.08) -> None:
        px, py = sym.pin_world[pin]
        if side == "right":
            ex, ey, ang = round(px + length, 2), py, 0
        elif side == "left":
            ex, ey, ang = round(px - length, 2), py, 180
        elif side == "up":
            ex, ey, ang = px, round(py - length, 2), 90
        else:
            ex, ey, ang = px, round(py + length, 2), 270
        self.wire((px, py), (ex, ey))
        self.label(net, ex, ey, ang)

    def stub_pwr(self, sym: PlacedSym, pin: str, pwr_net: str, side: str = "up", length: float = 2.54) -> None:
        px, py = sym.pin_world[pin]
        if side == "up":
            ex, ey = px, round(py - length, 2)
        elif side == "down":
            ex, ey = px, round(py + length, 2)
        elif side == "left":
            ex, ey = round(px - length, 2), py
        else:
            ex, ey = round(px + length, 2), py
        self.wire((px, py), (ex, ey))
        self.pwr(pwr_net, ex, ey)

    def zone_box(self, title: str, x1: float, y1: float, x2: float, y2: float) -> None:
        self.boxes.append((x1, y1, x2, y2))
        self.texts.append((title, x1 + 2.54, y1 + 4.5, 2.2))

    def compute_junctions(self) -> None:
        """Auto-detect T-junctions where an endpoint lands strictly inside another wire segment."""
        pts: set[tuple[float, float]] = set()
        for a, b in self.wires:
            pts.add(a)
            pts.add(b)
        for s in self.placed:
            for pt in s.pin_world.values():
                pts.add(pt)

        jset: set[tuple[float, float]] = set()
        for p in pts:
            # Check if p lies strictly on the interior of any wire segment
            for a, b in self.wires:
                if a == p or b == p:
                    continue
                if a[0] == b[0] == p[0] and min(a[1], b[1]) < p[1] < max(a[1], b[1]):
                    jset.add(p)
                elif a[1] == b[1] == p[1] and min(a[0], b[0]) < p[0] < max(a[0], b[0]):
                    jset.add(p)
        # Also detect 3+ wire endpoints meeting at one coordinate
        deg: dict[tuple[float, float], int] = defaultdict(int)
        for a, b in self.wires:
            deg[a] += 1
            deg[b] += 1
        for p, d in deg.items():
            if d >= 3:
                jset.add(p)
        self.junctions = sorted(jset)

    # -----------------------------------------------------------------------
    # Build the Complete FT2232HL JTAG + UART Debugger Circuit
    # -----------------------------------------------------------------------
    def build_circuit(self) -> None:
        # Sheet banner
        self.texts.append(
            ("Xilinx JTAG + UART Debugger (FT2232HL / AMD UG908 / 1.1V-5.5V / Hand-Solder 0603)", 20.32, 17.78, 3.0)
        )

        # ===================================================================
        # ZONE 1: USB Type-C, ESD, PPTC Fuse, 3.3V LDO & Power Flags
        # ===================================================================
        self.zone_box("1. USB Type-C Input, ESD Protection & 3.3V LDO", 15.24, 22.86, 152.40, 127.00)

        j1 = self.place(
            "J1", "USB_C_16P", "USB-C-16P", 33.02, 68.58,
            footprint="jtag_hs3:USB_C_Receptacle_16P",
            mpn="TYPE-C-31-M-12", lcsc="C165948", descr="USB Type-C 16-Pin Receptacle (HRO)"
        )
        # VBUS A4 & B9 tied -> +5V_USB
        self.wire(j1.pin_world["A4"], (j1.pin_world["A4"][0] + 5.08, j1.pin_world["A4"][1]))
        self.wire(j1.pin_world["B9"], (j1.pin_world["B9"][0] + 5.08, j1.pin_world["B9"][1]))
        self.wire((j1.pin_world["A4"][0] + 5.08, j1.pin_world["A4"][1]), (j1.pin_world["B9"][0] + 5.08, j1.pin_world["B9"][1]))
        vbus_node = (j1.pin_world["A4"][0] + 5.08, j1.pin_world["A4"][1])
        self.wire(vbus_node, (vbus_node[0] + 5.08, vbus_node[1]))
        self.pwr("+5V_USB", vbus_node[0] + 5.08, vbus_node[1] - 2.54)
        self.wire((vbus_node[0] + 5.08, vbus_node[1]), (vbus_node[0] + 5.08, vbus_node[1] - 2.54))

        # DP1/DP2 -> USB_DP_CON, DN1/DN2 -> USB_DN_CON
        self.wire(j1.pin_world["A6"], (j1.pin_world["A6"][0] + 5.08, j1.pin_world["A6"][1]))
        self.wire(j1.pin_world["B6"], (j1.pin_world["B6"][0] + 5.08, j1.pin_world["B6"][1]))
        self.wire((j1.pin_world["A6"][0] + 5.08, j1.pin_world["A6"][1]), (j1.pin_world["B6"][0] + 5.08, j1.pin_world["B6"][1]))
        self.label("USB_DP_CON", j1.pin_world["A6"][0] + 5.08, j1.pin_world["A6"][1], 0)

        self.wire(j1.pin_world["A7"], (j1.pin_world["A7"][0] + 5.08, j1.pin_world["A7"][1]))
        self.wire(j1.pin_world["B7"], (j1.pin_world["B7"][0] + 5.08, j1.pin_world["B7"][1]))
        self.wire((j1.pin_world["A7"][0] + 5.08, j1.pin_world["A7"][1]), (j1.pin_world["B7"][0] + 5.08, j1.pin_world["B7"][1]))
        self.label("USB_DN_CON", j1.pin_world["A7"][0] + 5.08, j1.pin_world["A7"][1], 0)

        # CC1, CC2 -> independent 5.1k 1% to GND
        r1 = self.place("R1", "R_V", "5.1k 1%", 55.88, 106.68, "jtag_hs3:R_0603", mpn="RC0603FR-075K1L", lcsc="C23186", descr="Resistor 5.1k 1% 0603")
        r2 = self.place("R2", "R_V", "5.1k 1%", 66.04, 106.68, "jtag_hs3:R_0603", mpn="RC0603FR-075K1L", lcsc="C23186", descr="Resistor 5.1k 1% 0603")
        self.stub_label(j1, "A5", "USB_CC1", "right", 5.08)
        self.stub_label(j1, "B5", "USB_CC2", "right", 5.08)
        self.stub_label(r1, "1", "USB_CC1", "up", 2.54)
        self.stub_pwr(r1, "2", "GND", "down", 2.54)
        self.stub_label(r2, "1", "USB_CC2", "up", 2.54)
        self.stub_pwr(r2, "2", "GND", "down", 2.54)

        # SBU1, SBU2 NC
        self.nc(j1.pin_world["A8"])
        self.nc(j1.pin_world["B8"])

        # GND A1 & B12 (stay on A1..B12 Y-span so we never cross S1 below B12!)
        gnd_x = round(j1.pin_world["A1"][0] + 5.08, 2)
        self.wire(j1.pin_world["A1"], (gnd_x, j1.pin_world["A1"][1]))
        self.wire(j1.pin_world["B12"], (gnd_x, j1.pin_world["B12"][1]))
        self.wire((gnd_x, j1.pin_world["A1"][1]), (gnd_x, j1.pin_world["B12"][1]))
        self.wire((gnd_x, j1.pin_world["B12"][1]), (round(gnd_x + 5.08, 2), j1.pin_world["B12"][1]))
        self.pwr("GND", round(gnd_x + 5.08, 2), j1.pin_world["B12"][1])

        # SHIELD -> R3 (1M) // C1 (4.7nF) -> GND
        self.stub_label(j1, "S1", "USB_SHIELD", "right", 5.08)
        r3 = self.place("R3", "R_V", "1M", 78.74, 106.68, "jtag_hs3:R_0603", mpn="RC0603JR-071ML", lcsc="C22935", descr="Resistor 1M 0603")
        c1 = self.place("C1", "C_V", "4.7nF", 88.90, 106.68, "jtag_hs3:C_0603", mpn="CL10B472KB8NNNC", lcsc="C1624", descr="Capacitor 4.7nF 50V 0603")
        self.stub_label(r3, "1", "USB_SHIELD", "up", 2.54)
        self.stub_label(c1, "1", "USB_SHIELD", "up", 2.54)
        self.stub_pwr(r3, "2", "GND", "down", 2.54)
        self.stub_pwr(c1, "2", "GND", "down", 2.54)

        # USB ESD D6 (USBLC6-2SC6) — IO1(1-6)=USB_DN, IO2(3-4)=USB_DP for straight uncrossed diff-pair routing to FT2232HL Pin7(DM)/Pin8(DP)
        d6 = self.place(
            "D6", "USBLC6_2SC6", "USBLC6-2SC6", 83.82, 76.20,
            footprint="jtag_hs3:SOT-23-6", mpn="USBLC6-2SC6", lcsc="C7519", descr="USB 2.0 HS Low-Cap ESD Protection"
        )
        self.stub_label(d6, "1", "USB_DN_CON", "left", 5.08)
        self.stub_pwr(d6, "2", "GND", "left", 2.54)
        self.stub_label(d6, "3", "USB_DP_CON", "left", 5.08)
        self.stub_label(d6, "6", "USB_DN", "right", 5.08)
        self.stub_pwr(d6, "5", "+5V_USB", "right", 2.54)
        self.stub_label(d6, "4", "USB_DP", "right", 5.08)

        # Power chain: +5V_USB -> F1 (500mA) -> +5V_PROT -> FB1 (600R) -> +5V_F -> U2 (TLV75533) -> +3V3
        f1 = self.place("F1", "FUSE_H", "500mA", 68.58, 43.18, "jtag_hs3:F_0805", mpn="SMD0805P050TF", lcsc="C70068", descr="PPTC Resettable Fuse 500mA 0805")
        fb1 = self.place("FB1", "FB_H", "600R@100MHz", 88.90, 43.18, "jtag_hs3:FB_0603", mpn="BLM18AG601SN1D", lcsc="C1002", descr="Ferrite Bead 600R@100MHz 0603")
        self.stub_pwr(f1, "1", "+5V_USB", "left", 2.54)
        self.wire(f1.pin_world["2"], fb1.pin_world["1"])
        self.label("+5V_PROT", round((f1.pin_world["2"][0] + fb1.pin_world["1"][0]) / 2, 2), 43.18, 0)

        u2 = self.place(
            "U2", "TLV75533PDBVR", "TLV75533PDBVR", 119.38, 45.72,
            footprint="jtag_hs3:SOT-23-5", mpn="TLV75533PDBVR", lcsc="C429950", descr="3.3V 500mA Low-Noise LDO SOT-23-5"
        )
        # Connect FB1.2 -> U2.IN & U2.EN + C2(10uF) + C3(100nF)
        self.wire(fb1.pin_world["2"], u2.pin_world["1"])
        self.wire((u2.pin_world["1"][0] - 2.54, u2.pin_world["1"][1]), (u2.pin_world["1"][0] - 2.54, u2.pin_world["3"][1]))
        self.wire((u2.pin_world["1"][0] - 2.54, u2.pin_world["3"][1]), u2.pin_world["3"])
        self.pwr("+5V_F", u2.pin_world["1"][0] - 5.08, u2.pin_world["1"][1] - 5.08)
        self.wire((u2.pin_world["1"][0] - 5.08, u2.pin_world["1"][1]), (u2.pin_world["1"][0] - 5.08, u2.pin_world["1"][1] - 5.08))
        self.stub_pwr(u2, "2", "GND", "left", 2.54)
        self.nc(u2.pin_world["4"])

        c2 = self.place("C2", "C_V", "10uF", 104.14, 60.96, "jtag_hs3:C_0603", mpn="CL10A106KP8NNNC", lcsc="C19702", descr="Capacitor 10uF 10V 0603")
        c3 = self.place("C3", "C_V", "100nF", 114.30, 60.96, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="Capacitor 100nF 50V 0603")
        self.stub_pwr(c2, "1", "+5V_F", "up", 2.54)
        self.stub_pwr(c2, "2", "GND", "down", 2.54)
        self.stub_pwr(c3, "1", "+5V_F", "up", 2.54)
        self.stub_pwr(c3, "2", "GND", "down", 2.54)

        # U2.OUT -> +3V3 + C4(10uF) + C5(100nF)
        self.wire(u2.pin_world["5"], (u2.pin_world["5"][0] + 7.62, u2.pin_world["5"][1]))
        self.pwr("+3V3", u2.pin_world["5"][0] + 7.62, u2.pin_world["5"][1] - 5.08)
        self.wire((u2.pin_world["5"][0] + 7.62, u2.pin_world["5"][1]), (u2.pin_world["5"][0] + 7.62, u2.pin_world["5"][1] - 5.08))

        c4 = self.place("C4", "C_V", "10uF", 132.08, 60.96, "jtag_hs3:C_0603", mpn="CL10A106KP8NNNC", lcsc="C19702", descr="Capacitor 10uF 10V 0603")
        c5 = self.place("C5", "C_V", "100nF", 142.24, 60.96, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="Capacitor 100nF 50V 0603")
        self.stub_pwr(c4, "1", "+3V3", "up", 2.54)
        self.stub_pwr(c4, "2", "GND", "down", 2.54)
        self.stub_pwr(c5, "1", "+3V3", "up", 2.54)
        self.stub_pwr(c5, "2", "GND", "down", 2.54)

        # PWR_FLAGs for power rails without a power_out pin (so KiCad ERC passes 0 errors!)
        for idx, pnet in enumerate(["+5V_F", "+3V3_PHY", "+3V3_PLL", "VREF", "VREF_U"]):
            fx = 104.14 + idx * 10.16
            fy = 114.30
            self.pwr(pnet, fx, fy - 5.08)
            self.pwr_flag(fx, fy)
            self.wire((fx, fy - 5.08), (fx, fy))

        # ===================================================================
        # ZONE 2: FT2232HL Core, Clock, Reset & Power Filtering
        # ===================================================================
        self.zone_box("2. FT2232HL Dual-Channel USB-to-JTAG/UART Core & Filtering", 157.48, 22.86, 264.16, 269.24)

        u1 = self.place(
            "U1", "FT2232HL", "FT2232HL", 213.36, 114.30,
            footprint="jtag_hs3:LQFP-64_10x10mm_P0.5mm",
            mpn="FT2232HL", lcsc="C11702", descr="FTDI Dual HS USB-to-MPSSE/UART LQFP-64"
        )
        # Power pins on U1
        self.stub_pwr(u1, "50", "+3V3", "left", 5.08)
        self.stub_pwr(u1, "4", "+3V3_PHY", "left", 5.08)
        self.stub_pwr(u1, "9", "+3V3_PLL", "left", 5.08)
        for p in ["20", "31", "42", "56"]:
            self.stub_pwr(u1, p, "+3V3", "left", 5.08)
        for p in ["49", "12", "37", "64"]:
            self.stub_pwr(u1, p, "+1V8", "left", 5.08)

        # USB, REF, XTAL, RESET, TEST, EEPROM, PWREN, SUSPEND
        self.stub_label(u1, "8", "USB_DP", "left", 7.62)
        self.stub_label(u1, "7", "USB_DN", "left", 7.62)
        self.stub_label(u1, "6", "FT_REF", "left", 7.62)
        self.stub_label(u1, "2", "XTAL_IN", "left", 7.62)
        self.stub_label(u1, "3", "XTAL_OUT", "left", 7.62)
        self.stub_label(u1, "14", "FT_RESET_N", "left", 7.62)
        self.stub_pwr(u1, "13", "GND", "left", 5.08)
        self.stub_label(u1, "63", "EE_CS", "left", 7.62)
        self.stub_label(u1, "62", "EE_CLK", "left", 7.62)
        self.stub_label(u1, "61", "EE_DATA", "left", 7.62)
        self.stub_label(u1, "60", "FT_PWREN_N", "left", 7.62)
        self.nc(u1.pin_world["36"])

        # All 9 GND/AGND pins on U1 tied cleanly via vertical bus to GND
        gnd_pins = ["1", "5", "10", "11", "15", "25", "35", "47", "51"]
        gbus_x = u1.pin_world["1"][0] - 5.08
        for gp in gnd_pins:
            self.wire(u1.pin_world[gp], (gbus_x, u1.pin_world[gp][1]))
        self.wire((gbus_x, u1.pin_world[gnd_pins[0]][1]), (gbus_x, u1.pin_world[gnd_pins[-1]][1] + 5.08))
        self.pwr("GND", gbus_x, u1.pin_world[gnd_pins[-1]][1] + 5.08)

        # Channel A (JTAG UG908) signals on right side of U1
        self.stub_label(u1, "16", "FT_TCK", "right", 7.62)
        self.stub_label(u1, "17", "FT_TDI", "right", 7.62)
        self.stub_label(u1, "18", "FT_TDO", "right", 7.62)
        self.stub_label(u1, "19", "FT_TMS", "right", 7.62)
        self.stub_label(u1, "21", "VCCO_JTAG_ON", "right", 7.62)
        self.stub_label(u1, "22", "JTAG_OE_B", "right", 7.62)
        self.stub_label(u1, "23", "JTAG_POR_B", "right", 7.62)
        self.stub_label(u1, "24", "JTAG_SRST_B", "right", 7.62)

        # Channel B (UART) signals on right side of U1
        self.stub_label(u1, "38", "FT_UART_TXD", "right", 7.62)
        self.stub_label(u1, "39", "FT_UART_RXD", "right", 7.62)

        # Mark unused ACBUS / BDBUS2..7 / BCBUS pins cleanly with no_connect
        for unused in ["26", "27", "28", "29", "30", "32", "33", "34",
                       "40", "41", "43", "44", "45", "46",
                       "48", "52", "53", "54", "55", "57", "58", "59"]:
            self.nc(u1.pin_world[unused])

        # FT2232HL Clock (12MHz + 2x 27pF), REF (12k 1%), RESET RC, Pull-ups on ADBUS4/5/7
        y1 = self.place(
            "Y1", "Crystal_4P", "12MHz 18pF", 177.80, 182.88,
            footprint="jtag_hs3:Crystal_SMD_3225_4P", mpn="X322512MSB4SI", lcsc="C9002", descr="12MHz ±20ppm 18pF SMD3225 Crystal"
        )
        self.stub_label(y1, "1", "XTAL_IN", "left", 5.08)
        self.stub_pwr(y1, "2", "GND", "left", 2.54)
        self.stub_label(y1, "3", "XTAL_OUT", "right", 5.08)
        self.stub_pwr(y1, "4", "GND", "right", 2.54)

        c19 = self.place("C19", "C_V", "27pF", 167.64, 200.66, "jtag_hs3:C_0603", mpn="CL10C270JB8NNNC", lcsc="C1656", descr="Capacitor 27pF C0G 0603")
        c20 = self.place("C20", "C_V", "27pF", 177.80, 200.66, "jtag_hs3:C_0603", mpn="CL10C270JB8NNNC", lcsc="C1656", descr="Capacitor 27pF C0G 0603")
        self.stub_label(c19, "1", "XTAL_IN", "up", 2.54)
        self.stub_pwr(c19, "2", "GND", "down", 2.54)
        self.stub_label(c20, "1", "XTAL_OUT", "up", 2.54)
        self.stub_pwr(c20, "2", "GND", "down", 2.54)

        # REF 12k 1% & RESET RC
        r4 = self.place("R4", "R_V", "12k 1%", 190.50, 200.66, "jtag_hs3:R_0603", mpn="RC0603FR-0712KL", lcsc="C22790", descr="Precision Resistor 12k 1% 0603")
        self.stub_label(r4, "1", "FT_REF", "up", 2.54)
        self.stub_pwr(r4, "2", "GND", "down", 2.54)

        r5 = self.place("R5", "R_V", "10k", 203.20, 195.58, "jtag_hs3:R_0603", mpn="RC0603JR-0710KL", lcsc="C25804", descr="Resistor 10k 0603")
        c21 = self.place("C21", "C_V", "100nF", 203.20, 210.82, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="Capacitor 100nF 50V 0603")
        self.stub_pwr(r5, "1", "+3V3", "up", 2.54)
        self.wire(r5.pin_world["2"], c21.pin_world["1"])
        self.label("FT_RESET_N", 203.20, round((r5.pin_world["2"][1] + c21.pin_world["1"][1]) / 2, 2), 0)
        self.stub_pwr(c21, "2", "GND", "down", 2.54)

        # Pull-ups on ADBUS4 (VCCO_JTAG_ON), ADBUS5 (JTAG_OE_B), ADBUS7 (JTAG_SRST_B)
        for ref, net, px in [("R6", "VCCO_JTAG_ON", 220.98), ("R7", "JTAG_OE_B", 233.68), ("R8", "JTAG_SRST_B", 246.38)]:
            rp = self.place(ref, "R_V", "10k", px, 200.66, "jtag_hs3:R_0603", mpn="RC0603JR-0710KL", lcsc="C25804", descr="Pull-up 10k 0603")
            self.stub_pwr(rp, "1", "+3V3", "up", 2.54)
            self.stub_label(rp, "2", net, "down", 2.54)

        # VPHY & VPLL Ferrite Bead Pi Filters + Decoupling caps (C6..C18)
        fb2 = self.place("FB2", "FB_H", "600R@100MHz", 177.80, 226.06, "jtag_hs3:FB_0603", mpn="BLM18AG601SN1D", lcsc="C1002", descr="VPHY Ferrite Bead 600R 0603")
        self.stub_pwr(fb2, "1", "+3V3", "left", 2.54)
        self.stub_pwr(fb2, "2", "+3V3_PHY", "right", 2.54)

        fb3 = self.place("FB3", "FB_H", "600R@100MHz", 218.44, 226.06, "jtag_hs3:FB_0603", mpn="BLM18AG601SN1D", lcsc="C1002", descr="VPLL Ferrite Bead 600R 0603")
        self.stub_pwr(fb3, "1", "+3V3", "left", 2.54)
        self.stub_pwr(fb3, "2", "+3V3_PLL", "right", 2.54)

        # Decoupling capacitor banks in Zone 2 bottom
        decap_bank_1 = [
            ("C15", "4.7uF", "+3V3_PHY", "CL10A475KP8NNNC", "C19666"),
            ("C16", "100nF", "+3V3_PHY", "CL10B104KB8NNNC", "C14663"),
            ("C17", "4.7uF", "+3V3_PLL", "CL10A475KP8NNNC", "C19666"),
            ("C18", "100nF", "+3V3_PLL", "CL10B104KB8NNNC", "C14663"),
            ("C7", "4.7uF", "+1V8", "CL10A475KP8NNNC", "C19666"),
            ("C8", "100nF", "+1V8", "CL10B104KB8NNNC", "C14663"),
            ("C9", "100nF", "+1V8", "CL10B104KB8NNNC", "C14663"),
            ("C10", "100nF", "+1V8", "CL10B104KB8NNNC", "C14663"),
        ]
        for idx, (cref, cval, cnet, cmpn, clcsc) in enumerate(decap_bank_1):
            cx = 165.10 + idx * 12.70
            cap = self.place(cref, "C_V", cval, cx, 241.30, "jtag_hs3:C_0603", mpn=cmpn, lcsc=clcsc, descr=f"Decoupling {cval} 0603")
            self.stub_pwr(cap, "1", cnet, "up", 2.54)
            self.stub_pwr(cap, "2", "GND", "down", 2.54)

        decap_bank_2 = [
            ("C6", "100nF", "+3V3"),
            ("C11", "100nF", "+3V3"),
            ("C12", "100nF", "+3V3"),
            ("C13", "100nF", "+3V3"),
            ("C14", "100nF", "+3V3"),
        ]
        for idx, (cref, cval, cnet) in enumerate(decap_bank_2):
            cx = 165.10 + idx * 12.70
            cap = self.place(cref, "C_V", cval, cx, 259.08, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="FT2232HL +3V3 Decoupling 100nF 0603")
            self.stub_pwr(cap, "1", cnet, "up", 2.54)
            self.stub_pwr(cap, "2", "GND", "down", 2.54)

        # ===================================================================
        # ZONE 3: 93LC56BT-I/OT 16-bit EEPROM
        # ===================================================================
        self.zone_box("3. Configuration EEPROM (93LC56BT-I/OT, 16-bit)", 15.24, 134.62, 152.40, 210.82)

        u3 = self.place(
            "U3", "93LC56BT_IOT", "93LC56BT-I/OT", 86.36, 165.10,
            footprint="jtag_hs3:SOT-23-6", mpn="93LC56BT-I/OT", lcsc="C27319", descr="2Kbit 128x16 Microwire EEPROM SOT-23-6"
        )
        # Anti-contention network: EE_DATA -> DI directly, and via R9 (2.2k) -> DO
        r9 = self.place("R9", "R_H", "2.2k", 63.50, 170.18, "jtag_hs3:R_0603", mpn="RC0603JR-072K2L", lcsc="C4190", descr="EEPROM DO isolation 2.2k 0603")
        self.wire(r9.pin_world["2"], u3.pin_world["1"])
        self.stub_label(r9, "1", "EE_DATA", "left", 5.08)
        self.stub_label(u3, "3", "EE_DATA", "left", 7.62)
        self.stub_label(u3, "4", "EE_CLK", "left", 7.62)
        self.stub_label(u3, "5", "EE_CS", "left", 7.62)
        self.stub_pwr(u3, "6", "+3V3", "right", 5.08)
        self.stub_pwr(u3, "2", "GND", "right", 5.08)

        # EEPROM pull-ups (R10, R11, R12) & decoupling C22
        for ref, net, px in [("R10", "EE_CS", 33.02), ("R11", "EE_CLK", 45.72), ("R12", "EE_DATA", 58.42)]:
            rp = self.place(ref, "R_V", "10k", px, 193.04, "jtag_hs3:R_0603", mpn="RC0603JR-0710KL", lcsc="C25804", descr="EEPROM Pull-up 10k 0603")
            self.stub_pwr(rp, "1", "+3V3", "up", 2.54)
            self.stub_label(rp, "2", net, "down", 2.54)

        c22 = self.place("C22", "C_V", "100nF", 116.84, 165.10, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="EEPROM Decoupling 100nF 0603")
        self.stub_pwr(c22, "1", "+3V3", "up", 2.54)
        self.stub_pwr(c22, "2", "GND", "down", 2.54)

        # ===================================================================
        # ZONE 4: JTAG Level Shifter (TXU0304), OE Inverter, SRST Open-Drain & 14-Pin Box Header
        # ===================================================================
        self.zone_box("4. JTAG Channel A: 1.1V-5.5V Level Shifter, Zynq PS_SRST_B & 2x7 2.0mm Box Header", 269.24, 22.86, 403.86, 137.16)

        # OE Inverter U7 (SN74LVC1G04DBVR)
        u7 = self.place(
            "U7", "SN74LVC1G04DBVR", "SN74LVC1G04DBVR", 287.02, 106.68,
            footprint="jtag_hs3:SOT-23-5", mpn="SN74LVC1G04DBVR", lcsc="C7842", descr="Single Inverter for OE_B SOT-23-5"
        )
        self.stub_label(u7, "2", "JTAG_OE_B", "left", 5.08)
        self.nc(u7.pin_world["1"])
        self.stub_pwr(u7, "3", "GND", "left", 2.54)
        self.stub_pwr(u7, "5", "+3V3", "right", 2.54)
        self.stub_label(u7, "4", "JTAG_OE", "right", 5.08)

        c23 = self.place("C23", "C_V", "100nF", 281.94, 124.46, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="U7 Decoupling 100nF 0603")
        self.stub_pwr(c23, "1", "+3V3", "up", 2.54)
        self.stub_pwr(c23, "2", "GND", "down", 2.54)

        # JTAG Level Shifter U4 (TXU0304PWR)
        u4 = self.place(
            "U4", "TXU0304PWR", "TXU0304PWR", 304.80, 60.96,
            footprint="jtag_hs3:TSSOP-14_4.4x5mm_P0.65mm", mpn="TXU0304PWR", lcsc="C2918207", descr="4-Bit 1.1V-5.5V JTAG Level Shifter TSSOP-14"
        )
        self.stub_pwr(u4, "1", "+3V3", "left", 5.08)
        self.stub_label(u4, "2", "FT_TCK", "left", 7.62)
        self.stub_label(u4, "3", "FT_TDI", "left", 7.62)
        self.stub_label(u4, "4", "FT_TMS", "left", 7.62)
        self.stub_label(u4, "5", "FT_TDO", "left", 7.62)
        self.stub_label(u4, "8", "JTAG_OE", "left", 7.62)
        self.stub_pwr(u4, "7", "GND", "left", 5.08)

        self.stub_pwr(u4, "14", "VREF", "right", 5.08)
        self.nc(u4.pin_world["6"])
        self.nc(u4.pin_world["9"])

        # R17 (100k pull-down on JTAG_OE for power-up Hi-Z safety)
        r17 = self.place("R17", "R_V", "100k", 304.80, 124.46, "jtag_hs3:R_0603", mpn="RC0603JR-07100KL", lcsc="C25803", descr="JTAG OE Pull-down 100k 0603")
        self.stub_label(r17, "1", "JTAG_OE", "up", 2.54)
        self.stub_pwr(r17, "2", "GND", "down", 2.54)

        # Source series termination resistors R13..R15 (33R) & R18 (33R TDO protection)
        # Use distinct vertical bus columns (staircase) so zero wire segments overlap!
        r13 = self.place("R13", "R_H", "33R", 335.28, 53.34, "jtag_hs3:R_0603", mpn="RC0603JR-0733RL", lcsc="C23140", descr="TCK Series Termination 33R 0603")
        r14 = self.place("R14", "R_H", "33R", 335.28, 60.96, "jtag_hs3:R_0603", mpn="RC0603JR-0733RL", lcsc="C23140", descr="TDI Series Termination 33R 0603")
        r15 = self.place("R15", "R_H", "33R", 335.28, 68.58, "jtag_hs3:R_0603", mpn="RC0603JR-0733RL", lcsc="C23140", descr="TMS Series Termination 33R 0603")
        r18 = self.place("R18", "R_H", "33R", 335.28, 76.20, "jtag_hs3:R_0603", mpn="RC0603JR-0733RL", lcsc="C23140", descr="TDO Series Protection 33R 0603")

        for (upin, res, mid_x) in [
            ("13", r13, 327.66),
            ("12", r14, 325.12),
            ("11", r15, 322.58),
            ("10", r18, 320.04),
        ]:
            p_start = u4.pin_world[upin]
            p_end = res.pin_world["1"]
            self.wire(p_start, (mid_x, p_start[1]))
            self.wire((mid_x, p_start[1]), (mid_x, p_end[1]))
            self.wire((mid_x, p_end[1]), p_end)

        self.stub_label(r13, "2", "JTAG_TCK", "right", 5.08)
        self.stub_label(r14, "2", "JTAG_TDI", "right", 5.08)
        self.stub_label(r15, "2", "JTAG_TMS", "right", 5.08)
        self.stub_label(r18, "2", "JTAG_TDO", "right", 5.08)

        # U4 decoupling (C24 on VCCA, C25+C26 on VREF)
        c24 = self.place("C24", "C_V", "100nF", 281.94, 40.64, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="U4 VCCA Decoupling 100nF 0603")
        c25 = self.place("C25", "C_V", "100nF", 322.58, 40.64, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="VREF Decoupling 100nF 0603")
        c26 = self.place("C26", "C_V", "1uF", 332.74, 40.64, "jtag_hs3:C_0603", mpn="CL10A105KB8NNNC", lcsc="C15849", descr="VREF Bulk 1uF 0603")
        self.stub_pwr(c24, "1", "+3V3", "up", 2.54)
        self.stub_pwr(c24, "2", "GND", "down", 2.54)
        self.stub_pwr(c25, "1", "VREF", "up", 2.54)
        self.stub_pwr(c25, "2", "GND", "down", 2.54)
        self.stub_pwr(c26, "1", "VREF", "up", 2.54)
        self.stub_pwr(c26, "2", "GND", "down", 2.54)

        # Zynq PS_SRST_B Open-Drain Buffer U6 (SN74LVC1G07DBVR) + R16 (100R) + D9 (ESD5Z5.0T1G)
        u6 = self.place(
            "U6", "SN74LVC1G07DBVR", "SN74LVC1G07DBVR", 330.20, 106.68,
            footprint="jtag_hs3:SOT-23-5", mpn="SN74LVC1G07DBVR", lcsc="C7847", descr="Open-Drain Buffer for PS_SRST_B SOT-23-5"
        )
        self.stub_label(u6, "2", "JTAG_SRST_B", "left", 5.08)
        self.nc(u6.pin_world["1"])
        self.stub_pwr(u6, "3", "GND", "left", 2.54)
        self.stub_pwr(u6, "5", "+3V3", "right", 2.54)

        r16 = self.place("R16", "R_H", "100R", 353.06, 106.68, "jtag_hs3:R_0603", mpn="RC0603JR-07100RL", lcsc="C22775", descr="PS_SRST_B Protection Resistor 100R 0603")
        self.wire(u6.pin_world["4"], r16.pin_world["1"])
        self.stub_label(r16, "2", "PS_SRST_B", "right", 5.08)

        c27 = self.place("C27", "C_V", "100nF", 322.58, 124.46, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="U6 Decoupling 100nF 0603")
        self.stub_pwr(c27, "1", "+3V3", "up", 2.54)
        self.stub_pwr(c27, "2", "GND", "down", 2.54)

        d9 = self.place("D9", "TVS_V", "ESD5Z5.0T1G", 368.30, 121.92, "jtag_hs3:SOD-323", mpn="ESD5Z5.0T1G", lcsc="C78382", descr="PS_SRST_B 5V ESD Diode SOD-323")
        self.stub_label(d9, "1", "PS_SRST_B", "up", 2.54)
        self.stub_pwr(d9, "2", "GND", "down", 2.54)

        # JTAG 4-Line ESD D7 (SRV05-4)
        d7 = self.place(
            "D7", "SRV05_4", "SRV05-4", 358.14, 83.82,
            footprint="jtag_hs3:SOT-23-6", mpn="SRV05-4", lcsc="C85364", descr="JTAG 4-Line Low-Cap ESD Array SOT-23-6"
        )
        self.stub_label(d7, "1", "JTAG_TMS", "left", 5.08)
        self.stub_pwr(d7, "2", "GND", "left", 2.54)
        self.stub_label(d7, "3", "JTAG_TCK", "left", 5.08)
        self.stub_label(d7, "6", "JTAG_TDI", "right", 5.08)
        self.stub_pwr(d7, "5", "VREF", "right", 2.54)
        self.stub_label(d7, "4", "JTAG_TDO", "right", 5.08)

        # Xilinx 14-Pin 2.0mm Box Header J2
        j2 = self.place(
            "J2", "Conn_JTAG_2x7", "Xilinx_JTAG_14P_2mm", 381.00, 58.42,
            footprint="jtag_hs3:PinHeader_2x07_P2.00mm_Box", mpn="BH20-2x7P", lcsc="C2685094", descr="2x7 2.0mm Keyed Box Header (Xilinx JTAG)"
        )
        # Odd pins 1,3,5,7,9,11,13 -> GND bus
        jg_x = j2.pin_world["1"][0] - 5.08
        for op in ["1", "3", "5", "7", "9", "11", "13"]:
            self.wire(j2.pin_world[op], (jg_x, j2.pin_world[op][1]))
        self.wire((jg_x, j2.pin_world["1"][1]), (jg_x, j2.pin_world["13"][1] + 5.08))
        self.pwr("GND", jg_x, j2.pin_world["13"][1] + 5.08)

        self.stub_pwr(j2, "2", "VREF", "right", 5.08)
        self.stub_label(j2, "4", "JTAG_TMS", "right", 5.08)
        self.stub_label(j2, "6", "JTAG_TCK", "right", 5.08)
        self.stub_label(j2, "8", "JTAG_TDO", "right", 5.08)
        self.stub_label(j2, "10", "JTAG_TDI", "right", 5.08)
        self.nc(j2.pin_world["12"])
        self.stub_label(j2, "14", "PS_SRST_B", "right", 5.08)

        # ===================================================================
        # ZONE 5: UART Channel B Level Shifter (TXU0304), Voltage Jumper & 4-Pin Header
        # ===================================================================
        self.zone_box("5. UART Channel B: 1.1V-5.5V Level Shifter, VREF/3V3 Jumper & 4-Pin Header", 269.24, 144.78, 403.86, 213.36)

        # 3-Pin VREF / +3V3 Jumper J4
        j4 = self.place(
            "J4", "Conn_1x3", "VREF_SEL_3P", 289.56, 195.58,
            footprint="jtag_hs3:PinHeader_1x03_P2.54mm", mpn="PH254-1x3", lcsc="C124376", descr="1x3 2.54mm UART Voltage Select Jumper"
        )
        self.stub_pwr(j4, "1", "VREF", "left", 5.08)
        self.stub_pwr(j4, "2", "VREF_U", "left", 5.08)
        self.stub_pwr(j4, "3", "+3V3", "left", 5.08)

        # UART Level Shifter U5 (TXU0304PWR)
        u5 = self.place(
            "U5", "TXU0304PWR", "TXU0304PWR", 317.50, 172.72,
            footprint="jtag_hs3:TSSOP-14_4.4x5mm_P0.65mm", mpn="TXU0304PWR", lcsc="C2918207", descr="4-Bit 1.1V-5.5V UART Level Shifter TSSOP-14"
        )
        self.stub_pwr(u5, "1", "+3V3", "left", 5.08)
        self.stub_label(u5, "2", "FT_UART_TXD", "left", 7.62)
        self.stub_pwr(u5, "3", "GND", "left", 5.08)  # unused input A2 -> GND
        self.stub_pwr(u5, "4", "GND", "left", 5.08)  # unused input A3 -> GND
        self.stub_label(u5, "5", "FT_UART_RXD", "left", 7.62)
        self.stub_label(u5, "8", "UART_OE", "left", 7.62)
        self.stub_pwr(u5, "7", "GND", "left", 5.08)

        self.stub_pwr(u5, "14", "VREF_U", "right", 5.08)
        self.nc(u5.pin_world["12"])
        self.nc(u5.pin_world["11"])
        self.nc(u5.pin_world["6"])
        self.nc(u5.pin_world["9"])

        r19 = self.place("R19", "R_V", "10k", 307.34, 198.12, "jtag_hs3:R_0603", mpn="RC0603JR-0710KL", lcsc="C25804", descr="UART OE Pull-up 10k 0603")
        self.stub_pwr(r19, "1", "+3V3", "up", 2.54)
        self.stub_label(r19, "2", "UART_OE", "down", 2.54)

        r20 = self.place("R20", "R_H", "33R", 345.44, 167.64, "jtag_hs3:R_0603", mpn="RC0603JR-0733RL", lcsc="C23140", descr="UART TXD Series Resistor 33R 0603")
        r21 = self.place("R21", "R_H", "33R", 345.44, 175.26, "jtag_hs3:R_0603", mpn="RC0603JR-0733RL", lcsc="C23140", descr="UART RXD Protection Resistor 33R 0603")
        self.ortho_wire(u5.pin_world["13"], r20.pin_world["1"])
        self.ortho_wire(u5.pin_world["10"], r21.pin_world["1"])
        self.stub_label(r20, "2", "UART_TXD", "right", 5.08)
        self.stub_label(r21, "2", "UART_RXD", "right", 5.08)

        c28 = self.place("C28", "C_V", "100nF", 322.58, 198.12, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="U5 VCCA Decoupling 100nF 0603")
        c29 = self.place("C29", "C_V", "100nF", 332.74, 198.12, "jtag_hs3:C_0603", mpn="CL10B104KB8NNNC", lcsc="C14663", descr="VREF_U Decoupling 100nF 0603")
        c30 = self.place("C30", "C_V", "1uF", 342.90, 198.12, "jtag_hs3:C_0603", mpn="CL10A105KB8NNNC", lcsc="C15849", descr="VREF_U Bulk 1uF 0603")
        self.stub_pwr(c28, "1", "+3V3", "up", 2.54)
        self.stub_pwr(c28, "2", "GND", "down", 2.54)
        self.stub_pwr(c29, "1", "VREF_U", "up", 2.54)
        self.stub_pwr(c29, "2", "GND", "down", 2.54)
        self.stub_pwr(c30, "1", "VREF_U", "up", 2.54)
        self.stub_pwr(c30, "2", "GND", "down", 2.54)

        # UART ESD D8 (SRV05-4)
        d8 = self.place(
            "D8", "SRV05_4", "SRV05-4", 365.76, 195.58,
            footprint="jtag_hs3:SOT-23-6", mpn="SRV05-4", lcsc="C85364", descr="UART Low-Cap ESD Array SOT-23-6"
        )
        self.stub_label(d8, "1", "UART_TXD", "left", 5.08)
        self.stub_pwr(d8, "2", "GND", "left", 2.54)
        self.stub_label(d8, "3", "UART_RXD", "left", 5.08)
        self.nc(d8, "6") if False else self.nc(d8.pin_world["6"])
        self.stub_pwr(d8, "5", "VREF_U", "right", 2.54)
        self.nc(d8.pin_world["4"])

        # UART 4-Pin 2.54mm Header J3
        j3 = self.place(
            "J3", "Conn_1x4", "UART_4P_2.54mm", 386.08, 170.18,
            footprint="jtag_hs3:PinHeader_1x04_P2.54mm", mpn="PH254-1x4", lcsc="C124377", descr="1x4 2.54mm UART Header"
        )
        self.stub_pwr(j3, "1", "VREF_U", "left", 5.08)
        self.stub_label(j3, "2", "UART_TXD", "left", 5.08)
        self.stub_label(j3, "3", "UART_RXD", "left", 5.08)
        self.stub_pwr(j3, "4", "GND", "left", 5.08)

        # ===================================================================
        # ZONE 6: Status LEDs (5x), Test Points & Mounting Holes
        # ===================================================================
        self.zone_box("6. Status Indicators (PWR / READY / VREF / TX / RX), Test Points & Mounting Holes", 269.24, 218.44, 403.86, 269.24)

        # D1 PWR (Green)
        r22 = self.place("R22", "R_V", "1k", 279.40, 236.22, "jtag_hs3:R_0603", mpn="RC0603JR-071KL", lcsc="C21190", descr="LED Current Limit 1k 0603")
        d1 = self.place("D1", "LED_V", "PWR_GRN", 279.40, 251.46, "jtag_hs3:LED_0603", mpn="19-217/GHC-YR1S2/3T", lcsc="C72043", descr="Green LED 0603 (PWR)")
        self.stub_pwr(r22, "1", "+3V3", "up", 2.54)
        self.wire(r22.pin_world["2"], d1.pin_world["2"])
        self.stub_pwr(d1, "1", "GND", "down", 2.54)

        # D2 READY (Orange, active-low ~PWREN)
        r23 = self.place("R23", "R_V", "1k", 294.64, 236.22, "jtag_hs3:R_0603", mpn="RC0603JR-071KL", lcsc="C21190", descr="LED Current Limit 1k 0603")
        d2 = self.place("D2", "LED_V", "RDY_ORG", 294.64, 251.46, "jtag_hs3:LED_0603", mpn="19-217/A2C-BM2P1/3T", lcsc="C72038", descr="Orange LED 0603 (USB Ready)")
        self.stub_pwr(r23, "1", "+3V3", "up", 2.54)
        self.wire(r23.pin_world["2"], d2.pin_world["2"])
        self.stub_label(d2, "1", "FT_PWREN_N", "down", 2.54)

        # D3 VREF (Blue) driven by high-Z N-MOSFET Q1 (DMN2075U-7)
        r24 = self.place("R24", "R_H", "10k", 312.42, 251.46, "jtag_hs3:R_0603", mpn="RC0603JR-0710KL", lcsc="C25804", descr="VREF Gate Series 10k 0603")
        r25 = self.place("R25", "R_V", "1M", 320.04, 259.08, "jtag_hs3:R_0603", mpn="RC0603JR-071ML", lcsc="C22935", descr="VREF Gate Pull-down 1M 0603")
        q1 = self.place("Q1", "NMOS_SOT23", "DMN2075U-7", 327.66, 251.46, "jtag_hs3:SOT-23", mpn="DMN2075U-7", lcsc="C154909", descr="Low-Vgs(th) N-MOSFET SOT-23")
        r26 = self.place("R26", "R_V", "1k", 330.20, 231.14, "jtag_hs3:R_0603", mpn="RC0603JR-071KL", lcsc="C21190", descr="LED Current Limit 1k 0603")
        d3 = self.place("D3", "LED_V", "VREF_BLU", 330.20, 241.30, "jtag_hs3:LED_0603", mpn="19-217/BHC-ZL1M2RY/3T", lcsc="C72041", descr="Blue LED 0603 (VREF Present)")
        self.stub_pwr(r24, "1", "VREF", "left", 2.54)
        self.wire(r24.pin_world["2"], q1.pin_world["1"])
        self.wire(r25.pin_world["1"], (320.04, 251.46))
        self.stub_pwr(r25, "2", "GND", "down", 2.54)
        self.stub_pwr(r26, "1", "+3V3", "up", 2.54)
        self.wire(r26.pin_world["2"], d3.pin_world["2"])
        self.wire(d3.pin_world["1"], q1.pin_world["3"])
        self.stub_pwr(q1, "2", "GND", "down", 2.54)

        # D4 UART_TX (Yellow) & D5 UART_RX (Green)
        r27 = self.place("R27", "R_V", "1k", 347.98, 236.22, "jtag_hs3:R_0603", mpn="RC0603JR-071KL", lcsc="C21190", descr="LED Current Limit 1k 0603")
        d4 = self.place("D4", "LED_V", "TX_YEL", 347.98, 251.46, "jtag_hs3:LED_0603", mpn="19-217/Y2C-CQ2R2L/3T", lcsc="C72038", descr="Yellow LED 0603 (UART TX)")
        self.stub_pwr(r27, "1", "+3V3", "up", 2.54)
        self.wire(r27.pin_world["2"], d4.pin_world["2"])
        self.stub_label(d4, "1", "FT_UART_TXD", "down", 2.54)

        r28 = self.place("R28", "R_V", "1k", 363.22, 236.22, "jtag_hs3:R_0603", mpn="RC0603JR-071KL", lcsc="C21190", descr="LED Current Limit 1k 0603")
        d5 = self.place("D5", "LED_V", "RX_GRN", 363.22, 251.46, "jtag_hs3:LED_0603", mpn="19-217/GHC-YR1S2/3T", lcsc="C72043", descr="Green LED 0603 (UART RX)")
        self.stub_pwr(r28, "1", "+3V3", "up", 2.54)
        self.wire(r28.pin_world["2"], d5.pin_world["2"])
        self.stub_label(d5, "1", "FT_UART_RXD", "down", 2.54)

        # Test Points TP1..TP5
        for idx, (tref, tval, tnet, is_pwr) in enumerate([
            ("TP1", "POR_B", "JTAG_POR_B", False),
            ("TP2", "+3V3", "+3V3", True),
            ("TP3", "+1V8", "+1V8", True),
            ("TP4", "VREF", "VREF", True),
            ("TP5", "GND", "GND", True),
        ]):
            tx = 378.46 + (idx % 3) * 10.16
            ty = 233.68 + (idx // 3) * 15.24
            tp = self.place(tref, "TestPoint", tval, tx, ty, "jtag_hs3:TestPoint_1.2mm", in_bom=False, on_board=True)
            if is_pwr:
                self.stub_pwr(tp, "1", tnet, "down", 2.54)
            else:
                self.stub_label(tp, "1", tnet, "down", 2.54)

        # Mounting Holes H1..H4 (placed neatly in bottom-left area below Zone 3)
        self.zone_box("7. Mechanical Mounting Holes (4x M2.5 NPTH)", 15.24, 218.44, 152.40, 269.24)
        for i in range(4):
            self.place(f"H{i+1}", "MountingHole", "M2.5_NPTH", 35.56 + i * 25.40, 243.84, "jtag_hs3:MountingHole_2.7mm_M2.5", in_bom=False, on_board=True)

        self.compute_junctions()

    # -----------------------------------------------------------------------
    # Automated Connectivity Extraction & Verification (ERC-style Audit)
    # -----------------------------------------------------------------------
    def extract_and_verify_netlist(self) -> dict[str, list[tuple[str, str]]]:
        """Build exact connectivity graph from schematic coordinates and verify every rule."""
        parent: dict[str, str] = {}

        def find(k: str) -> str:
            while parent.get(k, k) != k:
                parent[k] = parent.get(parent[k], parent[k])
                k = parent[k]
            return k

        def union(a: str, b: str) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        def pt_key(p: tuple[float, float]) -> str:
            return f"PT:{p[0]:.2f},{p[1]:.2f}"

        # 1. Wires connect endpoints and any interior junction/point
        all_pts: set[tuple[float, float]] = set()
        for a, b in self.wires:
            all_pts.add(a)
            all_pts.add(b)
            union(pt_key(a), pt_key(b))
        for s in self.placed:
            for pt in s.pin_world.values():
                all_pts.add(pt)
        for name, lx, ly, _ in self.labels:
            all_pts.add((lx, ly))

        # Interior intersections (wire T-junctions)
        for p in all_pts:
            for a, b in self.wires:
                if a == p or b == p:
                    continue
                if a[0] == b[0] == p[0] and min(a[1], b[1]) < p[1] < max(a[1], b[1]):
                    union(pt_key(a), pt_key(p))
                elif a[1] == b[1] == p[1] and min(a[0], b[0]) < p[0] < max(a[0], b[0]):
                    union(pt_key(a), pt_key(p))

        # 2. Labels & Power symbols connect globally by net name
        for name, lx, ly, _ in self.labels:
            union(f"NET:{name}", pt_key((lx, ly)))
        for s in self.placed:
            if s.is_power and s.lib_sym != "PWR_FLAG":
                union(f"NET:{s.value}", pt_key(s.pin_world["1"]))

        # 3. Assign every placed component pin to its connected component
        group_names: dict[str, set[str]] = defaultdict(set)
        for name, lx, ly, _ in self.labels:
            group_names[find(pt_key((lx, ly)))].add(name)
        for s in self.placed:
            if s.is_power and s.lib_sym != "PWR_FLAG":
                group_names[find(pt_key(s.pin_world["1"]))].add(s.value)

        # Verify no two distinct power/label names accidentally shorted together!
        for grp, names in group_names.items():
            if len(names) > 1:
                raise AssertionError(f"SHORT DETECTED between distinct nets: {sorted(names)}")

        # Map each board component pin -> net name
        nc_set = set(self.no_connects)
        net_to_pins: dict[str, list[tuple[str, str]]] = defaultdict(list)
        anon_idx = 0
        grp_to_net: dict[str, str] = {}

        # Verify no duplicate references
        refs = [s.ref for s in self.placed]
        assert len(refs) == len(set(refs)), f"Duplicate reference designator found!"

        for s in self.placed:
            if s.is_power or not s.on_board:
                continue
            for pnum, pt in s.pin_world.items():
                if pt in nc_set:
                    continue
                grp = find(pt_key(pt))
                if grp not in grp_to_net:
                    if grp in group_names:
                        grp_to_net[grp] = next(iter(group_names[grp]))
                    else:
                        anon_idx += 1
                        grp_to_net[grp] = f"Net-({s.ref}-Pad{pnum})"
                net_to_pins[grp_to_net[grp]].append((s.ref, pnum))

        # Verify no accidental single-pin dangling nets
        for net, plist in net_to_pins.items():
            if len(plist) < 2:
                raise AssertionError(f"FLOATING / SINGLE-PIN NET detected: {net} -> {plist}")

        # Verify critical expected connections
        def pins_on(net: str) -> set[tuple[str, str]]:
            return set(net_to_pins.get(net, []))

        assert ("U1", "16") in pins_on("FT_TCK") and ("U4", "2") in pins_on("FT_TCK")
        assert ("U1", "17") in pins_on("FT_TDI") and ("U4", "3") in pins_on("FT_TDI")
        assert ("U1", "18") in pins_on("FT_TDO") and ("U4", "5") in pins_on("FT_TDO")
        assert ("U1", "19") in pins_on("FT_TMS") and ("U4", "4") in pins_on("FT_TMS")
        assert ("U1", "22") in pins_on("JTAG_OE_B") and ("U7", "2") in pins_on("JTAG_OE_B")
        assert ("U7", "4") in pins_on("JTAG_OE") and ("U4", "8") in pins_on("JTAG_OE")
        assert ("U1", "24") in pins_on("JTAG_SRST_B") and ("U6", "2") in pins_on("JTAG_SRST_B")
        assert ("U1", "38") in pins_on("FT_UART_TXD") and ("U5", "2") in pins_on("FT_UART_TXD")
        assert ("U1", "39") in pins_on("FT_UART_RXD") and ("U5", "5") in pins_on("FT_UART_RXD")
        assert ("U1", "49") in pins_on("+1V8") and {"12", "37", "64"}.issubset({p for r, p in pins_on("+1V8") if r == "U1"})
        assert ("U1", "63") in pins_on("EE_CS") and ("U3", "5") in pins_on("EE_CS")
        assert ("U1", "62") in pins_on("EE_CLK") and ("U3", "4") in pins_on("EE_CLK")
        assert ("U1", "61") in pins_on("EE_DATA") and ("U3", "3") in pins_on("EE_DATA")
        assert ("J2", "2") in pins_on("VREF") and ("U4", "14") in pins_on("VREF")
        assert ("J2", "4") in pins_on("JTAG_TMS") and ("J2", "6") in pins_on("JTAG_TCK")
        assert ("J2", "8") in pins_on("JTAG_TDO") and ("J2", "10") in pins_on("JTAG_TDI")
        assert ("J2", "14") in pins_on("PS_SRST_B") and ("D9", "1") in pins_on("PS_SRST_B")
        assert ("J3", "2") in pins_on("UART_TXD") and ("J3", "3") in pins_on("UART_RXD")
        assert ("J4", "1") in pins_on("VREF") and ("J4", "2") in pins_on("VREF_U") and ("J4", "3") in pins_on("+3V3")

        # Assert JTAG and UART series-termination buffered segments are strictly isolated 2-pin nets!
        for upin, rref in [("13", "R13"), ("12", "R14"), ("11", "R15"), ("10", "R18")]:
            matched = [n for n, pl in net_to_pins.items() if ("U4", upin) in pl]
            assert len(matched) == 1 and set(net_to_pins[matched[0]]) == {("U4", upin), (rref, "1")}, f"U4.{upin} net error: {matched}"
        for upin, rref in [("13", "R20"), ("10", "R21")]:
            matched = [n for n, pl in net_to_pins.items() if ("U5", upin) in pl]
            assert len(matched) == 1 and set(net_to_pins[matched[0]]) == {("U5", upin), (rref, "1")}, f"U5.{upin} net error: {matched}"

        return dict(net_to_pins)

    # -----------------------------------------------------------------------
    # Serialize to KiCad 8/9/10 S-Expression (.kicad_sch)
    # -----------------------------------------------------------------------
    def render_kicad_sch(self) -> str:
        lines: list[str] = [
            "(kicad_sch",
            "  (version 20231120)",
            '  (generator "jtag_hs3_gen")',
            '  (generator_version "1.0")',
            f'  (uuid "{ROOT_SHEET_UUID}")',
            '  (paper "A3")',
            "  (title_block",
            '    (title "Xilinx JTAG + UART Debugger (FT2232HL)")',
            '    (date "2026-12-14")',
            '    (rev "1.0")',
            '    (company "Open Hardware")',
            '    (comment 1 "AMD/Xilinx UG908 program_ftdi Native | 1.1V-5.5V Dual TXU0304")',
            '    (comment 2 "100% Hand-Solderable (LQFP-64, TSSOP-14, SOT-23, 0603)")',
            "  )",
            "  (lib_symbols",
        ]

        # Embed every used symbol with "jtag_hs3:" prefix on outer symbol ONLY
        for sym_name in sorted(self.used_lib_syms):
            raw = self.syms_sexp[sym_name]
            prefixed = raw.replace(f'(symbol "{sym_name}"', f'(symbol "jtag_hs3:{sym_name}"', 1)
            for ln in prefixed.splitlines():
                lines.append("  " + ln)

        lines.append("  )")

        # Zone rectangles & titles
        for i, (x1, y1, x2, y2) in enumerate(self.boxes):
            lines.append(
                f'  (rectangle (start {x1:.2f} {y1:.2f}) (end {x2:.2f} {y2:.2f})\n'
                f'    (stroke (width 0.254) (type dash) (color 80 120 180 1))\n'
                f'    (fill (type none))\n'
                f'    (uuid "{det_uuid(f"box_{i}")}")\n'
                f'  )'
            )
        for i, (txt, tx, ty, sz) in enumerate(self.texts):
            lines.append(
                f'  (text "{txt}" (exclude_from_sim no) (at {tx:.2f} {ty:.2f} 0)\n'
                f'    (effects (font (size {sz:.2f} {sz:.2f}) (bold yes)) (justify left))\n'
                f'    (uuid "{det_uuid(f"txt_{i}")}")\n'
                f'  )'
            )

        # Wires
        for i, ((x1, y1), (x2, y2)) in enumerate(self.wires):
            lines.append(
                f'  (wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f}))\n'
                f'    (stroke (width 0) (type default))\n'
                f'    (uuid "{det_uuid(f"w_{i}_{x1}_{y1}_{x2}_{y2}")}")\n'
                f'  )'
            )

        # Junctions
        for i, (jx, jy) in enumerate(self.junctions):
            lines.append(
                f'  (junction (at {jx:.2f} {jy:.2f}) (diameter 0) (color 0 0 0 0)\n'
                f'    (uuid "{det_uuid(f"j_{i}_{jx}_{jy}")}")\n'
                f'  )'
            )

        # No-connect flags
        for i, (nx, ny) in enumerate(self.no_connects):
            lines.append(f'  (no_connect (at {nx:.2f} {ny:.2f}) (uuid "{det_uuid(f"nc_{i}_{nx}_{ny}")}"))')

        # Labels
        for i, (name, lx, ly, ang) in enumerate(self.labels):
            just = "left bottom" if ang == 0 else ("right bottom" if ang == 180 else "left bottom")
            lines.append(
                f'  (label "{name}" (at {lx:.2f} {ly:.2f} {ang}) (fields_autoplaced yes)\n'
                f'    (effects (font (size 1.15 1.15)) (justify {just}))\n'
                f'    (uuid "{det_uuid(f"lbl_{i}_{name}_{lx}_{ly}")}")\n'
                f'  )'
            )

        # Placed symbols
        for s in self.placed:
            suuid = det_uuid(f"sym_{s.ref}")
            in_bom = "yes" if s.in_bom else "no"
            on_board = "yes" if s.on_board else "no"
            ref_hide = " (hide yes)" if s.is_power else ""
            val_y = s.y + 3.81 if (s.is_power and s.lib_sym == "GND") else (s.y - 3.55 if s.is_power else s.y + 1.5)
            ref_y = s.y - 1.5 if not s.is_power else s.y + 5.0
            lines.append(f'  (symbol (lib_id "jtag_hs3:{s.lib_sym}") (at {s.x:.2f} {s.y:.2f} 0) (unit 1)')
            lines.append(f'    (exclude_from_sim no) (in_bom {in_bom}) (on_board {on_board}) (dnp no) (fields_autoplaced yes)')
            lines.append(f'    (uuid "{suuid}")')
            lines.append(f'    (property "Reference" "{s.ref}" (at {s.x + 2.0:.2f} {ref_y:.2f} 0) (effects (font (size 1.27 1.27)){ref_hide}))')
            lines.append(f'    (property "Value" "{s.value}" (at {s.x + 2.0:.2f} {val_y:.2f} 0) (effects (font (size 1.27 1.27))))')
            lines.append(f'    (property "Footprint" "{s.footprint}" (at {s.x:.2f} {s.y:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
            lines.append(f'    (property "Datasheet" "~" (at {s.x:.2f} {s.y:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
            if s.mpn:
                lines.append(f'    (property "MPN" "{s.mpn}" (at {s.x:.2f} {s.y:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
            if s.lcsc:
                lines.append(f'    (property "LCSC" "{s.lcsc}" (at {s.x:.2f} {s.y:.2f} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
            for pnum in s.pin_world.keys():
                lines.append(f'    (pin "{pnum}" (uuid "{det_uuid(f"pin_{s.ref}_{pnum}")}"))')
            lines.append("    (instances")
            lines.append('      (project "jtag_hs3"')
            lines.append(f'        (path "/{ROOT_SHEET_UUID}" (reference "{s.ref}") (unit 1))')
            lines.append("      )")
            lines.append("    )")
            lines.append("  )")

        lines.append("  (sheet_instances")
        lines.append('    (path "/" (page "1"))')
        lines.append("  )")
        lines.append(")")
        return "\n".join(lines) + "\n"

    def write_bom(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        grouped: dict[tuple[str, str, str, str], list[str]] = defaultdict(list)
        descrs: dict[tuple[str, str, str, str], str] = {}
        for s in self.placed:
            if not s.in_bom:
                continue
            fp = s.footprint.replace("jtag_hs3:", "")
            key = (s.value, fp, s.mpn, s.lcsc)
            grouped[key].append(s.ref)
            descrs[key] = s.descr

        with path.open("w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["Designator", "Qty", "Value", "Footprint", "MPN", "LCSC", "Description"])
            for key, refs in sorted(grouped.items(), key=lambda kv: kv[1][0]):
                val, fp, mpn, lcsc = key
                w.writerow([", ".join(refs), len(refs), val, fp, mpn, lcsc, descrs[key]])


def main() -> None:
    sb = SchematicBuilder()
    sb.build_circuit()
    netlist = sb.extract_and_verify_netlist()

    sch_path = HW_DIR / "jtag_hs3.kicad_sch"
    sch_path.write_text(sb.render_kicad_sch(), encoding="utf-8")

    # Export verified netlist + components JSON for PCB generator (single source of truth)
    comps = [
        {
            "ref": s.ref,
            "value": s.value,
            "footprint": s.footprint.replace("jtag_hs3:", ""),
            "on_board": s.on_board,
            "in_bom": s.in_bom,
        }
        for s in sb.placed
        if s.on_board and not s.is_power
    ]
    out_data = {"components": comps, "nets": {k: sorted(v) for k, v in sorted(netlist.items())}}
    (ROOT / "scripts" / "netlist.json").write_text(json.dumps(out_data, indent=2), encoding="utf-8")

    sb.write_bom(ROOT / "manufacturing" / "bom.csv")

    print(f"Schematic generated: {sch_path}")
    print(f"Verified board components: {len(comps)} | Verified electrical nets: {len(netlist)} | Junctions: {len(sb.junctions)} | No-connects: {len(sb.no_connects)}")
    print("ALL automated electrical & ERC connectivity assertions PASSED (0 shorts, 0 floating pins)!")


if __name__ == "__main__":
    main()
