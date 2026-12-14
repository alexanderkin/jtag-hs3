#!/usr/bin/env python3
"""Generate KiCad 10 compatible project file, lib tables, self-contained symbol library,
and IPC/datasheet-verified footprint library for the FT2232HL Xilinx JTAG+UART Debugger.
"""

from __future__ import annotations

import json
import math
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HW_DIR = ROOT / "hardware"
LIB_DIR = HW_DIR / "libraries"
FP_DIR = LIB_DIR / "jtag_hs3.pretty"

NAMESPACE = uuid.UUID("7a4f21c0-8d5e-4c72-9b11-1029384756ab")


def det_uuid(name: str) -> str:
    return str(uuid.uuid5(NAMESPACE, name))


# ---------------------------------------------------------------------------
# 1. KiCad Project (.kicad_pro) & Library Tables
# ---------------------------------------------------------------------------
def write_project_files() -> None:
    HW_DIR.mkdir(parents=True, exist_ok=True)
    LIB_DIR.mkdir(parents=True, exist_ok=True)
    FP_DIR.mkdir(parents=True, exist_ok=True)

    pro = {
        "board": {
            "3dviewports": [],
            "design_settings": {
                "defaults": {
                    "board_outline_line_width": 0.1,
                    "copper_line_width": 0.2,
                    "copper_text_italic": False,
                    "copper_text_size_h": 1.5,
                    "copper_text_size_v": 1.5,
                    "copper_text_thickness": 0.3,
                    "copper_text_upright": False,
                    "courtyard_line_width": 0.05,
                    "dimension_precision": 4,
                    "dimension_units": 3,
                    "fab_line_width": 0.1,
                    "fab_text_italic": False,
                    "fab_text_size_h": 1.0,
                    "fab_text_size_v": 1.0,
                    "fab_text_thickness": 0.15,
                    "fab_text_upright": False,
                    "other_line_width": 0.1,
                    "other_text_italic": False,
                    "other_text_size_h": 1.0,
                    "other_text_size_v": 1.0,
                    "other_text_thickness": 0.15,
                    "other_text_upright": False,
                    "pads": {
                        "drill": 0.8,
                        "height": 1.5,
                        "width": 1.5,
                    },
                    "silk_line_width": 0.12,
                    "silk_text_italic": False,
                    "silk_text_size_h": 1.0,
                    "silk_text_size_v": 1.0,
                    "silk_text_thickness": 0.15,
                    "silk_text_upright": True,
                    "zones": {"min_clearance": 0.2},
                },
                "diff_pair_dimensions": [],
                "drc_exclusions": [],
                "rules": {
                    "allow_blind_buried_vias": False,
                    "allow_microvias": False,
                    "max_error": 0.005,
                    "min_clearance": 0.127,
                    "min_connection": 0.0,
                    "min_copper_edge_clearance": 0.3,
                    "min_groove_width": 0.0,
                    "min_hole_clearance": 0.2,
                    "min_hole_to_hole": 0.25,
                    "min_microvia_diameter": 0.2,
                    "min_microvia_drill": 0.1,
                    "min_resolved_spokes": 2,
                    "min_silk_clearance": 0.0,
                    "min_text_height": 0.8,
                    "min_text_thickness": 0.12,
                    "min_through_hole_diameter": 0.25,
                    "min_track_width": 0.127,
                    "min_via_annular_width": 0.125,
                    "min_via_diameter": 0.5,
                    "solder_mask_clearance": 0.05,
                    "solder_mask_min_width": 0.0,
                    "solder_paste_clearance": 0.0,
                    "solder_paste_margin_ratio": 0.0,
                    "use_height_for_length_calcs": True,
                },
                "track_widths": [0.0, 0.15, 0.2, 0.25, 0.4, 0.6],
                "via_dimensions": [{"diameter": 0.6, "drill": 0.3}],
            },
            "layer_presets": [],
        },
        "boards": [],
        "cvpcb": {"equivalence_files": []},
        "erc": {
            "erc_exclusions": [],
            "meta": {"version": 0},
            "pin_map": [
                [0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 2],
                [0, 2, 0, 1, 0, 0, 1, 0, 2, 0, 1, 2],
                [0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 1, 2],
                [0, 1, 0, 0, 0, 0, 1, 1, 2, 1, 1, 2],
                [0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 2],
                [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2],
                [1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 2],
                [0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 2],
                [0, 2, 1, 2, 0, 0, 1, 0, 2, 0, 1, 2],
                [0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 2],
                [0, 1, 1, 1, 0, 0, 1, 0, 1, 0, 1, 2],
                [2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2],
            ],
            "rule_severities": {
                "bus_definition_conflict": "error",
                "bus_entry_needed": "error",
                "bus_to_bus_conflict": "error",
                "bus_to_net_conflict": "error",
                "conflicting_netclasses": "error",
                "different_unit_footprint": "error",
                "different_unit_net": "error",
                "duplicate_reference": "error",
                "duplicate_sheet_names": "error",
                "endpoint_off_grid": "warning",
                "extra_units": "error",
                "global_label_dangling": "warning",
                "hier_label_mismatch": "error",
                "label_dangling": "error",
                "lib_symbol_issues": "warning",
                "missing_bidi_pin": "warning",
                "missing_input_pin": "warning",
                "missing_power_pin": "error",
                "missing_unit": "warning",
                "multiple_net_names": "warning",
                "net_not_bus_member": "error",
                "no_connect_connected": "warning",
                "no_connect_dangling": "warning",
                "pin_not_connected": "error",
                "pin_not_driven": "error",
                "pin_to_pin": "warning",
                "power_pin_not_driven": "error",
                "similar_labels": "warning",
                "simulation_model_issue": "ignore",
                "single_global_label": "ignore",
                "unannotated": "error",
                "unit_value_mismatch": "error",
                "unresolved_variable": "error",
                "wire_dangling": "error",
            },
        },
        "libraries": {"pinned_footprint_libs": ["jtag_hs3"], "pinned_symbol_libs": ["jtag_hs3"]},
        "meta": {"filename": "jtag_hs3.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {
                    "bus_width": 12,
                    "clearance": 0.15,
                    "diff_pair_gap": 0.15,
                    "diff_pair_via_gap": 0.25,
                    "diff_pair_width": 0.15,
                    "line_style": 0,
                    "microvia_diameter": 0.3,
                    "microvia_drill": 0.1,
                    "name": "Default",
                    "pcb_color": "rgba(0, 0, 0, 0.000)",
                    "schematic_color": "rgba(0, 0, 0, 0.000)",
                    "track_width": 0.2,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                    "wire_width": 6,
                },
                {
                    "bus_width": 12,
                    "clearance": 0.2,
                    "diff_pair_gap": 0.2,
                    "diff_pair_via_gap": 0.25,
                    "diff_pair_width": 0.2,
                    "line_style": 0,
                    "microvia_diameter": 0.3,
                    "microvia_drill": 0.1,
                    "name": "Power",
                    "pcb_color": "rgba(0, 0, 0, 0.000)",
                    "schematic_color": "rgba(0, 0, 0, 0.000)",
                    "track_width": 0.4,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                    "wire_width": 6,
                },
                {
                    "bus_width": 12,
                    "clearance": 0.2,
                    "diff_pair_gap": 0.15,
                    "diff_pair_via_gap": 0.25,
                    "diff_pair_width": 0.15,
                    "line_style": 0,
                    "microvia_diameter": 0.3,
                    "microvia_drill": 0.1,
                    "name": "USB_Diff_90R",
                    "pcb_color": "rgba(0, 0, 0, 0.000)",
                    "schematic_color": "rgba(0, 0, 0, 0.000)",
                    "track_width": 0.15,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                    "wire_width": 6,
                },
            ],
            "meta": {"version": 3},
            "net_colors": None,
            "netclass_assignments": {
                "+1V8": ["Power"],
                "+3V3": ["Power"],
                "+3V3_PHY": ["Power"],
                "+3V3_PLL": ["Power"],
                "+5V_F": ["Power"],
                "+5V_PROT": ["Power"],
                "+5V_USB": ["Power"],
                "GND": ["Power"],
                "USB_DN": ["USB_Diff_90R"],
                "USB_DN_CON": ["USB_Diff_90R"],
                "USB_DP": ["USB_Diff_90R"],
                "USB_DP_CON": ["USB_Diff_90R"],
                "VREF": ["Power"],
                "VREF_U": ["Power"],
            },
            "netclass_patterns": [],
        },
        "pcbnew": {"last_paths": {}, "page_layout_descr_file": ""},
        "schematic": {
            "drawing": {
                "dashed_lines_dash_length_ratio": 12.0,
                "dashed_lines_gap_length_ratio": 3.0,
                "default_line_thickness": 6.0,
                "default_text_size": 50.0,
                "field_names": [],
                "intersheets_ref_own_page": False,
                "intersheets_ref_prefix": "",
                "intersheets_ref_short": False,
                "intersheets_ref_show": False,
                "intersheets_ref_suffix": "",
                "junction_size_choice": 3,
                "label_size_ratio": 0.375,
                "operating_point_overlay_i_precision": 3,
                "operating_point_overlay_i_range": "~A",
                "operating_point_overlay_v_precision": 3,
                "operating_point_overlay_v_range": "~V",
                "overbar_offset_ratio": 1.23,
                "pin_symbol_size": 25.0,
                "text_offset_ratio": 0.15,
            },
            "legacy_lib_dir": "",
            "legacy_lib_list": [],
            "meta": {"version": 1},
            "net_format_name": "",
            "page_layout_descr_file": "",
            "plot_directory": "",
            "spice_current_sheet_as_root": False,
            "spice_external_command": 'spice "$INPUT"',
            "spice_model_current_sheet_as_root": True,
            "spice_save_all_currents": False,
            "spice_save_all_dissipations": False,
            "spice_save_all_voltages": False,
            "subpart_first_id": 65,
            "subpart_id_separator": 0,
        },
        "sheets": [[det_uuid("root_sheet"), "Root"]],
        "text_variables": {},
    }
    (HW_DIR / "jtag_hs3.kicad_pro").write_text(json.dumps(pro, indent=2), encoding="utf-8")

    (HW_DIR / "sym-lib-table").write_text(
        '(sym_lib_table\n'
        '  (version 7)\n'
        '  (lib (name "jtag_hs3")(type "KiCad")(uri "${KIPRJMOD}/libraries/jtag_hs3.kicad_sym")(options "")(descr "Local Xilinx JTAG+UART symbols"))\n'
        ')\n',
        encoding="utf-8",
    )

    (HW_DIR / "fp-lib-table").write_text(
        '(fp_lib_table\n'
        '  (version 7)\n'
        '  (lib (name "jtag_hs3")(type "KiCad")(uri "${KIPRJMOD}/libraries/jtag_hs3.pretty")(options "")(descr "Local Xilinx JTAG+UART footprints"))\n'
        ')\n',
        encoding="utf-8",
    )


# ---------------------------------------------------------------------------
# 2. Symbol Library (.kicad_sym) — ALL symbols designed cleanly on 2.54mm grid
# ---------------------------------------------------------------------------
def _prop(key: str, val: str, x: float, y: float, hide: bool = False, justify: str = "") -> str:
    h = " (hide yes)" if hide else ""
    j = f" (justify {justify})" if justify else ""
    return (
        f'    (property "{key}" "{val}" (at {x:.2f} {y:.2f} 0)\n'
        f'      (effects (font (size 1.27 1.27)){j}{h})\n'
        f'    )'
    )


def _pin(ptype: str, x: float, y: float, angle: int, length: float, name: str, num: str) -> str:
    return (
        f'      (pin {ptype} line (at {x:.2f} {y:.2f} {angle}) (length {length:.2f})\n'
        f'        (name "{name}" (effects (font (size 1.016 1.016))))\n'
        f'        (number "{num}" (effects (font (size 1.016 1.016))))\n'
        f'      )'
    )


def _rect(x1: float, y1: float, x2: float, y2: float, fill: str = "background", width: float = 0.254) -> str:
    return (
        f'      (rectangle (start {x1:.2f} {y1:.2f}) (end {x2:.2f} {y2:.2f})\n'
        f'        (stroke (width {width}) (type default)) (fill (type {fill}))\n'
        f'      )'
    )


def _poly(pts: list[tuple[float, float]], fill: str = "none", width: float = 0.254) -> str:
    pstr = " ".join(f"(xy {x:.2f} {y:.2f})" for x, y in pts)
    return (
        f'      (polyline (pts {pstr})\n'
        f'        (stroke (width {width}) (type default)) (fill (type {fill}))\n'
        f'      )'
    )


def _circle(cx: float, cy: float, r: float, fill: str = "none", width: float = 0.254) -> str:
    return (
        f'      (circle (center {cx:.2f} {cy:.2f}) (radius {r:.2f})\n'
        f'        (stroke (width {width}) (type default)) (fill (type {fill}))\n'
        f'      )'
    )


def build_box_ic(
    sym_name: str,
    ref_prefix: str,
    value: str,
    footprint: str,
    left_pins: list[tuple[str, str, str]],   # (num, name, ptype)
    right_pins: list[tuple[str, str, str]],  # (num, name, ptype)
    half_w: float = 10.16,
    pin_pitch: float = 2.54,
    pin_len: float = 2.54,
) -> tuple[str, dict[str, tuple[float, float]]]:
    """Create a clean rectangular IC symbol; returns (sexp_string, pin_map{num: (px, py)})."""
    n_max = max(len(left_pins), len(right_pins), 1)
    top_y = ((n_max - 1) / 2.0) * pin_pitch
    # snap top_y to 2.54mm grid
    top_y = math.ceil(top_y / 2.54) * 2.54
    box_top = top_y + 2.54
    box_bot = top_y - (n_max - 1) * pin_pitch - 2.54

    pin_coords: dict[str, tuple[float, float]] = {}
    pins_sexp: list[str] = []

    for i, (num, name, ptype) in enumerate(left_pins):
        py = top_y - i * pin_pitch
        px = -(half_w + pin_len)
        pin_coords[num] = (px, py)
        pins_sexp.append(_pin(ptype, px, py, 0, pin_len, name, num))

    for i, (num, name, ptype) in enumerate(right_pins):
        py = top_y - i * pin_pitch
        px = +(half_w + pin_len)
        pin_coords[num] = (px, py)
        pins_sexp.append(_pin(ptype, px, py, 180, pin_len, name, num))

    body = "\n".join(
        [
            f'  (symbol "{sym_name}" (in_bom yes) (on_board yes)',
            _prop("Reference", ref_prefix, -half_w, box_top + 1.5, False, "left"),
            _prop("Value", value, half_w, box_top + 1.5, False, "right"),
            _prop("Footprint", footprint, 0, box_bot - 2.0, True),
            _prop("Datasheet", "~", 0, box_bot - 4.0, True),
            f'    (symbol "{sym_name}_0_1"',
            _rect(-half_w, box_top, half_w, box_bot, "background"),
            "    )",
            f'    (symbol "{sym_name}_1_1"',
            *pins_sexp,
            "    )",
            "  )",
        ]
    )
    return body, pin_coords


def build_power_sym(name: str, is_gnd: bool = False) -> tuple[str, dict[str, tuple[float, float]]]:
    if is_gnd:
        gfx = [
            _poly([(0, 0), (0, -1.27), (1.27, -1.27), (0, -2.54), (-1.27, -1.27), (0, -1.27)]),
        ]
        val_y = -3.81
        pin_angle = 90
    else:
        gfx = [
            _poly([(-0.762, 1.27), (0, 2.54), (0.762, 1.27)]),
            _poly([(0, 0), (0, 2.54)]),
        ]
        val_y = 3.556
        pin_angle = 270

    body = "\n".join(
        [
            f'  (symbol "{name}" (power) (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
            _prop("Reference", "#PWR", 0, -6.35 if is_gnd else 6.35, True),
            _prop("Value", name, 0, val_y, False),
            _prop("Footprint", "", 0, 0, True),
            _prop("Datasheet", "", 0, 0, True),
            f'    (symbol "{name}_0_1"',
            *gfx,
            "    )",
            f'    (symbol "{name}_1_1"',
            _pin("power_in", 0, 0, pin_angle, 0, name, "1"),
            "    )",
            "  )",
        ]
    )
    return body, {"1": (0.0, 0.0)}


def build_pwr_flag() -> tuple[str, dict[str, tuple[float, float]]]:
    body = "\n".join(
        [
            '  (symbol "PWR_FLAG" (power) (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
            _prop("Reference", "#FLG", 0, 1.905, True),
            _prop("Value", "PWR_FLAG", 0, 3.81, False),
            _prop("Footprint", "", 0, 0, True),
            _prop("Datasheet", "", 0, 0, True),
            '    (symbol "PWR_FLAG_0_1"',
            _poly([(0, 0), (0, 1.27), (-1.016, 1.905), (0, 2.54), (1.016, 1.905), (0, 1.27)]),
            "    )",
            '    (symbol "PWR_FLAG_1_1"',
            _pin("power_out", 0, 0, 90, 0, "pwr", "1"),
            "    )",
            "  )",
        ]
    )
    return body, {"1": (0.0, 0.0)}


def build_all_symbols() -> tuple[dict[str, str], dict[str, dict[str, tuple[float, float]]]]:
    """Return (symbol_sexp_dict, symbol_pin_coords_dict)."""
    syms: dict[str, str] = {}
    pins: dict[str, dict[str, tuple[float, float]]] = {}

    def add(name: str, res: tuple[str, dict[str, tuple[float, float]]]) -> None:
        syms[name], pins[name] = res

    # Power symbols
    add("GND", build_power_sym("GND", is_gnd=True))
    for pwr in ["+5V_USB", "+5V_PROT", "+5V_F", "+3V3", "+3V3_PHY", "+3V3_PLL", "+1V8", "VREF", "VREF_U"]:
        add(pwr, build_power_sym(pwr, is_gnd=False))
    add("PWR_FLAG", build_pwr_flag())

    # Passive 2-pin symbols (vertical & horizontal versions so we ALWAYS place at angle=0!)
    # Vertical Resistor R_V: Pin 1 at (0, +5.08), Pin 2 at (0, -5.08)
    add(
        "R_V",
        (
            "\n".join(
                [
                    '  (symbol "R_V" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
                    _prop("Reference", "R", 1.778, 1.27, False, "left"),
                    _prop("Value", "R", 1.778, -1.27, False, "left"),
                    _prop("Footprint", "jtag_hs3:R_0603", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "R_V_0_1"',
                    _rect(-1.016, 2.54, 1.016, -2.54, "none"),
                    "    )",
                    '    (symbol "R_V_1_1"',
                    _pin("passive", 0, 5.08, 270, 2.54, "~", "1"),
                    _pin("passive", 0, -5.08, 90, 2.54, "~", "2"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (0.0, 5.08), "2": (0.0, -5.08)},
        ),
    )

    # Horizontal Resistor R_H: Pin 1 at (-5.08, 0), Pin 2 at (+5.08, 0)
    add(
        "R_H",
        (
            "\n".join(
                [
                    '  (symbol "R_H" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
                    _prop("Reference", "R", 0, 2.032, False),
                    _prop("Value", "R", 0, -2.032, False),
                    _prop("Footprint", "jtag_hs3:R_0603", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "R_H_0_1"',
                    _rect(-2.54, 1.016, 2.54, -1.016, "none"),
                    "    )",
                    '    (symbol "R_H_1_1"',
                    _pin("passive", -5.08, 0, 0, 2.54, "~", "1"),
                    _pin("passive", 5.08, 0, 180, 2.54, "~", "2"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (-5.08, 0.0), "2": (5.08, 0.0)},
        ),
    )

    # Vertical Capacitor C_V: Pin 1 at (0, +5.08), Pin 2 at (0, -5.08)
    add(
        "C_V",
        (
            "\n".join(
                [
                    '  (symbol "C_V" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
                    _prop("Reference", "C", 2.032, 1.27, False, "left"),
                    _prop("Value", "C", 2.032, -1.27, False, "left"),
                    _prop("Footprint", "jtag_hs3:C_0603", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "C_V_0_1"',
                    _poly([(-1.778, 0.762), (1.778, 0.762)], width=0.508),
                    _poly([(-1.778, -0.762), (1.778, -0.762)], width=0.508),
                    _poly([(0, 2.54), (0, 0.762)]),
                    _poly([(0, -2.54), (0, -0.762)]),
                    "    )",
                    '    (symbol "C_V_1_1"',
                    _pin("passive", 0, 5.08, 270, 2.54, "~", "1"),
                    _pin("passive", 0, -5.08, 90, 2.54, "~", "2"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (0.0, 5.08), "2": (0.0, -5.08)},
        ),
    )

    # Horizontal Ferrite Bead FB_H: Pin 1 at (-5.08, 0), Pin 2 at (+5.08, 0)
    add(
        "FB_H",
        (
            "\n".join(
                [
                    '  (symbol "FB_H" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
                    _prop("Reference", "FB", 0, 2.032, False),
                    _prop("Value", "600R@100MHz", 0, -2.032, False),
                    _prop("Footprint", "jtag_hs3:FB_0603", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "FB_H_0_1"',
                    _rect(-2.54, 1.016, 2.54, -1.016, "outline"),
                    _poly([(-2.54, -1.016), (2.54, 1.016)]),
                    "    )",
                    '    (symbol "FB_H_1_1"',
                    _pin("passive", -5.08, 0, 0, 2.54, "~", "1"),
                    _pin("passive", 5.08, 0, 180, 2.54, "~", "2"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (-5.08, 0.0), "2": (5.08, 0.0)},
        ),
    )

    # Horizontal Fuse FUSE_H: Pin 1 at (-5.08, 0), Pin 2 at (+5.08, 0)
    add(
        "FUSE_H",
        (
            "\n".join(
                [
                    '  (symbol "FUSE_H" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
                    _prop("Reference", "F", 0, 2.286, False),
                    _prop("Value", "500mA", 0, -2.286, False),
                    _prop("Footprint", "jtag_hs3:F_0805", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "FUSE_H_0_1"',
                    _rect(-2.54, 1.016, 2.54, -1.016, "none"),
                    _poly([(-2.54, 0), (2.54, 0)]),
                    "    )",
                    '    (symbol "FUSE_H_1_1"',
                    _pin("passive", -5.08, 0, 0, 2.54, "~", "1"),
                    _pin("passive", 5.08, 0, 180, 2.54, "~", "2"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (-5.08, 0.0), "2": (5.08, 0.0)},
        ),
    )

    # Vertical LED (Anode=Pin 2 at TOP (0, +5.08), Cathode=Pin 1 at BOT (0, -5.08))
    # Note: standard 0603 LED footprint: Pin 1 = Cathode (K), Pin 2 = Anode (A)
    add(
        "LED_V",
        (
            "\n".join(
                [
                    '  (symbol "LED_V" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
                    _prop("Reference", "D", 2.032, 1.27, False, "left"),
                    _prop("Value", "LED", 2.032, -1.27, False, "left"),
                    _prop("Footprint", "jtag_hs3:LED_0603", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "LED_V_0_1"',
                    _poly([(-1.27, 1.27), (1.27, 1.27), (0, -1.27), (-1.27, 1.27)], "none"),
                    _poly([(-1.27, -1.27), (1.27, -1.27)]),
                    _poly([(0, 2.54), (0, 1.27)]),
                    _poly([(0, -2.54), (0, -1.27)]),
                    "    )",
                    '    (symbol "LED_V_1_1"',
                    _pin("passive", 0, 5.08, 270, 2.54, "A", "2"),
                    _pin("passive", 0, -5.08, 90, 2.54, "K", "1"),
                    "    )",
                    "  )",
                ]
            ),
            {"2": (0.0, 5.08), "1": (0.0, -5.08)},
        ),
    )

    # Vertical Bidirectional TVS ESD Diode (SOD-323): Pin 1 TOP, Pin 2 BOT
    add(
        "TVS_V",
        (
            "\n".join(
                [
                    '  (symbol "TVS_V" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)',
                    _prop("Reference", "D", 2.032, 1.27, False, "left"),
                    _prop("Value", "ESD5Z5.0T1G", 2.032, -1.27, False, "left"),
                    _prop("Footprint", "jtag_hs3:SOD-323", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "TVS_V_0_1"',
                    _poly([(-1.27, 1.27), (1.27, 1.27), (0, 0), (-1.27, 1.27)], "none"),
                    _poly([(-1.27, -1.27), (1.27, -1.27), (0, 0), (-1.27, -1.27)], "none"),
                    _poly([(-1.524, 0), (1.524, 0)]),
                    _poly([(0, 2.54), (0, 1.27)]),
                    _poly([(0, -2.54), (0, -1.27)]),
                    "    )",
                    '    (symbol "TVS_V_1_1"',
                    _pin("passive", 0, 5.08, 270, 2.54, "K", "1"),
                    _pin("passive", 0, -5.08, 90, 2.54, "A", "2"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (0.0, 5.08), "2": (0.0, -5.08)},
        ),
    )

    # N-MOSFET DMN2075U-7 (SOT-23): Pin 1=G (-5.08, 0), Pin 3=D (2.54, +5.08), Pin 2=S (2.54, -5.08)
    add(
        "NMOS_SOT23",
        (
            "\n".join(
                [
                    '  (symbol "NMOS_SOT23" (in_bom yes) (on_board yes)',
                    _prop("Reference", "Q", 4.5, 1.27, False, "left"),
                    _prop("Value", "DMN2075U-7", 4.5, -1.27, False, "left"),
                    _prop("Footprint", "jtag_hs3:SOT-23", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "NMOS_SOT23_0_1"',
                    _circle(0.5, 0, 3.2, "background"),
                    _poly([(-1.27, 2.0), (-1.27, -2.0)]),
                    _poly([(-0.5, 2.2), (-0.5, 1.0)]),
                    _poly([(-0.5, 0.5), (-0.5, -0.5)]),
                    _poly([(-0.5, -1.0), (-0.5, -2.2)]),
                    _poly([(-0.5, 1.6), (2.54, 1.6), (2.54, 2.54)]),
                    _poly([(-0.5, -1.6), (2.54, -1.6), (2.54, -2.54)]),
                    _poly([(-0.5, 0), (2.54, 0), (2.54, -1.6)]),
                    "    )",
                    '    (symbol "NMOS_SOT23_1_1"',
                    _pin("input", -5.08, 0, 0, 3.81, "G", "1"),
                    _pin("passive", 2.54, 5.08, 270, 2.54, "D", "3"),
                    _pin("passive", 2.54, -5.08, 90, 2.54, "S", "2"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (-5.08, 0.0), "3": (2.54, 5.08), "2": (2.54, -5.08)},
        ),
    )

    # 4-Pin SMD Crystal (3225): Pin 1 (X1), Pin 3 (X2), Pin 2 (GND), Pin 4 (GND)
    add(
        "Crystal_4P",
        build_box_ic(
            "Crystal_4P",
            "Y",
            "12MHz",
            "jtag_hs3:Crystal_SMD_3225_4P",
            left_pins=[("1", "X1", "passive"), ("2", "GND", "passive")],
            right_pins=[("3", "X2", "passive"), ("4", "GND", "passive")],
            half_w=5.08,
        ),
    )

    # Test Point
    add(
        "TestPoint",
        (
            "\n".join(
                [
                    '  (symbol "TestPoint" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom no) (on_board yes)',
                    _prop("Reference", "TP", 0, 3.81, False),
                    _prop("Value", "TP", 0, 1.905, False),
                    _prop("Footprint", "jtag_hs3:TestPoint_1.2mm", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "TestPoint_0_1"',
                    _circle(0, 0, 0.762, "none"),
                    "    )",
                    '    (symbol "TestPoint_1_1"',
                    _pin("passive", 0, -2.54, 90, 1.778, "1", "1"),
                    "    )",
                    "  )",
                ]
            ),
            {"1": (0.0, -2.54)},
        ),
    )

    # Mounting Hole (no electrical pins)
    add(
        "MountingHole",
        (
            "\n".join(
                [
                    '  (symbol "MountingHole" (in_bom no) (on_board yes)',
                    _prop("Reference", "H", 0, 3.81, False),
                    _prop("Value", "M2.5", 0, -3.81, False),
                    _prop("Footprint", "jtag_hs3:MountingHole_2.7mm_M2.5", 0, 0, True),
                    _prop("Datasheet", "~", 0, 0, True),
                    '    (symbol "MountingHole_0_1"',
                    _circle(0, 0, 1.905, "none"),
                    _circle(0, 0, 1.016, "none"),
                    "    )",
                    '    (symbol "MountingHole_1_1"',
                    "    )",
                    "  )",
                ]
            ),
            {},
        ),
    )

    # USB Type-C 16-Pin Receptacle (grouped logically)
    add(
        "USB_C_16P",
        build_box_ic(
            "USB_C_16P",
            "J",
            "USB-C-16P",
            "jtag_hs3:USB_C_Receptacle_16P",
            left_pins=[],
            right_pins=[
                ("A4", "VBUS", "power_out"),
                ("B9", "VBUS", "passive"),
                ("A6", "DP1", "bidirectional"),
                ("B6", "DP2", "bidirectional"),
                ("A7", "DN1", "bidirectional"),
                ("B7", "DN2", "bidirectional"),
                ("A5", "CC1", "bidirectional"),
                ("B5", "CC2", "bidirectional"),
                ("A8", "SBU1", "bidirectional"),
                ("B8", "SBU2", "bidirectional"),
                ("A1", "GND", "power_out"),
                ("B12", "GND", "passive"),
                ("S1", "SHIELD", "passive"),
            ],
            half_w=7.62,
        ),
    )

    # USBLC6-2SC6 (SOT-23-6): verified ST datasheet
    add(
        "USBLC6_2SC6",
        build_box_ic(
            "USBLC6_2SC6",
            "D",
            "USBLC6-2SC6",
            "jtag_hs3:SOT-23-6",
            left_pins=[
                ("1", "IO1_IN", "passive"),
                ("2", "GND", "power_in"),
                ("3", "IO2_IN", "passive"),
            ],
            right_pins=[
                ("6", "IO1_OUT", "passive"),
                ("5", "VBUS", "power_in"),
                ("4", "IO2_OUT", "passive"),
            ],
            half_w=7.62,
        ),
    )

    # SRV05-4 (SOT-23-6): verified datasheet
    add(
        "SRV05_4",
        build_box_ic(
            "SRV05_4",
            "D",
            "SRV05-4",
            "jtag_hs3:SOT-23-6",
            left_pins=[
                ("1", "IO1", "passive"),
                ("2", "GND", "power_in"),
                ("3", "IO2", "passive"),
            ],
            right_pins=[
                ("6", "IO4", "passive"),
                ("5", "VCC", "power_in"),
                ("4", "IO3", "passive"),
            ],
            half_w=7.62,
        ),
    )

    # TLV75533PDBVR (SOT-23-5): 1=IN, 2=GND, 3=EN, 4=NC, 5=OUT
    add(
        "TLV75533PDBVR",
        build_box_ic(
            "TLV75533PDBVR",
            "U",
            "TLV75533PDBVR",
            "jtag_hs3:SOT-23-5",
            left_pins=[
                ("1", "IN", "power_in"),
                ("3", "EN", "input"),
                ("2", "GND", "power_in"),
            ],
            right_pins=[
                ("5", "OUT", "power_out"),
                ("4", "NC", "no_connect"),
            ],
            half_w=7.62,
        ),
    )

    # 93LC56BT-I/OT (SOT-23-6): verified Microchip datasheet: 1=DO, 2=VSS, 3=DI, 4=CLK, 5=CS, 6=VCC
    add(
        "93LC56BT_IOT",
        build_box_ic(
            "93LC56BT_IOT",
            "U",
            "93LC56BT-I/OT",
            "jtag_hs3:SOT-23-6",
            left_pins=[
                ("5", "CS", "input"),
                ("4", "CLK", "input"),
                ("3", "DI", "input"),
                ("1", "DO", "tri_state"),
            ],
            right_pins=[
                ("6", "VCC", "power_in"),
                ("2", "VSS", "power_in"),
            ],
            half_w=7.62,
        ),
    )

    # TXU0304PWR (TSSOP-14): verified TI PW datasheet
    add(
        "TXU0304PWR",
        build_box_ic(
            "TXU0304PWR",
            "U",
            "TXU0304PWR",
            "jtag_hs3:TSSOP-14_4.4x5mm_P0.65mm",
            left_pins=[
                ("1", "VCCA", "power_in"),
                ("2", "A1", "input"),
                ("3", "A2", "input"),
                ("4", "A3", "input"),
                ("5", "A4Y", "output"),
                ("8", "OE", "input"),
                ("7", "GND", "power_in"),
            ],
            right_pins=[
                ("14", "VCCB", "power_in"),
                ("13", "B1Y", "output"),
                ("12", "B2Y", "output"),
                ("11", "B3Y", "output"),
                ("10", "B4", "input"),
                ("6", "NC1", "no_connect"),
                ("9", "NC2", "no_connect"),
            ],
            half_w=10.16,
        ),
    )

    # SN74LVC1G07DBVR (SOT-23-5): verified TI DBV: 1=NC, 2=A, 3=GND, 4=Y, 5=VCC
    add(
        "SN74LVC1G07DBVR",
        build_box_ic(
            "SN74LVC1G07DBVR",
            "U",
            "SN74LVC1G07DBVR",
            "jtag_hs3:SOT-23-5",
            left_pins=[
                ("2", "A", "input"),
                ("1", "NC", "no_connect"),
                ("3", "GND", "power_in"),
            ],
            right_pins=[
                ("5", "VCC", "power_in"),
                ("4", "Y", "open_collector"),
            ],
            half_w=7.62,
        ),
    )

    # SN74LVC1G04DBVR (SOT-23-5): verified TI DBV: 1=NC, 2=A, 3=GND, 4=Y, 5=VCC
    add(
        "SN74LVC1G04DBVR",
        build_box_ic(
            "SN74LVC1G04DBVR",
            "U",
            "SN74LVC1G04DBVR",
            "jtag_hs3:SOT-23-5",
            left_pins=[
                ("2", "A", "input"),
                ("1", "NC", "no_connect"),
                ("3", "GND", "power_in"),
            ],
            right_pins=[
                ("5", "VCC", "power_in"),
                ("4", "Y", "output"),
            ],
            half_w=7.62,
        ),
    )

    # FT2232HL (LQFP-64): ALL 64 pins verified against DS_FT2232H!
    ft_left = [
        # Power inputs
        ("50", "VREGIN", "power_in"),
        ("4", "VPHY", "power_in"),
        ("9", "VPLL", "power_in"),
        ("20", "VCCIO_1", "power_in"),
        ("31", "VCCIO_2", "power_in"),
        ("42", "VCCIO_3", "power_in"),
        ("56", "VCCIO_4", "power_in"),
        ("49", "VREGOUT", "power_out"),
        ("12", "VCORE_1", "power_in"),
        ("37", "VCORE_2", "power_in"),
        ("64", "VCORE_3", "power_in"),
        # USB & Clock & Reset
        ("8", "DP", "bidirectional"),
        ("7", "DM", "bidirectional"),
        ("6", "REF", "input"),
        ("2", "OSCI", "input"),
        ("3", "OSCO", "output"),
        ("14", "~{RESET}", "input"),
        ("13", "TEST", "input"),
        # EEPROM
        ("63", "EECS", "output"),
        ("62", "EECLK", "output"),
        ("61", "EEDATA", "bidirectional"),
        # Status
        ("60", "~{PWREN}", "output"),
        ("36", "~{SUSPEND}", "output"),
        # Grounds (all 9 GND/AGND pins)
        ("1", "GND_1", "power_in"),
        ("5", "GND_2", "power_in"),
        ("10", "AGND", "power_in"),
        ("11", "GND_3", "power_in"),
        ("15", "GND_4", "power_in"),
        ("25", "GND_5", "power_in"),
        ("35", "GND_6", "power_in"),
        ("47", "GND_7", "power_in"),
        ("51", "GND_8", "power_in"),
    ]
    ft_right = [
        # Channel A (JTAG MPSSE)
        ("16", "ADBUS0/TCK", "bidirectional"),
        ("17", "ADBUS1/TDI", "bidirectional"),
        ("18", "ADBUS2/TDO", "bidirectional"),
        ("19", "ADBUS3/TMS", "bidirectional"),
        ("21", "ADBUS4/VCCO", "bidirectional"),
        ("22", "ADBUS5/OE_B", "bidirectional"),
        ("23", "ADBUS6/POR_B", "bidirectional"),
        ("24", "ADBUS7/SRST_B", "bidirectional"),
        ("26", "ACBUS0", "bidirectional"),
        ("27", "ACBUS1", "bidirectional"),
        ("28", "ACBUS2", "bidirectional"),
        ("29", "ACBUS3", "bidirectional"),
        ("30", "ACBUS4", "bidirectional"),
        ("32", "ACBUS5", "bidirectional"),
        ("33", "ACBUS6", "bidirectional"),
        ("34", "ACBUS7", "bidirectional"),
        # Channel B (UART)
        ("38", "BDBUS0/TXD", "bidirectional"),
        ("39", "BDBUS1/RXD", "bidirectional"),
        ("40", "BDBUS2/RTS", "bidirectional"),
        ("41", "BDBUS3/CTS", "bidirectional"),
        ("43", "BDBUS4/DTR", "bidirectional"),
        ("44", "BDBUS5/DSR", "bidirectional"),
        ("45", "BDBUS6/DCD", "bidirectional"),
        ("46", "BDBUS7/RI", "bidirectional"),
        ("48", "BCBUS0", "bidirectional"),
        ("52", "BCBUS1", "bidirectional"),
        ("53", "BCBUS2", "bidirectional"),
        ("54", "BCBUS3", "bidirectional"),
        ("55", "BCBUS4", "bidirectional"),
        ("57", "BCBUS5", "bidirectional"),
        ("58", "BCBUS6", "bidirectional"),
        ("59", "BCBUS7", "bidirectional"),
    ]
    # Sanity verify all 64 unique pins 1..64 are present!
    all_ft_nums = sorted(int(p[0]) for p in ft_left + ft_right)
    assert all_ft_nums == list(range(1, 65)), f"FT2232HL pin count mismatch: {len(all_ft_nums)}"
    add(
        "FT2232HL",
        build_box_ic(
            "FT2232HL",
            "U",
            "FT2232HL",
            "jtag_hs3:LQFP-64_10x10mm_P0.5mm",
            left_pins=ft_left,
            right_pins=ft_right,
            half_w=15.24,
        ),
    )

    # Xilinx 14-Pin 2.0mm Box Header (2x7)
    add(
        "Conn_JTAG_2x7",
        build_box_ic(
            "Conn_JTAG_2x7",
            "J",
            "Xilinx_JTAG_14P_2mm",
            "jtag_hs3:PinHeader_2x07_P2.00mm_Box",
            left_pins=[
                ("1", "GND_1", "passive"),
                ("3", "GND_3", "passive"),
                ("5", "GND_5", "passive"),
                ("7", "GND_7", "passive"),
                ("9", "GND_9", "passive"),
                ("11", "GND_11", "passive"),
                ("13", "GND_13", "passive"),
            ],
            right_pins=[
                ("2", "VREF", "passive"),
                ("4", "TMS", "passive"),
                ("6", "TCK", "passive"),
                ("8", "TDO", "passive"),
                ("10", "TDI", "passive"),
                ("12", "NC", "passive"),
                ("14", "PS_SRST_B", "passive"),
            ],
            half_w=10.16,
        ),
    )

    # 4-Pin 2.54mm UART Header
    add(
        "Conn_1x4",
        build_box_ic(
            "Conn_1x4",
            "J",
            "UART_4P_2.54mm",
            "jtag_hs3:PinHeader_1x04_P2.54mm",
            left_pins=[
                ("1", "VREF_U", "passive"),
                ("2", "TXD", "passive"),
                ("3", "RXD", "passive"),
                ("4", "GND", "passive"),
            ],
            right_pins=[],
            half_w=7.62,
        ),
    )

    # 3-Pin 2.54mm Voltage Select Jumper
    add(
        "Conn_1x3",
        build_box_ic(
            "Conn_1x3",
            "J",
            "VREF_SEL_3P",
            "jtag_hs3:PinHeader_1x03_P2.54mm",
            left_pins=[
                ("1", "VREF", "passive"),
                ("2", "VREF_U", "passive"),
                ("3", "+3V3", "passive"),
            ],
            right_pins=[],
            half_w=7.62,
        ),
    )

    return syms, pins


def write_symbol_library() -> None:
    syms, _ = build_all_symbols()
    content = (
        '(kicad_symbol_lib\n'
        '  (version 20231120)\n'
        '  (generator "jtag_hs3_gen")\n'
        '  (generator_version "1.0")\n'
        + "\n".join(syms.values())
        + "\n)\n"
    )
    (LIB_DIR / "jtag_hs3.kicad_sym").write_text(content, encoding="utf-8")


# ---------------------------------------------------------------------------
# 3. Footprint Library (.pretty/*.kicad_mod) — Exact IPC-7351 / Datasheet Geometry
# ---------------------------------------------------------------------------
def _fp_header(name: str, descr: str, attr: str = "smd", ref_y: float = -2.2, val_y: float = 2.2) -> list[str]:
    return [
        f'(footprint "{name}"',
        '  (version 20240108)',
        '  (generator "jtag_hs3_gen")',
        '  (generator_version "1.0")',
        '  (layer "F.Cu")',
        f'  (descr "{descr}")',
        f'  (attr {attr})',
        f'  (fp_text reference "REF**" (at 0 {ref_y:.3f}) (layer "F.SilkS") (uuid "{det_uuid(name+"_ref")}") (effects (font (size 0.8 0.8) (thickness 0.15))))',
        f'  (fp_text value "{name}" (at 0 {val_y:.3f}) (layer "F.Fab") (uuid "{det_uuid(name+"_val")}") (effects (font (size 0.8 0.8) (thickness 0.15))))',
    ]


def _fp_rect(x1: float, y1: float, x2: float, y2: float, layer: str, width: float = 0.12) -> str:
    return f'  (fp_rect (start {x1:.3f} {y1:.3f}) (end {x2:.3f} {y2:.3f}) (stroke (width {width}) (type solid)) (fill none) (layer "{layer}") (uuid "{det_uuid(f"r_{x1}_{y1}_{x2}_{y2}_{layer}")}"))'


def _fp_line(x1: float, y1: float, x2: float, y2: float, layer: str, width: float = 0.12) -> str:
    return f'  (fp_line (start {x1:.3f} {y1:.3f}) (end {x2:.3f} {y2:.3f}) (stroke (width {width}) (type solid)) (fill none) (layer "{layer}") (uuid "{det_uuid(f"l_{x1}_{y1}_{x2}_{y2}_{layer}")}"))'


def _fp_circle(cx: float, cy: float, r: float, layer: str, width: float = 0.15) -> str:
    return f'  (fp_circle (center {cx:.3f} {cy:.3f}) (end {cx+r:.3f} {cy:.3f}) (stroke (width {width}) (type solid)) (fill solid) (layer "{layer}") (uuid "{det_uuid(f"c_{cx}_{cy}_{r}_{layer}")}"))'


def _smd_pad(num: str, x: float, y: float, w: float, h: float, shape: str = "roundrect") -> str:
    rr = " (roundrect_rratio 0.25)" if shape == "roundrect" else ""
    return f'  (pad "{num}" smd {shape} (at {x:.3f} {y:.3f}) (size {w:.3f} {h:.3f}) (layers "F.Cu" "F.Paste" "F.Mask"){rr} (uuid "{det_uuid(f"pad_{num}_{x}_{y}")}"))'


def _tht_pad(num: str, x: float, y: float, w: float, h: float, drill: float, shape: str = "circle") -> str:
    return f'  (pad "{num}" thru_hole {shape} (at {x:.3f} {y:.3f}) (size {w:.3f} {h:.3f}) (drill {drill:.3f}) (layers "*.Cu" "*.Mask") (uuid "{det_uuid(f"tht_{num}_{x}_{y}")}"))'


def _npth_pad(x: float, y: float, drill: float) -> str:
    return f'  (pad "" np_thru_hole circle (at {x:.3f} {y:.3f}) (size {drill:.3f} {drill:.3f}) (drill {drill:.3f}) (layers "*.Cu" "*.Mask") (uuid "{det_uuid(f"npth_{x}_{y}_{drill}")}"))'


def _fp_model(
    rel_path: str,
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0),
    rotate: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> str:
    ox, oy, oz = offset
    sx, sy, sz = scale
    rx, ry, rz = rotate
    return (
        f'  (model "${{KICAD10_3DMODEL_DIR}}/{rel_path}"\n'
        f'    (offset (xyz {ox:.3f} {oy:.3f} {oz:.3f}))\n'
        f'    (scale (xyz {sx:.3f} {sy:.3f} {sz:.3f}))\n'
        f'    (rotate (xyz {rx:.3f} {ry:.3f} {rz:.3f}))\n'
        f'  )'
    )


def write_fp(name: str, lines: list[str]) -> None:
    lines.append(")")
    (FP_DIR / f"{name}.kicad_mod").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_all_footprints() -> None:
    # 1. 0603 passives (R_0603, C_0603, FB_0603, LED_0603)
    for name, descr, is_led, step_path in [
        ("R_0603", "Resistor 0603 (1608 Metric) hand-solder friendly", False, "Resistor_SMD.3dshapes/R_0603_1608Metric.step"),
        ("C_0603", "Capacitor 0603 (1608 Metric) hand-solder friendly", False, "Capacitor_SMD.3dshapes/C_0603_1608Metric.step"),
        ("FB_0603", "Ferrite Bead 0603 (1608 Metric) hand-solder friendly", False, "Inductor_SMD.3dshapes/L_0603_1608Metric.step"),
        ("LED_0603", "LED 0603 (1608 Metric), Pin1=Cathode(Left), Pin2=Anode(Right)", True, "LED_SMD.3dshapes/LED_0603_1608Metric.step"),
    ]:
        lines = _fp_header(name, descr, "smd", -1.45, 1.45)
        lines.append(_fp_rect(-0.8, -0.4, 0.8, 0.4, "F.Fab", 0.1))
        lines.append(_fp_rect(-1.55, -0.85, 1.55, 0.85, "F.CrtYd", 0.05))
        lines.append(_fp_line(-0.5, -0.65, 0.5, -0.65, "F.SilkS"))
        lines.append(_fp_line(-0.5, 0.65, 0.5, 0.65, "F.SilkS"))
        if is_led:
            lines.append(_fp_line(-1.5, -0.6, -1.5, 0.6, "F.SilkS", 0.18))  # Cathode bar on Pin 1
        lines.append(_smd_pad("1", -0.825, 0.0, 0.90, 0.95))
        lines.append(_smd_pad("2", 0.825, 0.0, 0.90, 0.95))
        lines.append(_fp_model(step_path))
        write_fp(name, lines)

    # 2. 0805 Fuse (F_0805)
    lines = _fp_header("F_0805", "PPTC Fuse 0805 (2012 Metric)", "smd", -1.6, 1.6)
    lines.append(_fp_rect(-1.0, -0.625, 1.0, 0.625, "F.Fab", 0.1))
    lines.append(_fp_rect(-1.8, -1.0, 1.8, 1.0, "F.CrtYd", 0.05))
    lines.append(_fp_line(-0.6, -0.85, 0.6, -0.85, "F.SilkS"))
    lines.append(_fp_line(-0.6, 0.85, 0.6, 0.85, "F.SilkS"))
    lines.append(_smd_pad("1", -1.0, 0.0, 1.05, 1.35))
    lines.append(_smd_pad("2", 1.0, 0.0, 1.05, 1.35))
    lines.append(_fp_model("Fuse.3dshapes/Fuse_0805_2012Metric.step"))
    write_fp("F_0805", lines)

    # 3. SOD-323 (for ESD5Z5.0T1G)
    lines = _fp_header("SOD-323", "SOD-323 hand-solder friendly TVS diode", "smd", -1.5, 1.5)
    lines.append(_fp_rect(-0.85, -0.625, 0.85, 0.625, "F.Fab", 0.1))
    lines.append(_fp_rect(-1.85, -0.95, 1.85, 0.95, "F.CrtYd", 0.05))
    lines.append(_fp_line(-1.75, -0.7, -1.75, 0.7, "F.SilkS", 0.15))
    lines.append(_smd_pad("1", -1.15, 0.0, 0.90, 0.70))
    lines.append(_smd_pad("2", 1.15, 0.0, 0.90, 0.70))
    lines.append(_fp_model("Diode_SMD.3dshapes/D_SOD-323.step"))
    write_fp("SOD-323", lines)

    # 4. SOT-23 (3-pin MOSFET DMN2075U-7): 1=G (-0.95, -0.95? Standard KiCad SOT-23: Left 1(-1.1, -0.95), 2(-1.1, +0.95), Right 3(+1.1, 0))
    lines = _fp_header("SOT-23", "SOT-23-3 MOSFET Pin1=G, Pin2=S, Pin3=D", "smd", -2.2, 2.2)
    lines.append(_fp_rect(-0.65, -1.45, 0.65, 1.45, "F.Fab", 0.1))
    lines.append(_fp_rect(-1.95, -1.75, 1.95, 1.75, "F.CrtYd", 0.05))
    lines.append(_fp_circle(-1.75, -1.45, 0.15, "F.SilkS"))
    lines.append(_smd_pad("1", -1.10, -0.95, 1.10, 0.60))
    lines.append(_smd_pad("2", -1.10, 0.95, 1.10, 0.60))
    lines.append(_smd_pad("3", 1.10, 0.0, 1.10, 0.60))
    lines.append(_fp_model("Package_TO_SOT_SMD.3dshapes/SOT-23.step"))
    write_fp("SOT-23", lines)

    # 5. SOT-23-5 (TLV75533, SN74LVC1G07, SN74LVC1G04): Left 1(-0.95), 2(0), 3(+0.95); Right 4(+0.95), 5(-0.95)
    lines = _fp_header("SOT-23-5", "SOT-23-5 (DBV) P0.95mm", "smd", -2.3, 2.3)
    lines.append(_fp_rect(-0.8, -1.45, 0.8, 1.45, "F.Fab", 0.1))
    lines.append(_fp_rect(-2.05, -1.75, 2.05, 1.75, "F.CrtYd", 0.05))
    lines.append(_fp_circle(-1.85, -1.45, 0.15, "F.SilkS"))
    lines.append(_smd_pad("1", -1.25, -0.95, 1.10, 0.60))
    lines.append(_smd_pad("2", -1.25, 0.00, 1.10, 0.60))
    lines.append(_smd_pad("3", -1.25, 0.95, 1.10, 0.60))
    lines.append(_smd_pad("4", 1.25, 0.95, 1.10, 0.60))
    lines.append(_smd_pad("5", 1.25, -0.95, 1.10, 0.60))
    lines.append(_fp_model("Package_TO_SOT_SMD.3dshapes/SOT-23-5.step"))
    write_fp("SOT-23-5", lines)

    # 6. SOT-23-6 (93LC56BT, USBLC6-2SC6, SRV05-4): Left 1,2,3; Right 4,5,6 (CCW)
    lines = _fp_header("SOT-23-6", "SOT-23-6 P0.95mm", "smd", -2.3, 2.3)
    lines.append(_fp_rect(-0.8, -1.45, 0.8, 1.45, "F.Fab", 0.1))
    lines.append(_fp_rect(-2.05, -1.75, 2.05, 1.75, "F.CrtYd", 0.05))
    lines.append(_fp_circle(-1.85, -1.45, 0.15, "F.SilkS"))
    lines.append(_smd_pad("1", -1.25, -0.95, 1.10, 0.60))
    lines.append(_smd_pad("2", -1.25, 0.00, 1.10, 0.60))
    lines.append(_smd_pad("3", -1.25, 0.95, 1.10, 0.60))
    lines.append(_smd_pad("4", 1.25, 0.95, 1.10, 0.60))
    lines.append(_smd_pad("5", 1.25, 0.00, 1.10, 0.60))
    lines.append(_smd_pad("6", 1.25, -0.95, 1.10, 0.60))
    lines.append(_fp_model("Package_TO_SOT_SMD.3dshapes/SOT-23-6.step"))
    write_fp("SOT-23-6", lines)

    # 7. TSSOP-14 (TXU0304PWR): Body 4.4x5.0mm, Pitch 0.65mm, Pad centers X=±2.85mm
    lines = _fp_header("TSSOP-14_4.4x5mm_P0.65mm", "TI PW TSSOP-14 4.4x5.0mm P0.65mm", "smd", -3.4, 3.4)
    lines.append(_fp_rect(-2.2, -2.5, 2.2, 2.5, "F.Fab", 0.1))
    lines.append(_fp_rect(-3.85, -2.85, 3.85, 2.85, "F.CrtYd", 0.05))
    lines.append(_fp_line(-2.2, -2.6, 2.2, -2.6, "F.SilkS"))
    lines.append(_fp_line(-2.2, 2.6, 2.2, 2.6, "F.SilkS"))
    lines.append(_fp_circle(-2.7, -2.55, 0.2, "F.SilkS"))
    for i in range(7):
        y = -1.95 + i * 0.65
        lines.append(_smd_pad(str(i + 1), -2.85, y, 1.50, 0.40))
    for i in range(7):
        y = 1.95 - i * 0.65
        lines.append(_smd_pad(str(8 + i), 2.85, y, 1.50, 0.40))
    lines.append(_fp_model("Package_SO.3dshapes/TSSOP-14_4.4x5mm_P0.65mm.step"))
    write_fp("TSSOP-14_4.4x5mm_P0.65mm", lines)

    # 8. LQFP-64 (FT2232HL): Body 10.0x10.0mm, Pitch 0.50mm, 16 pins/side, Pad center at ±5.70mm
    lines = _fp_header("LQFP-64_10x10mm_P0.5mm", "FT2232HL LQFP-64 10x10mm Pitch 0.5mm", "smd", -7.2, 7.2)
    lines.append(_fp_rect(-5.0, -5.0, 5.0, 5.0, "F.Fab", 0.1))
    lines.append(_fp_rect(-6.85, -6.85, 6.85, 6.85, "F.CrtYd", 0.05))
    lines.append(_fp_circle(-5.7, -4.6, 0.25, "F.SilkS"))
    # Corner silkscreen ticks
    for sx in (-1, 1):
        for sy in (-1, 1):
            lines.append(_fp_line(sx * 4.5, sy * 5.1, sx * 5.1, sy * 5.1, "F.SilkS"))
            lines.append(_fp_line(sx * 5.1, sy * 4.5, sx * 5.1, sy * 5.1, "F.SilkS"))
    # Pins 1..16 (Left side, top to bottom)
    for i in range(16):
        y = -3.75 + i * 0.50
        lines.append(_smd_pad(str(1 + i), -5.70, y, 1.50, 0.28))
    # Pins 17..32 (Bottom side, left to right)
    for i in range(16):
        x = -3.75 + i * 0.50
        lines.append(_smd_pad(str(17 + i), x, 5.70, 0.28, 1.50))
    # Pins 33..48 (Right side, bottom to top)
    for i in range(16):
        y = 3.75 - i * 0.50
        lines.append(_smd_pad(str(33 + i), 5.70, y, 1.50, 0.28))
    # Pins 49..64 (Top side, right to left)
    for i in range(16):
        x = 3.75 - i * 0.50
        lines.append(_smd_pad(str(49 + i), x, -5.70, 0.28, 1.50))
    lines.append(_fp_model("Package_QFP.3dshapes/LQFP-64_10x10mm_P0.5mm.step"))
    write_fp("LQFP-64_10x10mm_P0.5mm", lines)

    # 9. Crystal SMD 3225 4-Pin (3.2x2.5mm)
    lines = _fp_header("Crystal_SMD_3225_4P", "SMD Crystal 3225 4-Pin (1/3=Xtal, 2/4=GND)", "smd", -2.2, 2.2)
    lines.append(_fp_rect(-1.6, -1.25, 1.6, 1.25, "F.Fab", 0.1))
    lines.append(_fp_rect(-2.05, -1.65, 2.05, 1.65, "F.CrtYd", 0.05))
    lines.append(_fp_circle(-1.85, 1.15, 0.15, "F.SilkS"))
    lines.append(_smd_pad("1", -1.10, 0.80, 1.20, 0.95))
    lines.append(_smd_pad("2", 1.10, 0.80, 1.20, 0.95))
    lines.append(_smd_pad("3", 1.10, -0.80, 1.20, 0.95))
    lines.append(_smd_pad("4", -1.10, -0.80, 1.20, 0.95))
    lines.append(_fp_model("Crystal.3dshapes/Crystal_SMD_3225-4Pin_3.2x2.5mm.step"))
    write_fp("Crystal_SMD_3225_4P", lines)

    # 10. USB Type-C 16-Pin (HRO TYPE-C-31-M-12 standard mid/top mount, board edge on LEFT x=-3.65)
    # Orienting connector with plug opening on LEFT (-X), SMD pins on RIGHT (+X) so it mounts cleanly on left PCB edge!
    lines = _fp_header("USB_C_Receptacle_16P", "USB Type-C 16-Pin (HRO TYPE-C-31-M-12), opening at -X", "smd", -5.6, 5.6)
    lines.append(_fp_rect(-3.65, -4.47, 3.65, 4.47, "F.Fab", 0.12))
    lines.append(_fp_rect(-4.0, -5.2, 4.4, 5.2, "F.CrtYd", 0.05))
    lines.append(_fp_line(-3.65, -4.6, 3.65, -4.6, "F.SilkS"))
    lines.append(_fp_line(-3.65, 4.6, 3.65, 4.6, "F.SilkS"))
    # 4 Shield THT mounting tabs (S1)
    for sx, sy in [(-2.60, -4.32), (-2.60, 4.32), (1.40, -4.32), (1.40, 4.32)]:
        lines.append(_tht_pad("S1", sx, sy, 1.60, 1.10, 0.65, "oval"))
    # 12 rear signal pads along X=+3.45mm (exact HRO TYPE-C-31-M-12 0.5mm pitch spacing!)
    usb_pads = [
        ("A1", -3.20, 0.60),   # GND A1/B12
        ("A4", -2.40, 0.55),   # VBUS A4/B9
        ("B8", -1.75, 0.30),   # SBU2
        ("A5", -1.25, 0.30),   # CC1
        ("B7", -0.75, 0.30),   # DN2
        ("A6", -0.25, 0.30),   # DP1
        ("A7", 0.25, 0.30),    # DN1
        ("B6", 0.75, 0.30),    # DP2
        ("B5", 1.25, 0.30),    # CC2
        ("A8", 1.75, 0.30),    # SBU1
        ("B9", 2.40, 0.55),    # VBUS B9/A4
        ("B12", 3.20, 0.60),   # GND B12/A1
    ]
    for pnum, py, ph in usb_pads:
        lines.append(_smd_pad(pnum, 3.45, py, 1.35, ph))
    lines.append(_fp_model("Connector_USB.3dshapes/USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal.step", offset=(-0.35, 0.0, 0.0), rotate=(0.0, 0.0, 90.0)))
    write_fp("USB_C_Receptacle_16P", lines)

    # 11. 2x7 2.0mm Box Header (Xilinx Standard JTAG)
    # Odd pins (1,3,5,7,9,11,13) on LEFT column (X=-1.0), Even pins (2,4,6,8,10,12,14) on RIGHT column (X=+1.0)
    # Shroud outer ~ 6.4mm x 18.6mm, notch on RIGHT side (facing board edge)
    lines = _fp_header("PinHeader_2x07_P2.00mm_Box", "2x7 2.0mm Box Header (Xilinx JTAG), Pitch 2.0mm", "through_hole", -10.3, 10.3)
    lines.append(_fp_rect(-3.2, -9.3, 3.2, 9.3, "F.Fab", 0.12))
    lines.append(_fp_rect(-3.5, -9.6, 3.5, 9.6, "F.CrtYd", 0.05))
    # Shroud silkscreen with keying notch on +X edge
    lines.append(_fp_line(-3.2, -9.3, 3.2, -9.3, "F.SilkS", 0.15))
    lines.append(_fp_line(-3.2, 9.3, 3.2, 9.3, "F.SilkS", 0.15))
    lines.append(_fp_line(-3.2, -9.3, -3.2, 9.3, "F.SilkS", 0.15))
    lines.append(_fp_line(3.2, -9.3, 3.2, -2.0, "F.SilkS", 0.15))
    lines.append(_fp_line(3.2, 2.0, 3.2, 9.3, "F.SilkS", 0.15))
    lines.append(_fp_line(2.2, -2.0, 3.2, -2.0, "F.SilkS", 0.15))
    lines.append(_fp_line(2.2, 2.0, 3.2, 2.0, "F.SilkS", 0.15))
    lines.append(_fp_line(2.2, -2.0, 2.2, 2.0, "F.SilkS", 0.15))
    lines.append(_fp_circle(-3.8, -6.0, 0.3, "F.SilkS"))  # Pin 1 indicator
    for row in range(7):
        y = -6.0 + row * 2.0
        odd = 1 + 2 * row
        even = 2 + 2 * row
        lines.append(_tht_pad(str(odd), -1.0, y, 1.35, 1.35, 0.80, "rect" if odd == 1 else "circle"))
        lines.append(_tht_pad(str(even), 1.0, y, 1.35, 1.35, 0.80, "circle"))
    lines.append(_fp_model("Connector_PinHeader_2.00mm.3dshapes/PinHeader_2x07_P2.00mm_Vertical.step", offset=(-1.0, 6.0, 0.0)))
    write_fp("PinHeader_2x07_P2.00mm_Box", lines)

    # 12. 1x4 & 1x3 2.54mm Pin Headers (native horizontal rot=0 so zero rotation ambiguity in KiCad!)
    for n, name, descr, step_path in [
        (4, "PinHeader_1x04_P2.54mm", "1x4 2.54mm Horizontal Pin Header (UART)", "Connector_PinHeader_2.54mm.3dshapes/PinHeader_1x04_P2.54mm_Vertical.step"),
        (3, "PinHeader_1x03_P2.54mm", "1x3 2.54mm Horizontal Pin Header (VREF/3V3 Jumper)", "Connector_PinHeader_2.54mm.3dshapes/PinHeader_1x03_P2.54mm_Vertical.step"),
    ]:
        half_w = (n - 1) * 1.27 + 1.27
        lines = _fp_header(name, descr, "through_hole", -2.2, 2.2)
        lines.append(_fp_rect(-half_w, -1.27, half_w, 1.27, "F.Fab", 0.12))
        lines.append(_fp_rect(-(half_w + 0.3), -1.6, half_w + 0.3, 1.6, "F.CrtYd", 0.05))
        lines.append(_fp_rect(-(half_w + 0.08), -1.35, half_w + 0.08, 1.35, "F.SilkS", 0.15))
        for i in range(n):
            x = -((n - 1) / 2.0) * 2.54 + i * 2.54
            lines.append(_tht_pad(str(i + 1), x, 0.0, 1.70, 1.70, 1.00, "rect" if i == 0 else "circle"))
        lines.append(_fp_model(step_path, offset=(-((n - 1) / 2.0) * 2.54, 0.0, 0.0), rotate=(0.0, 0.0, -90.0)))
        write_fp(name, lines)

    # 13. TestPoint 1.2mm & MountingHole M2.5 (NPTH 2.7mm)
    lines = _fp_header("TestPoint_1.2mm", "SMD Test Point 1.2mm", "smd", -1.2, 1.2)
    lines.append(_fp_rect(-0.85, -0.85, 0.85, 0.85, "F.CrtYd", 0.05))
    lines.append(_smd_pad("1", 0.0, 0.0, 1.20, 1.20, "circle"))
    write_fp("TestPoint_1.2mm", lines)

    lines = _fp_header("MountingHole_2.7mm_M2.5", "M2.5 Non-Plated Mounting Hole 2.7mm", "exclude_from_pos_files exclude_from_bom", -3.0, 3.0)
    lines.append(_fp_circle(0.0, 0.0, 2.5, "F.CrtYd", 0.05))
    lines.append(_fp_circle(0.0, 0.0, 2.3, "F.SilkS", 0.12))
    lines.append(_npth_pad(0.0, 0.0, 2.70))
    write_fp("MountingHole_2.7mm_M2.5", lines)


def main() -> None:
    write_project_files()
    write_symbol_library()
    write_all_footprints()
    print(f"Generated project, symbol library, and {len(list(FP_DIR.glob('*.kicad_mod')))} footprints in {HW_DIR}")


if __name__ == "__main__":
    main()
