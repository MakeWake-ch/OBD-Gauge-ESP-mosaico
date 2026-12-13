#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate components/app_ui/ui/main.json, the GSP scene of the gauge.

The scene is generated because it contains repetitive geometry (rings, trail,
peak markers). Edit this script, run it, and commit both files:

    python tools/gen_gauge_scene.py

Geometry constants shared with C live in components/app_ui/ui_layout.h; keep
them in sync (the C side asserts the values it depends on).
"""

import json
import math
import re
import struct
import zlib
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "components" / "app_ui" / "ui" / "main.json"
TRACE_PNG = OUT.parent / "trace_placeholder.png"
ROSE_PNG = OUT.parent / "rose_placeholder.png"
DIAL_SVG = OUT.parent / "tilt_dial.svg"
SIDE_SVG = OUT.parent / "wagon_side.svg"
REAR_SVG = OUT.parent / "wagon_rear.svg"
KEYS_H = OUT.parent.parent / "ui_scene_keys.h"

W = H = 480
BG = "#000000"
WHITE = "#FFFFFF"
GREY = "#8A8A8A"
DIM = "#444444"
RING_MAJOR = "#5A5A5A"
RING_MID = "#3A3A3A"
RING_MINOR = "#2C2C2C"
ACCENT = "#4BA82E"  # Skoda green (confirmed design)
WARN = "#F2DC8A"    # pastel yellow warnings (the user does not want orange)
DANGER = "#E53935"
TRACK = "#2C2C2C"   # empty arc / ring track
FONT = "fonts/DejaVuSans.ttf"
FONT_BOLD = "fonts/DejaVuSans-Bold.ttf"
DIGITS = "0123456789,.-+ g%"
FRENCH = (
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
    "0123456789 .,:;!?%+-/()'°éèêàâçùûôîÉÈÀÊ…↑↓←→·±×λ−✓"
)

# G-force target geometry (must match ui_layout.h).
CX = CY = 240
RADIUS = 150          # outer ring = scale (1.0 g or 1.5 g)
DOT = 26
# Canvas drawn by C (ui_trace.c): rings, crosshair and the fading trace line.
TRACE_SIZE = 304                                   # UI_TRACE_SIZE
TRACE_X0 = CX - TRACE_SIZE // 2                    # 88, multiple of 4
PEAK = 8
# The compass page is not shown (the magnetometer is unusable inside the car);
# build_compass_page() stays for a future GPS-assisted compass.
# Motion pages, then SLOTS generic pages: each shows a gauge, the OBD status
# page or the "+" page, as decided by app_ui (ui_vpage_kind()).
MOTION_PAGES = ["page_gforce", "page_tilt", "page_chrono"]
SLOTS = 9                                          # UI_SLOTS: 8 gauges + OBD
PAGES = MOTION_PAGES + [f"page_s{k}" for k in range(SLOTS)]
PAGE_DOT = 7
PAGE_DOT_Y = 58
DOTS = len(PAGES)                                  # UI_DOTS
DOT_X_MIN, DOT_X_MAX = 100, 380                    # UI_DOT_X_MIN / MAX
BATT_FILL_W = 28
BATT_FILL_X0 = 383

# Compass geometry (must match ui_layout.h).
ROSE_CX, ROSE_CY = 240, 244
ROSE_SIZE = 328                      # UI_ROSE_SIZE, canvas drawn by ui_rose.c
ROSE_X0, ROSE_Y0 = ROSE_CX - ROSE_SIZE // 2, ROSE_CY - ROSE_SIZE // 2   # 76, 80
# Rose letters: (name, text, radius, w, h, font size, colour, bold). The N is
# larger than the other letters (confirmed design).
ROSE_LABELS = [
    ("rose_n", "N", 104, 50, 46, 36, ACCENT, True),
    ("rose_e", "E", 110, 40, 34, 26, WHITE, True),
    ("rose_s", "S", 110, 40, 34, 26, WHITE, True),
    ("rose_o", "O", 110, 40, 34, 26, WHITE, True),
] + [(f"rose_{b}", str(b // 10), 112, 36, 20, 14, "#666666", False)
     for b in (30, 60, 120, 150, 210, 240, 300, 330)]
HEADING_CHARS = "0123456789-°"
CARDINALS = "NESO"

# Inclinometer geometry (must match ui_layout.h): two dials, station-wagon
# silhouettes rotated by GSP (degrees, clockwise) and tinted by alert level.
TILT_PITCH_CX, TILT_ROLL_CX, TILT_CY = 128, 352, 214
DIAL_BOX = 196            # dial radius 92 + margin
CAR_BOX = 160             # silhouette box: room for +/-45 deg rotations
TILT_MAX_ROT = 60

# Chrono geometry: speed arc centred like the mockup.
ARC_CX, ARC_CY, ARC_R, ARC_T = 240, 245, 156, 12
TIME_CHARS = "0123456789,-PRÊT"

# Gauge pages (must match ui_layout.h). Digital: arc outside the ticks,
# labels outside the arc. Needle: classic dial, labels inside the ticks.
TICK_COUNTS = [4, 5, 6, 7, 8, 9, 10, 12]           # ui_tick_counts
LABELS = 13                                        # UI_SCALE_LABELS_MAX
D_CX, D_CY = 240, 272
D_ARC_R, D_ARC_T = 166, 16                         # outer radius, thickness
D_TICK_OUT, D_TICK_MAJOR, D_TICK_MINOR = 146, 14, 7
D_ZONE_R, D_ZONE_T = 148, 4
D_LABEL_R, D_LABEL_W, D_LABEL_H = 186, 56, 24
N_CX, N_CY = 240, 262
N_TICK_OUT, N_TICK_MAJOR, N_TICK_MINOR = 172, 24, 12
N_ZONE_R, N_ZONE_T = 170, 14
N_LABEL_R, N_LABEL_W, N_LABEL_H = 124, 60, 34
N_NEEDLE_LEN, N_NEEDLE_TAIL, N_NEEDLE_T = 160, 26, 6
N_HUB = 32
VALUE_CHARS = "0123456789,-"
LEVELS = (("w", WHITE), ("y", WARN), ("r", DANGER))
# Settings menu (must match ui_layout.h): full-page scrolling list, one
# column, rows built from the "mrow" template; app_ui fills every row.
MENU_PILL_X, MENU_PILL_Y, MENU_PILL_W, MENU_PILL_H = 90, 54, 300, 38  # UI_MENU_PILL_X0/X1
MENU_LIST_X, MENU_LIST_Y, MENU_LIST_W, MENU_LIST_H = 30, 100, 420, 326  # UI_MENU_LIST_*
MENU_ROW_H = 62                                                          # UI_MENU_ROW_H
MENU_CLOSE_Y = 434
MENU_CARD = "#161616"                                                    # UI_MENU_CARD

objects = []


# Objects whose visibility app_ui sets by key: GSP only exposes a writable
# "visible" property for objects authored hidden, so they start hidden and
# app_ui shows them.
SHOWN_BY_C = re.compile(r"^(dot\d+|s\d+_(dl\d+|nl\d+|dz_[yr]|nz_[yr]|arc_[yr]|big_[wyr]|sv_[wyr]|nd_[wyr]|mm)"
                        r"|s\d+_dtc_[gyr]|volt_[wyr])$")


def add(obj):
    if SHOWN_BY_C.match(obj.get("name", "")):
        obj["hidden"] = True
    objects.append(obj)
    return obj


def bounded(default, lo, hi):
    return {"default": default, "min": lo, "max": hi}


def label(parent, x, y, w, h, text, size, color=WHITE, align="left", bold=False, **extra):
    obj = {"type": "label", "parent_name": parent, "x": x, "y": y, "w": w, "h": h,
           "text": text, "font_size": size, "fg_color": color, "text_align": align}
    if bold:
        obj["font"] = FONT_BOLD
    if parent is None:
        del obj["parent_name"]
        obj["parent"] = -1
    obj.update(extra)
    return add(obj)


def dyn_label(parent, name, x, y, w, h, text, size, charset, **kw):
    return label(parent, x, y, w, h, text, size, name=name, bind=name, bind_target="text",
                 font_charset=charset, **kw)


def rect(parent, x, y, w, h, color, **extra):
    obj = {"type": "container", "parent_name": parent, "x": x, "y": y, "w": w, "h": h,
           "bg_color": color, "radius": 0}
    obj.update(extra)
    return add(obj)


def write_placeholder_png(path, w, h):
    """Opaque black PNG: authoring source of the canvas image (GSP requires
    an image file; the C draw callback replaces every pixel at runtime)."""
    raw = b"".join(b"\x00" + b"\x00\x00\x00" * w for _ in range(h))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))

    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    path.write_bytes(png)


def build_gforce_page(page):
    add({"type": "image", "parent_name": page, "name": "trace", "x": TRACE_X0, "y": TRACE_X0,
         "w": TRACE_SIZE, "h": TRACE_SIZE, "image": TRACE_PNG.name, "codec": "lossless",
         "bind": "trace"})
    dyn_label(page, "ring_half", CX + 6, CY - RADIUS // 2 - 18, 60, 16, "0,5", 13, DIGITS, color="#555555")
    dyn_label(page, "ring_full", CX + 6, CY - RADIUS - 18, 60, 16, "1,0 g", 13, DIGITS, color="#555555")

    # Peak markers: each moves along one axis only.
    lo, hi = CX - RADIUS - PEAK // 2, CX + RADIUS - PEAK // 2
    mid = CX - PEAK // 2
    for name, x, y in (("peak_up", mid, bounded(mid, lo, hi)),
                       ("peak_down", mid, bounded(mid, lo, hi)),
                       ("peak_left", bounded(mid, lo, hi), mid),
                       ("peak_right", bounded(mid, lo, hi), mid)):
        add({"type": "container", "parent_name": page, "name": name, "x": x, "y": y,
             "w": PEAK, "h": PEAK, "radius": PEAK // 2, "bg_color": ACCENT})
    dyn_label(page, "peak_left_txt", 18, CY - 11, 64, 20, "0,00", 15, DIGITS, color=ACCENT)
    dyn_label(page, "peak_right_txt", W - 18 - 64, CY - 11, 64, 20, "0,00", 15, DIGITS,
              color=ACCENT, align="right")

    # Live dot on top of the canvas trace.
    c = CX - DOT // 2
    add({"type": "container", "parent_name": page, "name": "dot",
         "x": bounded(c, CX - RADIUS - DOT, CX + RADIUS),
         "y": bounded(c, CY - RADIUS - DOT, CY + RADIUS),
         "w": DOT, "h": DOT, "radius": DOT // 2, "bg_color": WHITE,
         "outline_color": WHITE, "outline_width": 4, "outline_pad": 2, "outline_opacity": 70})

    # Readouts.
    dyn_label(page, "g_lat", 60, 398, 120, 34, "0,00", 26, DIGITS, bold=True)
    label(page, 60, 432, 120, 18, "latéral", 13, GREY)
    dyn_label(page, "g_total", 170, 392, 140, 50, "0,00", 40, DIGITS, align="center", bold=True)
    label(page, 170, 442, 140, 18, "g total", 14, GREY, align="center")
    dyn_label(page, "g_long", 300, 398, 120, 34, "0,00", 26, DIGITS, align="right", bold=True)
    dyn_label(page, "g_long_cap", 270, 432, 150, 18, "freinage ↑", 13, FRENCH, color=GREY, align="right")

    # Calibration panel over the target (hidden once calibrated).
    add({"type": "container", "parent_name": page, "name": "calib_panel", "bind": "calib_panel",
         "bind_target": "visible", "x": 70, "y": 186, "w": 340, "h": 108, "radius": 18,
         "bg_color": "#0C0C0C", "border_color": ACCENT, "border_width": 2})
    dyn_label("calib_panel", "calib_title", 10, 14, 320, 28, "Calibration", 22, FRENCH,
              align="center", bold=True, color=ACCENT)
    dyn_label("calib_panel", "calib_line1", 10, 48, 320, 22, "Gardez la voiture immobile", 16, FRENCH,
              align="center")
    dyn_label("calib_panel", "calib_line2", 10, 72, 320, 22, "", 16, FRENCH, align="center", color=GREY)

    # Long press anywhere on the page: recalibrate. Transparent, below nothing
    # interactive, so the PageFlow swipe still wins over it.
    add({"type": "container", "parent_name": page, "name": "gforce_touch", "x": 0, "y": 70,
         "w": W, "h": 320, "bg_color": BG, "bg_opacity": 0,
         "events": [{"event": "long", "action": "call", "target_name": "gforce_long"}]})


def bounded_center(center, radius, size):
    """Position range of a box whose centre moves on a circle."""
    return bounded(center - size // 2, center - radius - size // 2, center + radius - size // 2)


def toggle(parent, name, x=0, y=0, w=W, h=H, hidden=False):
    """Transparent container whose visibility the C side controls."""
    obj = {"type": "container", "parent_name": parent, "name": name, "bind": name,
           "bind_target": "visible", "x": x, "y": y, "w": w, "h": h, "bg_color": BG,
           "bg_opacity": 0, "radius": 0}
    if parent is None:
        del obj["parent_name"]
        obj["parent"] = -1
    if hidden:
        obj["hidden"] = True
    return add(obj)


def build_compass_page(page):
    add({"type": "image", "parent_name": page, "name": "rose", "x": ROSE_X0, "y": ROSE_Y0,
         "w": ROSE_SIZE, "h": ROSE_SIZE, "image": ROSE_PNG.name, "codec": "lossless", "bind": "rose"})

    # Letters turn with the rose; each centre moves on its circle.
    toggle(page, "cmp_labels")
    for name, text, radius, w, h, size, color, bold in ROSE_LABELS:
        label("cmp_labels", bounded_center(ROSE_CX, radius, w), bounded_center(ROSE_CY, radius, h),
              w, h, text, size, color, align="center", bold=bold, name=name)

    toggle(page, "cmp_main")
    toggle("cmp_main", "cmp_head_ok")
    dyn_label("cmp_head_ok", "cmp_heading", 120, 206, 240, 66, "--°", 58, HEADING_CHARS,
              align="center", bold=True)
    toggle("cmp_main", "cmp_head_dim", hidden=True)
    dyn_label("cmp_head_dim", "cmp_heading_dim", 120, 206, 240, 66, "--°", 58, HEADING_CHARS,
              align="center", bold=True, color="#555555")
    dyn_label("cmp_main", "cmp_card", 170, 278, 140, 28, "", 22, CARDINALS, align="center", color=GREY)
    for i in range(3):
        bar_h = (i + 1) * 5
        add({"type": "container", "parent_name": "cmp_main", "name": f"cmp_bar{i}",
             "bind": f"cmp_bar{i}", "bind_target": "color", "x": 150 + i * 9, "y": 436 - bar_h,
             "w": 6, "h": bar_h, "radius": 0, "bg_color": TRACK})
    dyn_label("cmp_main", "cmp_quality", 180, 420, 200, 20, "", 14, FRENCH, color=GREY)
    toggle("cmp_main", "cmp_warn_box", hidden=True)
    dyn_label("cmp_warn_box", "cmp_warn", 180, 420, 200, 20, "", 14, FRENCH, color=WARN)
    dyn_label("cmp_main", "cmp_hint", 70, 444, 340, 20, "", 13, FRENCH, color="#666666", align="center")

    # Calibration overlay: the canvas draws the sector ring.
    toggle(page, "cmp_cal", hidden=True)
    dyn_label("cmp_cal", "cal_title1", 90, 196, 300, 34, "Faites un tour", 26, FRENCH,
              align="center", bold=True)
    dyn_label("cmp_cal", "cal_title2", 90, 228, 300, 34, "complet", 26, FRENCH, align="center", bold=True)
    dyn_label("cmp_cal", "cal_pct", 140, 266, 200, 50, "0 %", 40, DIGITS, align="center", bold=True,
              color=ACCENT)
    dyn_label("cmp_cal", "cal_hint", 60, 424, 360, 20, "rond-point ou parking, à vitesse lente", 14,
              FRENCH, align="center", color=GREY)
    dyn_label("cmp_cal", "cal_ai", 120, 446, 240, 18, "AI : annuler", 13, FRENCH, align="center",
              color="#666666")

    add({"type": "container", "parent_name": page, "name": "compass_touch", "x": 0, "y": 70,
         "w": W, "h": 340, "bg_color": BG, "bg_opacity": 0,
         "events": [{"event": "long", "action": "call", "target_name": "compass_long"}]})


def svg_file(path, half, body):
    path.write_text(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{2 * half}" height="{2 * half}" '
        f'viewBox="{-half} {-half} {2 * half} {2 * half}">\n{body}\n</svg>\n', encoding="utf-8")


def write_tilt_svgs():
    """Dial and station-wagon silhouettes (generic shapes, confirmed mockup).
    Windows, lights and plate are holes (evenodd) so the GSP tint colours the
    whole silhouette while the background shows through."""
    ticks = []
    for side in (90, 270):
        for d in (0, 10, 20, 30, -10, -20, -30):
            a = math.radians(side + d)
            major = d == 0
            r1, r2 = 92, 92 - (16 if major else 9)
            ticks.append(f'<line x1="{r1 * math.sin(a):.2f}" y1="{-r1 * math.cos(a):.2f}" '
                         f'x2="{r2 * math.sin(a):.2f}" y2="{-r2 * math.cos(a):.2f}" '
                         f'stroke="{GREY if major else "#555555"}" stroke-width="{3 if major else 2}"/>')
    svg_file(DIAL_SVG, DIAL_BOX // 2,
             f'<circle cx="0" cy="0" r="92" fill="none" stroke="{TRACK}" stroke-width="2"/>\n' + "\n".join(ticks))
    svg_file(SIDE_SVG, CAR_BOX // 2, """<path fill="#FFFFFF" fill-rule="evenodd" d="M-66 2 L-66 -14 L-64 -30 Q-63 -34 -57 -34 L16 -34
 Q23 -34 27 -29 L40 -15 L59 -12 Q66 -10 66 -2 L66 2 Z
 M-59 -30 L-33 -30 L-33 -17 L-60 -17 Z M-29 -30 L-4 -30 L-4 -17 L-29 -17 Z
 M0 -30 L15 -30 Q19 -30 22 -27 L32 -17 L0 -17 Z"/>
<rect x="-54" y="-38" width="62" height="3" rx="1" fill="#FFFFFF"/>
<circle cx="-42" cy="9" r="10" fill="#FFFFFF"/>
<circle cx="42" cy="9" r="10" fill="#FFFFFF"/>""")
    svg_file(REAR_SVG, CAR_BOX // 2, """<path fill="#FFFFFF" fill-rule="evenodd" d="M-44 4 L-44 -8 Q-44 -14 -38 -15 L-32 -16 L-29 -37
 Q-28 -41 -22 -41 L22 -41 Q28 -41 29 -37 L32 -16 L38 -15 Q44 -14 44 -8 L44 4 Z
 M-24 -37 L24 -37 L27 -20 L-27 -20 Z M-40 -13 L-32 -13 L-32 0 L-40 0 Z
 M32 -13 L40 -13 L40 0 L32 0 Z M-12 -4 L12 -4 L12 2 L-12 2 Z"/>
<rect x="-23" y="-46" width="4" height="5" fill="#FFFFFF"/>
<rect x="19" y="-46" width="4" height="5" fill="#FFFFFF"/>
<rect x="-40" y="4" width="14" height="12" rx="2" fill="#FFFFFF"/>
<rect x="26" y="4" width="14" height="12" rx="2" fill="#FFFFFF"/>""")


def tilt_value(page, prefix, cx, y):
    """Big value in three colours (normal / warning / danger), one visible."""
    for suffix, color in (("w", WHITE), ("y", WARN), ("r", DANGER)):
        box = f"{prefix}_{suffix}_box"
        toggle(page, box, hidden=(suffix != "w"))
        dyn_label(box, f"{prefix}_{suffix}", cx - 105, y, 210, 46, "--°", 40, FRENCH, align="center",
                  bold=True, color=color)


def build_tilt_page(page):
    for name, cx, svg in (("tilt_side", TILT_PITCH_CX, SIDE_SVG), ("tilt_rear", TILT_ROLL_CX, REAR_SVG)):
        add({"type": "image", "parent_name": page, "x": cx - DIAL_BOX // 2, "y": TILT_CY - DIAL_BOX // 2,
             "w": DIAL_BOX, "h": DIAL_BOX, "image": DIAL_SVG.name})
        add({"type": "image", "parent_name": page, "name": name, "x": cx - CAR_BOX // 2,
             "y": TILT_CY - CAR_BOX // 2, "w": CAR_BOX, "h": CAR_BOX, "image": svg.name,
             "tint": WHITE, "rotation": bounded(0, -TILT_MAX_ROT, TILT_MAX_ROT)})
    tilt_value(page, "pitch_val", TILT_PITCH_CX, 318)
    dyn_label(page, "pitch_cap", TILT_PITCH_CX - 105, 364, 210, 22, "tangage", 16, FRENCH,
              align="center", color=GREY)
    tilt_value(page, "roll_val", TILT_ROLL_CX, 318)
    label(page, TILT_ROLL_CX - 105, 364, 210, 22, "dévers", 16, GREY, align="center")
    dyn_label(page, "pitch_max", TILT_PITCH_CX - 105, 420, 210, 20, "", 15, FRENCH, align="center",
              color=ACCENT)
    dyn_label(page, "roll_max", TILT_ROLL_CX - 105, 420, 210, 20, "", 15, FRENCH, align="center",
              color=ACCENT)
    label(page, 120, 452, 240, 16, "appui long sur sol plat : zéro", 12, "#555555", align="center")
    add({"type": "container", "parent_name": page, "name": "tilt_touch", "x": 0, "y": 70,
         "w": W, "h": 340, "bg_color": BG, "bg_opacity": 0,
         "events": [{"event": "long", "action": "call", "target_name": "tilt_long"}]})


def build_chrono_page(page):
    for box, name, color in (("chr_arc_w_box", "chr_arc_w", WHITE), ("chr_arc_g_box", "chr_arc_g", ACCENT)):
        toggle(page, box, hidden=(name == "chr_arc_g"))
        add({"type": "arc", "parent_name": box, "name": name, "x": ARC_CX - ARC_R, "y": ARC_CY - ARC_R,
             "w": 2 * ARC_R, "h": 2 * ARC_R, "min": 0, "max": 1000, "value": 0, "start_angle": 225,
             "sweep": 270, "thickness": ARC_T, "bg_color": TRACK, "fg_color": color,
             "interactive": False})
    for value, angle in ((0, -135), (50, 0), (100, 135)):
        x = ARC_CX + 122 * math.sin(math.radians(angle))
        y = ARC_CY - 122 * math.cos(math.radians(angle))
        label(page, round(x) - 20, round(y) - 9, 40, 18, str(value), 14, "#555555", align="center")

    toggle(page, "chr_dot", 231, 196, 18, 18, hidden=True)
    add({"type": "container", "parent_name": "chr_dot", "x": 0, "y": 0, "w": 18, "h": 18,
         "radius": 9, "bg_color": ACCENT})
    dyn_label(page, "chr_badge", 90, 168, 300, 26, "", 20, FRENCH, align="center", bold=True, color=ACCENT)
    toggle(page, "chr_big_w_box")
    dyn_label("chr_big_w_box", "chr_big_w", 70, 196, 340, 82, "--", 72, TIME_CHARS, align="center",
              bold=True)
    toggle(page, "chr_big_g_box", hidden=True)
    dyn_label("chr_big_g_box", "chr_big_g", 70, 196, 340, 82, "PRÊT", 72, TIME_CHARS, align="center",
              bold=True, color=ACCENT)
    dyn_label(page, "chr_sub", 50, 282, 380, 24, "", 17, FRENCH, align="center", color=GREY)

    dyn_label(page, "chr_rec0", 50, 402, 160, 30, "--", 22, FRENCH, align="center", bold=True)
    label(page, 40, 432, 180, 18, "record 0-100", 13, GREY, align="center")
    dyn_label(page, "chr_rec1", 270, 402, 160, 30, "--", 22, FRENCH, align="center", bold=True)
    dyn_label(page, "chr_rec1_cap", 250, 432, 200, 18, "record 100-0", 13, FRENCH, align="center",
              color=GREY)
    label(page, 120, 454, 240, 16, "appui long : effacer les records", 12, "#555555", align="center")

    add({"type": "container", "parent_name": page, "name": "chrono_touch", "x": 0, "y": 70,
         "w": W, "h": 340, "bg_color": BG, "bg_opacity": 0,
         "events": [{"event": "long", "action": "call", "target_name": "chrono_long"}]})


# OBD status page (diagnostic layout): link status, adapter details, two
# values, the trouble codes card and the last problem. Rows must match
# UI_OBD_ROWS in app_ui_obd.c.
OBD_ROWS = ["Régime", "Batterie"]
DTC_LEVELS = (("g", GREY), ("y", WARN), ("r", DANGER))


def build_obd_group(parent, p):
    dyn_label(parent, f"{p}_obd_state", 40, 84, 400, 32, "Bluetooth…", 24, FRENCH, align="center", bold=True)
    dyn_label(parent, f"{p}_obd_sub", 40, 120, 400, 22, "", 16, FRENCH, align="center", color=GREY)
    dyn_label(parent, f"{p}_obd_proto", 40, 144, 400, 22, "", 15, FRENCH, align="center", color=GREY)
    for i, caption in enumerate(OBD_ROWS):
        y = 180 + i * 52
        rect(parent, 70, y + 46, 340, 1, TRACK)
        label(parent, 70, y + 10, 150, 26, caption, 18, GREY)
        dyn_label(parent, f"{p}_obd_v{i}", 200, y, 210, 42, "--", 30, FRENCH, align="right", bold=True)
    # Trouble codes card: tap opens the list (app_ui_dtc.c).
    add({"type": "container", "parent_name": parent, "x": 60, "y": 300, "w": 360, "h": 80, "radius": 16,
         "bg_color": MENU_CARD, "events": [{"event": "click", "action": "call", "target_name": f"{p}_dtc_tap"}]})
    dyn_label(parent, f"{p}_dtc_main", 84, 312, 280, 28, "Codes défaut", 20, FRENCH, bold=True)
    for suffix, color in DTC_LEVELS:
        dyn_label(parent, f"{p}_dtc_{suffix}", 84, 344, 290, 22, "", 16, FRENCH, color=color)
    label(parent, 376, 322, 30, 36, "›", 32, GREY, align="center")
    dyn_label(parent, f"{p}_obd_detail", 40, 398, 400, 22, "", 15, FRENCH, align="center", color=WARN)
    dyn_label(parent, f"{p}_obd_rate", 40, 424, 400, 20, "", 13, FRENCH, align="center", color="#555555")


def tick_svg_name(style, n):
    return f"ticks_{style}{n}.svg"


def write_tick_svgs():
    """One tick ring per major count and style (the scale labels are GSP
    labels placed by C). 270 deg dial from bottom-left, clockwise."""
    for style, out, major_len, minor_len, major_col, minor_col, major_w, minor_w in (
            ("d", D_TICK_OUT, D_TICK_MAJOR, D_TICK_MINOR, GREY, DIM, 3, 1.5),
            ("n", N_TICK_OUT, N_TICK_MAJOR, N_TICK_MINOR, "#DDDDDD", "#777777", 4, 2)):
        for n in TICK_COUNTS:
            sub = 4 if n <= 8 else 2
            lines = []
            for k in range(n * sub + 1):
                major = k % sub == 0
                a = math.radians(225 + 270 * k / (n * sub))
                r1, r2 = out, out - (major_len if major else minor_len)
                lines.append(f'<line x1="{r1 * math.sin(a):.2f}" y1="{-r1 * math.cos(a):.2f}" '
                             f'x2="{r2 * math.sin(a):.2f}" y2="{-r2 * math.cos(a):.2f}" '
                             f'stroke="{major_col if major else minor_col}" '
                             f'stroke-width="{major_w if major else minor_w}"/>')
            svg_file(OUT.parent / tick_svg_name(style, n), out + 4, "\n".join(lines))


def arc(parent, name, cx, cy, r, t, fg, bg=None, zone=False):
    """0..1000 arc on the 270 deg dial; the start angle is set by C for zones."""
    start = bounded(225, 0, 359) if zone else 225
    return add({"type": "arc", "parent_name": parent, "name": name, "x": cx - r, "y": cy - r,
                "w": 2 * r, "h": 2 * r, "min": 0, "max": 1000, "value": 0, "start_angle": start,
                "sweep": 270, "thickness": t, "bg_color": bg or "#00000000", "fg_color": fg,
                "interactive": False})


def scale_labels(parent, prefix, cx, cy, r, w, h, size, color, bold):
    """Major labels, moved by C onto the ticks of the current scale."""
    for i in range(LABELS):
        dyn_label(parent, f"{prefix}{i}", bounded(cx - w // 2, cx - r - w // 2, cx + r - w // 2),
                  bounded(cy - h // 2, cy - r - h // 2, cy + r - h // 2), w, h, "", size, VALUE_CHARS,
                  color=color, align="center", bold=bold)


def build_gauge_group(parent, p):
    toggle(parent, f"{p}_gauge")
    g = f"{p}_gauge"
    # Digital style.
    toggle(g, f"{p}_dig")
    d = f"{p}_dig"
    arc(d, f"{p}_arc_w", D_CX, D_CY, D_ARC_R, D_ARC_T, WHITE, bg="#1E1E1E")
    arc(d, f"{p}_arc_y", D_CX, D_CY, D_ARC_R, D_ARC_T, WARN)
    arc(d, f"{p}_arc_r", D_CX, D_CY, D_ARC_R, D_ARC_T, DANGER)
    arc(d, f"{p}_dz_y", D_CX, D_CY, D_ZONE_R, D_ZONE_T, WARN, zone=True)
    arc(d, f"{p}_dz_r", D_CX, D_CY, D_ZONE_R, D_ZONE_T, DANGER, zone=True)
    for n in TICK_COUNTS:
        size = 2 * (D_TICK_OUT + 4)
        add({"type": "image", "parent_name": d, "name": f"{p}_dt{n}", "x": D_CX - size // 2,
             "y": D_CY - size // 2, "w": size, "h": size, "image": tick_svg_name("d", n), "hidden": True})
    scale_labels(d, f"{p}_dl", D_CX, D_CY, D_LABEL_R, D_LABEL_W, D_LABEL_H, 17, "#777777", False)
    for suffix, color in LEVELS:
        dyn_label(d, f"{p}_big_{suffix}", 70, 222, 340, 96, "--", 84, VALUE_CHARS, align="center",
                  bold=True, color=color, hidden=(suffix != "w"))
    dyn_label(d, f"{p}_unit", 120, 318, 240, 28, "", 22, FRENCH, align="center", color=GREY)
    # Needle style.
    toggle(g, f"{p}_ndl", hidden=True)
    nd = f"{p}_ndl"
    arc(nd, f"{p}_nz_y", N_CX, N_CY, N_ZONE_R, N_ZONE_T, WARN, zone=True)
    arc(nd, f"{p}_nz_r", N_CX, N_CY, N_ZONE_R, N_ZONE_T, DANGER, zone=True)
    for n in TICK_COUNTS:
        size = 2 * (N_TICK_OUT + 4)
        add({"type": "image", "parent_name": nd, "name": f"{p}_nt{n}", "x": N_CX - size // 2,
             "y": N_CY - size // 2, "w": size, "h": size, "image": tick_svg_name("n", n), "hidden": True})
    scale_labels(nd, f"{p}_nl", N_CX, N_CY, N_LABEL_R, N_LABEL_W, N_LABEL_H, 26, "#DDDDDD", True)
    dyn_label(nd, f"{p}_ncap", 120, N_CY + 48, 240, 22, "", 15, FRENCH, align="center", color=GREY)
    for suffix, color in LEVELS:
        dyn_label(nd, f"{p}_sv_{suffix}", 140, 344, 200, 36, "--", 30, VALUE_CHARS, align="center",
                  bold=True, color=color, hidden=(suffix != "w"))
    box = 2 * N_NEEDLE_LEN
    for suffix, color in LEVELS:
        add({"type": "needle", "parent_name": nd, "name": f"{p}_nd_{suffix}", "x": N_CX - box // 2,
             "y": N_CY - box // 2, "w": box, "h": box, "angle": 225, "thickness": N_NEEDLE_T,
             "tail_length": N_NEEDLE_TAIL, "fg_color": color, "hidden": (suffix != "w")})
    add({"type": "shape", "shape": "circle", "parent_name": nd, "x": N_CX - N_HUB // 2,
         "y": N_CY - N_HUB // 2, "w": N_HUB, "h": N_HUB, "bg_color": "#111111",
         "border_color": "#555555", "border_width": 3})
    # Common: note, then trip min/max or the link status.
    dyn_label(g, f"{p}_note", 90, 396, 300, 20, "", 14, FRENCH, align="center", color=GREY)
    toggle(g, f"{p}_mm")
    dyn_label(f"{p}_mm", f"{p}_min", 70, 420, 160, 30, "--", 22, FRENCH, align="center", bold=True)
    label(f"{p}_mm", 70, 448, 160, 18, "min trajet", 13, GREY, align="center")
    dyn_label(f"{p}_mm", f"{p}_max", 250, 420, 160, 30, "--", 22, FRENCH, align="center", bold=True,
              color=ACCENT)
    label(f"{p}_mm", 250, 448, 160, 18, "max trajet", 13, GREY, align="center")
    dyn_label(g, f"{p}_status", 60, 430, 360, 22, "", 16, FRENCH, align="center", color=GREY)
    # Long press: page settings (swipes still go to the PageFlow).
    add({"type": "container", "parent_name": g, "name": f"{p}_touch", "x": 0, "y": 70,
         "w": W, "h": 340, "bg_color": BG, "bg_opacity": 0,
         "events": [{"event": "long", "action": "call", "target_name": f"{p}_long"}]})


def build_plus_group(parent, p):
    toggle(parent, f"{p}_plus", hidden=True)
    g = f"{p}_plus"
    add({"type": "container", "parent_name": g, "x": 150, "y": 150, "w": 180, "h": 180, "radius": 90,
         "bg_color": BG, "bg_opacity": 0, "border_color": ACCENT, "border_width": 4})
    rect(g, 236, 200, 8, 80, ACCENT, radius=4)
    rect(g, 200, 236, 80, 8, ACCENT, radius=4)
    label(g, 40, 364, 400, 32, "Ajouter une jauge", 24, WHITE, align="center", bold=True)
    dyn_label(g, f"{p}_plus_count", 40, 400, 400, 22, "", 15, FRENCH, align="center", color=GREY)
    add({"type": "container", "parent_name": g, "name": f"{p}_plus_touch", "x": 60, "y": 110,
         "w": 360, "h": 320, "bg_color": BG, "bg_opacity": 0,
         "events": [{"event": "click", "action": "call", "target_name": f"{p}_plus_tap"}]})


def build_slot(page, k):
    p = f"s{k}"
    build_gauge_group(page, p)
    toggle(page, f"{p}_obd", hidden=True)
    build_obd_group(f"{p}_obd", p)
    build_plus_group(page, p)


def menu_button(parent, name, x, y, w, h, text, event, size=18):
    add({"type": "container", "parent_name": parent, "name": name, "x": x, "y": y, "w": w, "h": h,
         "radius": h // 2, "bg_color": "#1A1A1A", "border_color": DIM, "border_width": 2,
         "events": [{"event": "click", "action": "call", "target_name": event}]})
    label(parent, x, y, w, h, text, size, WHITE, align="center")


def build_menu():
    """Page settings (long press on a gauge) and new-page chooser (tap on
    "+"): full page, display style pill on top, then one scrolling column.
    Rows: brightness, red line (RPM), every OBD value, delete. Opaque, above everything; a
    page swipe or the AI button closes it (app_ui)."""
    toggle(None, "menu", hidden=True)
    objects[-1].update({"bg_opacity": 255, "events": [{"event": "click", "action": "call",
                                                         "target_name": "menu_bg"}]})
    m = "menu"
    dyn_label(m, "menu_title", 60, 18, 360, 28, "RÉGLAGES DE LA PAGE", 19, FRENCH, color=GREY,
              align="center", bold=True)
    # Style, fixed above the list: green pill sliding behind two labels.
    half = MENU_PILL_W // 2
    add({"type": "container", "parent_name": m, "x": MENU_PILL_X, "y": MENU_PILL_Y, "w": MENU_PILL_W,
         "h": MENU_PILL_H, "radius": MENU_PILL_H // 2, "bg_color": BG, "bg_opacity": 0,
         "border_color": DIM, "border_width": 2})
    add({"type": "container", "parent_name": m, "name": "menu_pill",
         "x": bounded(MENU_PILL_X, MENU_PILL_X, MENU_PILL_X + half), "y": MENU_PILL_Y, "w": half,
         "h": MENU_PILL_H, "radius": MENU_PILL_H // 2, "bg_color": ACCENT})
    for i, (text, event) in enumerate((("Chiffre", "menu_style_d"), ("Aiguille", "menu_style_n"))):
        label(m, MENU_PILL_X + half * i, MENU_PILL_Y, half, MENU_PILL_H, text, 19, WHITE, align="center")
        add({"type": "container", "parent_name": m, "x": MENU_PILL_X + half * i, "y": MENU_PILL_Y, "w": half,
             "h": MENU_PILL_H, "bg_color": BG, "bg_opacity": 0,
             "events": [{"event": "click", "action": "call", "target_name": event}]})
    list_backdrop(m, "menu_list_bg", MENU_LIST_X, MENU_LIST_Y, MENU_LIST_W, MENU_LIST_H)
    add({"type": "list", "parent_name": m, "name": "menu_list", "x": MENU_LIST_X, "y": MENU_LIST_Y,
         "w": MENU_LIST_W, "h": MENU_LIST_H, "item_height": MENU_ROW_H, "row_template": "mrow",
         "item_count": 0, "bg_color": "#00000000"})
    # Row template (GSP limit: 8 state slots, 4 of them text). Colour slots:
    # minus / plus button discs (card colour = hidden), the three texts.
    # Setting rows put "−" in the name and "+" in the detail text.
    t = "mrow"
    add({"type": "container", "parent": -1, "name": t, "template": t, "x": 0, "y": 0,
         "w": MENU_LIST_W, "h": MENU_ROW_H, "bg_color": BG})
    add({"type": "container", "parent_name": t, "x": 4, "y": 4, "w": MENU_LIST_W - 8,
         "h": MENU_ROW_H - 8, "radius": 14, "bg_color": MENU_CARD})
    for name, x in (("mr_btn_l", 14), ("mr_btn_r", MENU_LIST_W - 14 - 58)):
        add({"type": "container", "parent_name": t, "name": name, "x": x, "y": 10, "w": 58,
             "h": MENU_ROW_H - 20, "radius": (MENU_ROW_H - 20) // 2, "bg_color": MENU_CARD,
             "dynamic_color": True})

    # One text line, centred vertically by its box (template text keeps the
    # default vertical alignment).
    def row_text(name, x, w, size, align):
        add({"type": "label", "parent_name": t, "name": name, "bind": name, "bind_target": "text",
             "x": x, "y": (MENU_ROW_H - 30) // 2, "w": w, "h": 30, "text": "", "font_size": size,
             "fg_color": WHITE, "text_align": align, "font_charset": FRENCH, "dynamic_color": True,
             "overflow": "ellipsis"})

    row_text("mr_name", 36, 290, 21, "left")
    row_text("mr_detail", 196, MENU_LIST_W - 196 - 36, 20, "right")
    # Full width: the delete row has no buttons and needs room for its
    # confirmation text; setting texts are short and stay between the discs.
    row_text("mr_center", 24, MENU_LIST_W - 48, 21, "center")
    # Hit zones: left third (minus), middle, right third (plus); a value row
    # treats them alike.
    third = MENU_LIST_W // 3
    for i, zone in enumerate(("l", "c", "r")):
        add({"type": "container", "parent_name": t, "x": third * i, "y": 0, "w": third,
             "h": MENU_ROW_H, "bg_color": BG, "bg_opacity": 0,
             "events": [{"event": "click", "action": "call", "target_name": f"menu_row_{zone}"}]})
    menu_button(m, "menu_close_btn", 170, MENU_CLOSE_Y, 140, 36, "Fermer", "menu_close", size=18)


# Trouble codes list (tap on the OBD page card): full page, one scrolling
# column of codes, then Fermer / Relire / Effacer (two taps).
DTC_LIST_X, DTC_LIST_Y, DTC_LIST_W, DTC_LIST_H = 30, 80, 420, 300   # UI_DTC_LIST_*
DTC_ROW_H = 75                                                       # UI_DTC_ROW_H
DTC_BTN_Y, DTC_BTN_H, DTC_BTN_W = 426, 38, 106


def list_backdrop(parent, name, x, y, w, h):
    """Container behind a transparent list, colour bound: switching it
    repaints the list area (ui_list_repaint in app_ui_gauge.c works around
    stale row text)."""
    add({"type": "container", "parent_name": parent, "name": name, "bind": name, "bind_target": "color",
         "x": x, "y": y, "w": w, "h": h, "bg_color": BG})


def build_dtc_overlay():
    toggle(None, "dtc", hidden=True)
    objects[-1].update({"bg_opacity": 255, "events": [{"event": "click", "action": "call",
                                                         "target_name": "dtc_bg"}]})
    d = "dtc"
    label(d, 60, 18, 360, 28, "CODES DÉFAUT", 19, GREY, align="center", bold=True)
    dyn_label(d, "dtc_status", 40, 48, 400, 24, "", 16, FRENCH, color=GREY, align="center")
    list_backdrop(d, "dtc_list_bg", DTC_LIST_X, DTC_LIST_Y, DTC_LIST_W, DTC_LIST_H)
    add({"type": "list", "parent_name": d, "name": "dtc_list", "x": DTC_LIST_X, "y": DTC_LIST_Y,
         "w": DTC_LIST_W, "h": DTC_LIST_H, "item_height": DTC_ROW_H, "row_template": "drow",
         "item_count": 0, "bg_color": "#00000000"})
    # Shown when the list is empty (reading, no code, error); after the list
    # so they are drawn above its opaque background.
    dyn_label(d, "dtc_empty", 40, 196, 400, 34, "", 24, FRENCH, align="center", bold=True)
    dyn_label(d, "dtc_empty2", 40, 236, 400, 24, "", 16, FRENCH, color=GREY, align="center")
    t = "drow"
    add({"type": "container", "parent": -1, "name": t, "template": t, "x": 0, "y": 0,
         "w": DTC_LIST_W, "h": DTC_ROW_H, "bg_color": BG})
    add({"type": "container", "parent_name": t, "x": 4, "y": 4, "w": DTC_LIST_W - 8,
         "h": DTC_ROW_H - 8, "radius": 14, "bg_color": MENU_CARD})

    def row_text(name, x, y, w, h, size, align, color=WHITE, dynamic_color=True, bold=False):
        obj = {"type": "label", "parent_name": t, "name": name, "bind": name, "bind_target": "text",
               "x": x, "y": y, "w": w, "h": h, "text": "", "font_size": size, "fg_color": color,
               "text_align": align, "font_charset": FRENCH, "overflow": "ellipsis"}
        if dynamic_color:
            obj["dynamic_color"] = True
        if bold:
            obj["font"] = FONT_BOLD
        add(obj)

    row_text("dr_code", 24, 10, 150, 28, 22, "left", bold=True)
    row_text("dr_kind", 180, 12, DTC_LIST_W - 180 - 24, 24, 16, "right")
    row_text("dr_desc", 24, 40, DTC_LIST_W - 48, 26, 17, "left", color="#C8C8C8", dynamic_color=False)
    # Clear warning (first tap), two lines.
    dyn_label(d, "dtc_warn1", 30, 384, 420, 20, "", 14, FRENCH, color=WARN, align="center")
    dyn_label(d, "dtc_warn2", 30, 403, 420, 20, "", 14, FRENCH, color=WARN, align="center")
    x0 = (W - 3 * DTC_BTN_W - 2 * 11) // 2
    menu_button(d, "dtc_close_btn", x0, DTC_BTN_Y, DTC_BTN_W, DTC_BTN_H, "Fermer", "dtc_close", size=17)
    menu_button(d, "dtc_read_btn", x0 + DTC_BTN_W + 11, DTC_BTN_Y, DTC_BTN_W, DTC_BTN_H, "Relire",
                "dtc_read", size=17)
    xc = x0 + 2 * (DTC_BTN_W + 11)
    add({"type": "container", "parent_name": d, "name": "dtc_clear_btn", "x": xc, "y": DTC_BTN_Y,
         "w": DTC_BTN_W, "h": DTC_BTN_H, "radius": DTC_BTN_H // 2, "bg_color": "#1A1A1A",
         "border_color": DANGER, "border_width": 2,
         "events": [{"event": "click", "action": "call", "target_name": "dtc_clear"}]})
    dyn_label(d, "dtc_clear_txt", xc, DTC_BTN_Y, DTC_BTN_W, DTC_BTN_H, "Effacer", 17, FRENCH,
              color=DANGER, align="center")


def write_keys_header():
    """C tables of the per-slot object keys and action ids (ui_scene_keys.h)."""
    def key(name):
        return f"GSP_GAUGE_OBJ_KEY_{name.upper()}"

    def act(name):
        return f"GSP_GAUGE_ACT_ID_{name.upper()}"

    def arr(items):
        return "{" + ", ".join(items) + "}"

    lv = [x for x, _ in LEVELS]
    lines = ["// SPDX-License-Identifier: GPL-3.0-or-later",
             "/* Generated by tools/gen_gauge_scene.py: do not edit. Object keys and",
             " * action ids of the generic page slots, page dots and settings menu. */",
             "#pragma once", "",
             "/* Action ids are raw ids: they need the raw-id section of the bundle header. */",
             "#ifndef GSP_BUNDLE_ENABLE_RAW_IDS", "#define GSP_BUNDLE_ENABLE_RAW_IDS 1", "#endif",
             '#include "bundle_gsp.h"', "",
             f"#define UI_SLOTS {SLOTS}", f"#define UI_DOTS {DOTS}",
             f"#define UI_MOTION_PAGES {len(MOTION_PAGES)}",
             f"#define UI_TICK_IMAGES {len(TICK_COUNTS)}", f"#define UI_SLOT_LABELS {LABELS}", "",
             "typedef struct {",
             "    gsp_component_key_t gauge, dig, ndl, obd, plus;",
             "    gsp_component_key_t arc[3], dzone[2], nzone[2], big[3], small[3], needle[3];",
             "    gsp_component_key_t dticks[UI_TICK_IMAGES], nticks[UI_TICK_IMAGES];",
             "    gsp_component_key_t dlabel[UI_SLOT_LABELS], nlabel[UI_SLOT_LABELS];",
             "    gsp_component_key_t unit, ncap, note, mm, min, max, status;",
             "    gsp_component_key_t obd_state, obd_sub, obd_proto, obd_val[2], obd_detail, obd_rate;",
             "    gsp_component_key_t dtc_main, dtc_sub[3];",
             "    gsp_component_key_t plus_count;",
             "} ui_slot_keys_t;", "",
             "static const ui_slot_keys_t ui_slot_keys[UI_SLOTS] = {"]
    for k in range(SLOTS):
        p = f"s{k}"
        fields = [
            f".gauge = {key(p + '_gauge')}", f".dig = {key(p + '_dig')}", f".ndl = {key(p + '_ndl')}",
            f".obd = {key(p + '_obd')}", f".plus = {key(p + '_plus')}",
            ".arc = " + arr(key(f"{p}_arc_{x}") for x in lv),
            ".dzone = " + arr([key(f"{p}_dz_y"), key(f"{p}_dz_r")]),
            ".nzone = " + arr([key(f"{p}_nz_y"), key(f"{p}_nz_r")]),
            ".big = " + arr(key(f"{p}_big_{x}") for x in lv),
            ".small = " + arr(key(f"{p}_sv_{x}") for x in lv),
            ".needle = " + arr(key(f"{p}_nd_{x}") for x in lv),
            ".dticks = " + arr(key(f"{p}_dt{n}") for n in TICK_COUNTS),
            ".nticks = " + arr(key(f"{p}_nt{n}") for n in TICK_COUNTS),
            ".dlabel = " + arr(key(f"{p}_dl{i}") for i in range(LABELS)),
            ".nlabel = " + arr(key(f"{p}_nl{i}") for i in range(LABELS)),
            f".unit = {key(p + '_unit')}", f".ncap = {key(p + '_ncap')}", f".note = {key(p + '_note')}",
            f".mm = {key(p + '_mm')}", f".min = {key(p + '_min')}", f".max = {key(p + '_max')}",
            f".status = {key(p + '_status')}",
            f".obd_state = {key(p + '_obd_state')}", f".obd_sub = {key(p + '_obd_sub')}",
            f".obd_proto = {key(p + '_obd_proto')}",
            ".obd_val = " + arr(key(f"{p}_obd_v{i}") for i in range(len(OBD_ROWS))),
            f".dtc_main = {key(p + '_dtc_main')}",
            ".dtc_sub = " + arr(key(f"{p}_dtc_{x}") for x, _ in DTC_LEVELS),
            f".obd_detail = {key(p + '_obd_detail')}", f".obd_rate = {key(p + '_obd_rate')}",
            f".plus_count = {key(p + '_plus_count')}",
        ]
        lines.append("    {" + ",\n     ".join(fields) + "},")
    lines += ["};", "",
              "static const uint32_t ui_slot_long_act[UI_SLOTS] = "
              + arr(act(f"s{k}_long") for k in range(SLOTS)) + ";",
              "static const uint32_t ui_slot_plus_act[UI_SLOTS] = "
              + arr(act(f"s{k}_plus_tap") for k in range(SLOTS)) + ";",
              "static const uint32_t ui_slot_dtc_act[UI_SLOTS] = "
              + arr(act(f"s{k}_dtc_tap") for k in range(SLOTS)) + ";",
              "static const gsp_component_key_t ui_dot_keys[UI_DOTS] = "
              + arr(key(f"dot{i}") for i in range(DOTS)) + ";",
              "static const gsp_component_key_t ui_volt_keys[3] = "
              + arr(key(f"volt_{x}") for x in lv) + ";", ""]
    KEYS_H.write_text("\n".join(lines), encoding="utf-8", newline="\n")


def build_placeholder(page, title, line1, line2):
    label(page, 40, 190, 400, 40, title, 30, WHITE, align="center", bold=True)
    label(page, 40, 244, 400, 24, line1, 17, GREY, align="center")
    label(page, 40, 272, 400, 24, line2, 17, GREY, align="center")


def build():
    scene = {"screen": "gauge", "w": W, "h": H, "screen_bg": BG, "font": FONT,
             "default_font_size": 18, "swipe": False, "objects": objects}
    add({"type": "page_flow", "parent": -1, "name": "pages", "x": 0, "y": 0, "w": W, "h": H,
         "page_count": len(PAGES), "selected": 0, "axis": "horizontal", "cyclic": False,
         "bar_height": 0, "pages": PAGES})
    for i, name in enumerate(PAGES):
        add({"type": "layer", "parent_name": "pages", "name": name,
             "x": i * W, "y": 0, "w": W, "h": H, "bg_color": BG})
    build_gforce_page("page_gforce")
    build_tilt_page("page_tilt")
    build_chrono_page("page_chrono")
    for k in range(SLOTS):
        build_slot(f"page_s{k}", k)

    # Shared status bar, outside the pages so it stays on every page.
    dyn_label(None, "title", 140, 26, 200, 26, "FORCE G", 18, FRENCH, color=GREY, align="center")
    # Mosaico battery (on its own battery) or car voltage (external power).
    toggle(None, "batt_box", 0, 0, W, 70)
    dyn_label("batt_box", "batt_txt", 300, 27, 74, 22, "--%", 15, DIGITS, color=GREY, align="right")
    # Battery: fixed-width coloured fill, then a black mask sliding from the
    # right to reveal the level (GSP 1.5.1 sim rejects a colour bind combined
    # with a dynamic width on the same object). Outline and cap are drawn last.
    add({"type": "container", "parent_name": "batt_box", "name": "batt_fill", "bind": "batt_fill",
         "bind_target": "color", "x": BATT_FILL_X0, "y": 32, "w": BATT_FILL_W, "h": 12,
         "radius": 1, "bg_color": ACCENT})
    add({"type": "container", "parent_name": "batt_box", "name": "batt_mask",
         "x": bounded(BATT_FILL_X0 + BATT_FILL_W, BATT_FILL_X0, BATT_FILL_X0 + BATT_FILL_W),
         "y": 32, "w": BATT_FILL_W, "h": 12, "radius": 0, "bg_color": BG})
    add({"type": "container", "parent_name": "batt_box", "x": 380, "y": 29, "w": 34, "h": 18,
         "radius": 3, "bg_color": BG, "bg_opacity": 0, "border_color": GREY, "border_width": 2})
    add({"type": "container", "parent_name": "batt_box", "x": 414, "y": 34, "w": 3, "h": 8,
         "bg_color": GREY, "radius": 0})
    toggle(None, "volt_box", 0, 0, W, 70, hidden=True)
    for suffix, color in LEVELS:
        dyn_label("volt_box", f"volt_{suffix}", 316, 25, 104, 26, "", 19, FRENCH, color=color,
                  align="right", bold=True, hidden=(suffix != "w"))
    # Page dots: their number and positions follow the pages in use.
    for i in range(DOTS):
        add({"type": "container", "parent": -1, "name": f"dot{i}", "bind": f"dot{i}", "bind_target": "visible",
             "x": bounded(DOT_X_MIN, DOT_X_MIN, DOT_X_MAX), "y": PAGE_DOT_Y,
             "w": PAGE_DOT, "h": PAGE_DOT, "radius": PAGE_DOT // 2, "bg_color": DIM})
    add({"type": "container", "parent": -1, "name": "page_dot",
         "x": bounded(DOT_X_MIN, DOT_X_MIN, DOT_X_MAX), "y": PAGE_DOT_Y,
         "w": PAGE_DOT, "h": PAGE_DOT, "radius": PAGE_DOT // 2, "bg_color": WHITE})
    build_menu()
    build_dtc_overlay()
    return scene


if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    write_placeholder_png(TRACE_PNG, TRACE_SIZE, TRACE_SIZE)
    write_placeholder_png(ROSE_PNG, ROSE_SIZE, ROSE_SIZE)
    write_tilt_svgs()
    write_tick_svgs()
    write_keys_header()
    OUT.write_text(json.dumps(build(), ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(f"wrote {OUT} ({len(objects)} objects)")
