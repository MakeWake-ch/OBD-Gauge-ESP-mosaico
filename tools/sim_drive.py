#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Scripted simulator run: drives the gauge UI with real pointer input through
the sim_host automation API and saves screenshots.

Build first (tools/sim.ps1 -Headless 3), then, from the MSVC environment:
    python tools/sim_drive.py OUT_DIR [SCENARIO]
Scenarios: see SCENARIOS below. Backend logs go to OUT_DIR/backend.log.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

PROJECT = Path(__file__).resolve().parent.parent
BRIDGE = PROJECT / "managed_components" / "espressif__esp-gsp" / "tools" / "sim_bridge"
sys.path.insert(0, str(BRIDGE))
sys.dont_write_bytecode = True
import rpc_client  # noqa: E402
import run  # noqa: E402

API_PORT = 8267
CX, CY = 240, 240


class Driver:
    def __init__(self, peer, out: Path):
        self.peer = peer
        self.out = out

    def call(self, method, **params):
        reply = self.peer.call(method, params)
        if "error" in reply:
            raise RuntimeError(f"{method} {params}: {reply['error']}")
        return reply.get("result")

    def pause(self, seconds):
        time.sleep(seconds)

    # The sim backend is slow (one RPC per GSP call): let the UI settle.
    SETTLE = 3.0

    def finger(self, x1, x2, y=300, steps=12):
        """A finger moving across the screen (a single "drag" call is
        sometimes lost while the backend is busy)."""
        for i in range(steps + 1):
            x = x1 + (x2 - x1) * i // steps
            self.call("feed_pointer", x=x, y=y, pressed=True)
            self.pause(0.03)
        self.call("feed_pointer", x=x2, y=y, pressed=False)
        self.pause(self.SETTLE)

    def swipe_left(self):   # next page
        self.finger(420, 60)

    def swipe_right(self):  # previous page
        self.finger(60, 420)

    def scroll(self, y1, y2, x=CX, steps=16):
        """Slow vertical drag held still before release (no fling)."""
        for i in range(steps + 1):
            self.call("feed_pointer", x=x, y=y1 + (y2 - y1) * i // steps, pressed=True)
            self.pause(0.04)
        self.pause(0.4)
        self.call("feed_pointer", x=x, y=y2, pressed=False)
        self.pause(self.SETTLE)

    def tap(self, x, y, settle=1.5):
        self.call("tap", x=x, y=y)
        self.pause(settle)

    def long_press(self, x=CX, y=300, hold=1.2):
        self.call("feed_pointer", x=x, y=y, pressed=True)
        self.pause(hold)
        self.call("feed_pointer", x=x, y=y, pressed=False)
        self.pause(self.SETTLE)

    def shot(self, name):
        path = self.out / f"{name}.png"
        self.call("screenshot", path=str(path), format="png")
        print(f"shot {path.name}", flush=True)


# Menu geometry (gen_gauge_scene.py build_menu): style pill on top
# ("Chiffre" left half, "Aiguille" right half), then list rows of 62 px
# from y 100, hit thirds of the 420 px row; rows 0 brightness, 1 red line,
# then the values (the car's first), delete last.
PILL_Y, DIGITAL, NEEDLE = 73, 165, 315
LIST_Y0, ROW_H, LIST_H = 100, 62, 326
LEFT, MIDDLE, RIGHT = 90, 240, 390
CLOSE = (240, 452)


def row_y(visible_index):
    return LIST_Y0 + ROW_H // 2 + ROW_H * visible_index


def scenario_pages(d: Driver):
    """Default pages, OBD page, "+" page and the end bounce."""
    d.pause(30)                      # until the simulated link is live
    for _ in range(3):
        d.swipe_left()
    d.shot("01_rpm")
    d.swipe_left()
    d.shot("02_eau")
    d.swipe_left()
    d.shot("03_obd")
    d.swipe_left()
    d.shot("04_plus")
    d.swipe_left()
    d.shot("05_after_end_swipe")
    d.pause(4.0)
    d.shot("06_after_end_swipe_later")
    d.call("drag", x1=420, y1=300, x2=200, y2=300)   # short drag past the end
    d.shot("07_end_short_drag")


def scenario_menu(d: Driver):
    """Add a needle speed page, restyle RPM, red line, brightness, oil
    temperature on the water page through a scroll, delete a page."""
    d.pause(30)
    for _ in range(6):               # G, tilt, chrono, RPM, water, OBD, "+"
        d.swipe_left()
    d.shot("10_plus")
    d.tap(CX, 220)
    d.shot("11_menu_add")
    d.tap(NEEDLE, PILL_Y)            # style -> needle
    d.shot("11b_menu_add_needle")
    d.tap(MIDDLE, row_y(3))          # values: RPM, SPEED...
    d.pause(1.0)
    d.shot("12_new_speed_needle")
    for _ in range(2):               # new page -> water -> RPM
        d.swipe_right()
    d.shot("13_back_on_rpm")
    d.long_press()
    d.shot("14_menu_edit_rpm")
    d.tap(NEEDLE, PILL_Y)            # needle
    for _ in range(4):
        d.tap(RIGHT, row_y(1), settle=0.4)   # red line +
    for _ in range(3):
        d.tap(LEFT, row_y(0), settle=0.4)    # brightness -
    d.pause(5.0)                     # the sim bridge redraws rows slowly
    d.shot("15_menu_rpm_needle_7500_bright50")
    d.scroll(400, 400 - 4 * ROW_H)
    d.shot("15b_menu_scrolled")
    for _ in range(12):
        d.scroll(420, 70)
    d.shot("15c_menu_end_greyed")
    d.tap(*CLOSE)
    d.pause(1.0)
    d.shot("16_rpm_needle")
    d.swipe_left()                   # EAU
    d.long_press()
    d.shot("17_menu_edit_eau")
    d.scroll(400, 400 - 2 * ROW_H)   # oil: row 5 -> visible row 3
    d.shot("17b_scrolled_two_rows")
    d.tap(MIDDLE, row_y(3), settle=5.0)
    d.shot("17c_oil_selected")
    d.tap(*CLOSE)
    d.pause(1.0)
    d.shot("18_oil_page")
    d.long_press()
    for _ in range(12):
        d.scroll(420, 70)
    d.tap(MIDDLE, row_y(4), settle=2.5)   # delete: last row at the end
    d.shot("19_delete_armed")
    d.tap(MIDDLE, row_y(4))
    d.pause(1.0)
    d.shot("19b_after_delete")


def scenario_long(d: Driver):
    """RPM page through the drive loop (launch into the red zone), then the
    water page during the hot spell."""
    for _ in range(3):
        d.swipe_left()
    for i in range(50):
        d.pause(1.5)
        d.shot(f"20_rpm_{i:02d}")
    d.swipe_left()
    for i in range(30):
        d.pause(3)
        d.shot(f"30_eau_{i:02d}")


# Trouble codes overlay (gen_gauge_scene.py build_dtc_overlay).
DTC_CARD = (240, 340)
DTC_BTN_Y = 445
DTC_CLOSE, DTC_READ, DTC_CLEAR = (123, DTC_BTN_Y), (240, DTC_BTN_Y), (357, DTC_BTN_Y)


def scenario_dtc(d: Driver):
    """OBD page card, codes list, clear with confirmation, close."""
    d.pause(30)                      # live link, first automatic read done
    for _ in range(5):               # G, tilt, chrono, RPM, water, OBD
        d.swipe_left()
    d.shot("40_obd_page_card")
    d.tap(*DTC_CARD, settle=1.0)
    d.shot("41_dtc_reading")
    d.pause(4.0)
    d.shot("42_dtc_list")
    d.tap(*DTC_CLEAR, settle=2.0)
    d.shot("43_dtc_clear_armed")
    d.tap(*DTC_CLEAR, settle=1.0)
    d.shot("44_dtc_clearing")
    d.pause(4.0)
    d.shot("45_dtc_cleared")
    d.tap(*DTC_CLOSE, settle=3.0)
    d.shot("46_obd_page_after_clear")


SCENARIOS = {"dtc": scenario_dtc,"pages": scenario_pages, "menu": scenario_menu, "long": scenario_long}


def main() -> int:
    out = Path(sys.argv[1]).resolve()
    name = sys.argv[2] if len(sys.argv) > 2 else "pages"
    out.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((PROJECT / "build-sim" / "gauge_backend-Release.json").read_text(encoding="utf-8"))
    # Simulator fetched by `mosaico.py project sim` (GSP_SIM_EXECUTABLE overrides).
    cached = Path.home() / ".cache" / "esp-mosaico" / "sim" / "1.5.1" / "sim.exe"
    host = run.simulator_command(os.environ.get("GSP_SIM_EXECUTABLE") or str(cached), None,
                                 Path(manifest["component_root"]))
    sim = backend = None
    info = {}
    log = open(out / "backend.log", "w", encoding="utf-8")
    try:
        with tempfile.TemporaryDirectory(prefix="gauge-drive-") as tmp:
            ready = Path(tmp) / "ready.json"
            args = type("A", (), {"dynamic_font": None, "headless": True})()
            command = run.host_command(host, manifest, args, ready)
            command += ["--api-listen", f"tcp://127.0.0.1:{API_PORT}", "--input-mode", "api-exclusive"]
            sim = run.start(command)
            info = run.wait_ready(sim, ready, 180)
            backend = subprocess.Popen([manifest["executable"], "--endpoint", info["backend"]],
                                       stdout=log, stderr=log)
            time.sleep(1.0)
            with rpc_client.connect(port=API_PORT) as peer:
                SCENARIOS[name](Driver(peer, out))
    finally:
        run.stop(backend, tree=True)
        run.stop(sim, tree=True, child_pid=info.get("pid"))
        log.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
