import _thread
import json
import os
import socket
import subprocess
import sys
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Rectangle
from matplotlib.widgets import Button

import crops
import grid


STATE_ADDR = ("127.0.0.1", 5005)   # flight script -> HUD
CMD_ADDR = ("127.0.0.1", 5006)     # HUD -> flight script

MAX_GRID_LINES = 40        # enough for a 3 x 30 grid
POPUP_S = 3.0              # how long a newly found crop's name stays in the status box
DEFAULT_VIEW = ((-0.3, 2.5), (-2.0, 2.0))   # x, y limits until the field arrives

WATER_LOW_FRAC = 0.2       # bar turns red below this fraction of crops.WATER_TANK

TRAIL_LEN = 600            # number of past points to draw
REFRESH_MS = 50            # redraw every 50 ms (20 Hz)
OFFLINE_AFTER_S = 1.0      # no packets for this long means "Offline"


### flight script side

_state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
_start_event = threading.Event()
_listening = False

# what the flight script wants the HUD to show, anything can call show() and the
# flight script's stream thread sends it at 20 Hz along with the position
status = {"state": "idle"}


def show(**values):
    status.update(values)


def send_hud(**values):
    # send numbers or strings to the HUD, never raises so it can't break the flight
    try:
        _state_sock.sendto(json.dumps(values).encode(), STATE_ADDR)
    except (OSError, TypeError, ValueError):
        pass


def field(g):
    # what the HUD needs to draw the field: corners and cell counts
    return {"corners": g["corners"], "rows": g["rows"], "cols": g["cols"]}


def start_stream(drone_client, results, period=0.05):
    # send position, cell, live crop height and water to the HUD at 20 Hz from its own thread
    # reads only, with the cell taken from results["grid"] once the flight has one
    def loop():
        while True:
            try:
                g = results.get("grid")
                x, y, z = drone_client.position()
                _, crop_h = drone_client.latest("crop.height")
                cell = grid.cell_of(g, [x, y]) if g is not None else None
                show(x=float(x), y=float(y), z=float(z), crop_h=float(crop_h), cell=cell,
                     crop_now=crops.identify(crop_h) if cell is not None else None,
                     water=crops.WATER)
            except Exception:
                pass   # no log data yet; the HUD must never be able to stop the flight
            send_hud(**status)
            time.sleep(period)
    threading.Thread(target=loop, daemon=True).start()


def _start_listener():
    # listen for Start/Stop from the HUD, done here and not at import so that
    # importing hud (from scan.py, a notebook, ...) never grabs the port
    global _listening
    if _listening:
        return
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.bind(CMD_ADDR)
    threading.Thread(target=_listen_for_commands, args=(cmd_sock,), daemon=True).start()
    _listening = True


def launch_hud():
    # listen for Start/Stop and open the HUD window in its own process, unless one is already open
    _start_listener()
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.bind(STATE_ADDR)
    except OSError:
        # a HUD already holds the port so reuse it, and say so since a leftover HUD process
        # with no visible window would otherwise look like "the HUD didn't open"
        print(f"HUD: port {STATE_ADDR[1]} is already in use, so a HUD is already running; not opening another.\n"
              f"     If you can't see its window, close the old one: ps aux | grep hud.py, then kill <pid>")
        return
    finally:
        probe.close()
    # own process group, so Ctrl-C here stops the flight but leaves the HUD open
    if os.name == "nt":
        group = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP}
    else:
        group = {"start_new_session": True}
    proc = subprocess.Popen([sys.executable, os.path.abspath(__file__)], **group)
    time.sleep(2.0)
    if proc.poll() is not None:
        print(f"HUD: the window process exited right away (code {proc.returncode}); its error is printed above")


def wait_for_start():
    print("Waiting for Start on the HUD (Ctrl-C still works)...")
    # short waits so Ctrl-C gets through
    while not _start_event.wait(timeout=0.1):
        # heartbeat, so the HUD shows Ready even before logging starts
        send_hud(**status)


def _listen_for_commands(cmd_sock):
    stop_sent = False
    while True:
        cmd = cmd_sock.recv(64).decode()
        if cmd == "start":
            _start_event.set()
        elif cmd == "stop" and not stop_sent:
            # once, so a second Stop can't interrupt your cleanup
            stop_sent = True
            # KeyboardInterrupt in the main thread, same as Ctrl-C
            _thread.interrupt_main()


### HUD window side

# state -> (status text, box color)
STATUS_STYLE = {
    "offline": ("Offline", "#9e9e9e"),
    "idle":    ("Ready: press Start", "#607d8b"),
    "survey":  ("Surveying...", "#f9a825"),
    "scan":    ("Scanning...", "#b0e51e"),
    "water":   (None, "#268bff"),       # text built from crop + water used
    "refill":  ("Refilling...", "#31ffff"),
    "home":    ("Returning home", "#607d8b"),
    "solve":   ("Solving field...", "#f9a825"),
}
GREEN, GREEN_HOVER = "#43a047", "#66bb6a"
RED, RED_HOVER = "#e53935", "#ef5350"


def run_hud():
    state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    state_sock.bind(STATE_ADDR)
    state_sock.setblocking(False)
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    latest = {}
    trail_x, trail_y = deque(maxlen=TRAIL_LEN), deque(maxlen=TRAIL_LEN)
    last_packet_time = None
    # True between Start and Stop
    running = False

    def offline():
        return last_packet_time is None or time.monotonic() - last_packet_time > OFFLINE_AFTER_S

    ### layout: map top left, status below, water top right, button below
    fig = plt.figure(figsize=(14, 9))
    gs = fig.add_gridspec(2, 2, width_ratios=[9, 1], height_ratios=[5, 1],
                          left=0.05, right=0.93, top=0.95, bottom=0.04,
                          wspace=0.06, hspace=0.18)
    ax_map = fig.add_subplot(gs[0, 0])
    ax_status = fig.add_subplot(gs[1, 0])
    ax_water = fig.add_subplot(gs[0, 1])
    ax_button = fig.add_subplot(gs[1, 1])

    ### map
    # drawn as seen from behind the takeoff mark: the drone's +x (its front, into the field)
    # points up the screen and its +y (its left) points left. so the horizontal axis is y,
    # flipped so +y is on the left, the vertical axis is x, and every map artist below is
    # given (y, x), not (x, y)
    # true proportions, widened to fill the box
    ax_map.set_aspect("equal", adjustable="datalim")
    ax_map.invert_xaxis()

    def set_view(xs, ys):
        # fit the view to these drone frame points through the data limits, so the equal
        # aspect can still widen it to fill the box (fixed limits would fight it)
        ax_map.ignore_existing_data_limits = True
        ax_map.update_datalim(list(zip(ys, xs)))
        ax_map.autoscale_view()

    set_view(DEFAULT_VIEW[0], DEFAULT_VIEW[1])
    # ax_map.set_xlabel("y (m), drone's left is +")
    # ax_map.set_ylabel("x (m), drone's front is +")
    # ax_map.set_title("Field")

    # field lines and towers are drawn from the field the flight script sends (corners and
    # cell counts), so they match the drone's frame
    field_lines = [ax_map.plot([], [], color="0.7", lw=1)[0] for _ in range(MAX_GRID_LINES)]
    towers, = ax_map.plot([], [], "o", ms=10, label="surveyed corners")
    tower_labels = [ax_map.text(0, 0, name, fontsize=12, fontweight="bold", visible=False)
                    for name in "ABCD"]
    true_marks, = ax_map.plot([], [], "o", color="tab:green", ms=11, label="true corners")
    crop_marks, = ax_map.plot([], [], "x", color="tab:green", ms=14, mew=3, label="crops", zorder=4)
    shown_field = None
    shown_true = None

    def clear_field():
        # a new run: nothing on the map until this run's survey is solved
        for line in field_lines:
            line.set_data([], [])
        towers.set_data([], [])
        true_marks.set_data([], [])
        for label in tower_labels:
            label.set_visible(False)
        set_view(DEFAULT_VIEW[0], DEFAULT_VIEW[1])
        # limits changed: redraw now so the blit background matches
        fig.canvas.draw()

    def draw_true(corners):
        true_marks.set_data([c[1] for c in corners], [c[0] for c in corners])

    def draw_field(field, extra=()):
        # extra: more [x, y] points to keep in view (the true corners)
        A, B, C, D = [c[:2] for c in field["corners"]]
        rows, cols = field["rows"], field["cols"]

        # same bilinear map as grid.point: u along AB (cols), v along AD (rows)
        def point(u, v):
            return [(1 - u) * (1 - v) * A[k] + u * (1 - v) * B[k] + u * v * C[k] + (1 - u) * v * D[k]
                    for k in range(2)]

        ends = [(point(i / cols, 0), point(i / cols, 1)) for i in range(cols + 1)]
        ends += [(point(0, j / rows), point(1, j / rows)) for j in range(rows + 1)]
        for k, line in enumerate(field_lines):
            if k < len(ends):
                (p, q) = ends[k]
                line.set_data([p[1], q[1]], [p[0], q[0]])
            else:
                line.set_data([], [])
        towers.set_data([c[1] for c in (A, B, C, D)], [c[0] for c in (A, B, C, D)])
        for label, c in zip(tower_labels, (A, B, C, D)):
            label.set_position((c[1], c[0] + 0.08))
            label.set_visible(True)
        # keep the takeoff mark in view too
        pts = [A, B, C, D, *[c[:2] for c in extra], [0.0, 0.0]]
        xs = [c[0] for c in pts]
        ys = [c[1] for c in pts]
        set_view([min(xs) - 0.3, max(xs) + 0.3], [min(ys) - 0.3, max(ys) + 0.3])
        # limits changed: redraw now so the blit background matches
        fig.canvas.draw()

    # planned path: whatever list of [x, y] points the flight script sends as "path"
    plan, = ax_map.plot([], [], "--", color="tab:orange", lw=2, label="planned path", zorder=2.5)
    trail, = ax_map.plot([], [], "-", color="tab:blue", lw=1, alpha=0.6, label="trail", zorder=3)
    dot, = ax_map.plot([], [], "o", color="tab:red", ms=12, label="drone", zorder=4)
    readout = ax_map.text(0.01, 0.98, "", transform=ax_map.transAxes, va="top",
                          family="monospace",
                          bbox=dict(facecolor="white", alpha=0.8, edgecolor="0.7"))
    ax_map.legend(loc="lower right")

    ### status box
    ax_status.set_axis_off()
    status_bg = Rectangle((0, 0), 1, 1, transform=ax_status.transAxes)
    ax_status.add_patch(status_bg)
    status_text = ax_status.text(0.5, 0.5, "", transform=ax_status.transAxes,
                                 ha="center", va="center", fontsize=26,
                                 fontweight="bold", color="white")

    ### water bar
    ax_water.set_xlim(0, 1)
    # water in crops.py's units: a full tank is crops.WATER_TANK
    ax_water.set_ylim(0, crops.WATER_TANK)
    ax_water.set_xticks([])
    ax_water.yaxis.tick_right()
    ax_water.yaxis.set_label_position("right")
    # ax_water.set_ylabel("Water left (tank)")
    # ax_water.set_title("Water")
    water_bar = Rectangle((0.15, 0), 0.7, 0)
    ax_water.add_patch(water_bar)
    water_text = ax_water.text(0.5, 0.97, "n/a", transform=ax_water.transAxes,
                               ha="center", va="top", fontsize=12,
                               bbox=dict(facecolor="white", alpha=0.85, edgecolor="0.7"))

    ### start / stop button
    button = Button(ax_button, "Start", color=GREEN, hovercolor=GREEN_HOVER)
    button.label.set(fontsize=20, fontweight="bold", color="white")

    def set_button(is_running):
        nonlocal running
        running = is_running
        button.label.set_text("Stop" if running else "Start")
        button.color, button.hovercolor = (RED, RED_HOVER) if running else (GREEN, GREEN_HOVER)
        ax_button.set_facecolor(button.color)
        # button isn't blitted, so it needs a full redraw
        fig.canvas.draw_idle()

    def on_button(_event):
        if running:
            cmd_sock.sendto(b"stop", CMD_ADDR)
            set_button(False)
        # a Start sent while the flight script isn't running would be lost
        elif not offline():
            cmd_sock.sendto(b"start", CMD_ADDR)
            set_button(True)

    button.on_clicked(on_button)

    ### every frame
    popup = {"n": 0, "name": "", "until": 0.0}

    def update(_frame):
        nonlocal last_packet_time, shown_field, shown_true
        while True:
            try:
                msg = json.loads(state_sock.recv(65535))
            except BlockingIOError:
                break
            # first packet of a new run: forget the previous run
            if offline():
                latest.clear()
                trail_x.clear()
                trail_y.clear()
                if shown_field is not None or shown_true is not None:
                    clear_field()
                    shown_field = shown_true = None
            last_packet_time = time.monotonic()
            latest.update(msg)
            if "x" in msg and "y" in msg:
                trail_x.append(msg["x"])
                trail_y.append(msg["y"])

        field = latest.get("field")
        true_c = latest.get("true_corners")
        if field and (field != shown_field or true_c != shown_true):
            draw_field(field, true_c or ())
            shown_field = field
        if true_c and true_c != shown_true:
            draw_true(true_c)
            shown_true = true_c

        found = latest.get("found")
        if found and found["n"] > popup["n"]:
            popup.update(n=found["n"], name=found["name"], until=time.monotonic() + POPUP_S)
        elif not found:
            # a new run
            popup["n"] = 0

        if offline():
            state = "offline"
            # flight script ended or crashed
            if running:
                set_button(False)
        else:
            state = latest.get("state")
            if state not in STATUS_STYLE:
                state = "idle"

        # map
        if trail_x:
            dot.set_data([trail_y[-1]], [trail_x[-1]])
            trail.set_data(trail_y, trail_x)
        path = latest.get("path") or []
        plan.set_data([p[1] for p in path], [p[0] for p in path])
        marks = latest.get("crops") or []
        crop_marks.set_data([m[1] for m in marks], [m[0] for m in marks])
        nums = [f"{k:>8}: {v:+.3f}" for k, v in latest.items() if isinstance(v, (int, float))]
        readout.set_text("\n".join(nums))
        readout.set_visible(bool(nums))

        # status box
        text, color = STATUS_STYLE[state]
        if state == "scan" and latest.get("cell"):
            text = f"Scanning cell ({latest['cell'][0]}, {latest['cell'][1]}): {latest.get('crop_now') or 'bare'}"
        if state == "water":
            text = f"Crop identified: {latest.get('crop', '?')}"
            if "water" in latest:
                text += f"    Water used: {crops.WATER_TANK - latest['water']:.3f}"
        if state != "offline" and time.monotonic() < popup["until"]:
            text = f"Found: {popup['name']}"
        status_bg.set_facecolor(color)
        status_text.set_text(text)

        # water bar
        if "water" in latest:
            left = latest["water"]
            water_bar.set_height(left)
            water_bar.set_facecolor("tab:red" if left < WATER_LOW_FRAC * crops.WATER_TANK
                                    else "tab:cyan")
            water_text.set_text(f"{left:.3f}")

        return (plan, trail, dot, readout, status_bg, status_text, water_bar, water_text,
                towers, true_marks, crop_marks, *field_lines, *tower_labels)

    # ani must stay referenced or the animation stops
    ani = FuncAnimation(fig, update, interval=REFRESH_MS, blit=True,  # noqa: F841
                        cache_frame_data=False)
    # full screen, press F to leave it
    # fig.canvas.manager.full_screen_toggle()
    plt.show()


if __name__ == "__main__":
    run_hud()