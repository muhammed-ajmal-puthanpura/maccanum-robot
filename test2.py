"""
Interactive Dijkstra map planner + Wi-Fi UDP control for the ESP32 mecanum robot.
8-adjacency pathfinding. Strafe replaced by rotate+forward with smart heading tracking.
Animated car icon + visited-cell highlighting.
Ultrasonic obstacle detection with automatic replanning (pre-move + in-move).
Low-latency execution: deadline-based waits, lightweight redraw while running.
Threading model: one background motion worker at a time; every GUI update goes
through ui_queue and is applied on the main thread by a 50 ms timer, so
matplotlib/Tk are never touched off-thread. Controls lock while a worker holds
executing_lock. Strafe demo buttons step the car one cell left/right.
"""

import heapq
import math
import os
import queue
import re
import socket
import threading
import time
import tkinter as tk
from tkinter import messagebox

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.widgets import Button

# ---------------- Network / robot settings ----------------
ESP32_IP = "192.168.137.155"  # robot's IP - shown in window title, status
UDP_PORT = 8888              # bar and console banner at startup
GRID_CELL_CM = 20
ROWS, COLS = 8, 12
SPEED_LEVEL = 4

# ---------------- Timing (balanced: smooth + accurate) ----------------
STRAIGHT_MS      = 350      # physical travel time for 1 cell (forward)
STRAFE_MS        = 350      # sideways cell time - tune if the strafe
                            # overshoots/undershoots; no re-flash needed
DIAG_MS          = 650      # physical travel time for 1 diagonal
GAP_AFTER_MOVE_S = 0.10     # was 0.00 - gives motors time to settle
TURN_SETTLE_S    = 0.20     # was 0.08 - back to original
SOCK_TIMEOUT_S   = 0.12
POLL_STEP_S      = 0.03
TURN_REPLY_TO_S  = 6.0   # must exceed firmware TURN_TIMEOUT_MS (5000 ms) + margin

# ---------------- Theme colours ----------------
COL_BG           = "#1a1a2e"
COL_GRID_BG      = "#16213e"
COL_OBSTACLE     = "#2c2c54"
COL_OBS_EDGE     = "#3d3d6b"
COL_PATH         = "#00d2ff"
COL_PATH_LINE    = "#00b4d8"
COL_VISITED      = "#2ecc71"
COL_VISITED_EDGE = "#27ae60"
COL_START        = "#ff6348"
COL_GOAL         = "#ffa502"
COL_CAR_BODY     = "#ff4757"
COL_CAR_EDGE     = "#ffffff"
COL_CAR_WIND     = "#70a1ff"
COL_CAR_WHEEL    = "#2f3542"
COL_GRID_LINE    = "#394867"
COL_TITLE        = "#e8e8e8"
COL_STATUS       = "#aaaaaa"
COL_BTN_FACE     = "#0a3d62"
COL_BTN_TEXT     = "#ffffff"
COL_NEW_OBS      = "#e84393"
COL_NEW_OBS_EDGE = "#d63031"

# ---------------- Global state ----------------
# grid values: 0=free, 1=user obstacle, 2=detected obstacle
grid = [[0 for _ in range(COLS)] for _ in range(ROWS)]
START = (0, 0)
GOAL  = (ROWS - 1, COLS - 1)
path = []
commands = []
mode = "obstacle"

visited     = set()
car_pos     = None
car_heading = 0

# When True, redraw() skips expensive decorations (cell labels) for speed.
fast_draw = False

abort_flag     = threading.Event()
executing_lock = threading.Lock()

# GUI updates from background workers go through this queue; the main thread
# drains it on a matplotlib timer (ui_process_events). Never draw off-thread.
ui_queue = queue.Queue()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.settimeout(SOCK_TIMEOUT_S)

# Startup banner: shows WHICH file is running and WHERE it points, so a
# stale copy elsewhere can never be mistaken for the current one.
print("=" * 62)
print(f"  Mecanum planner : {os.path.abspath(__file__)}")
_default_note = ("   <-- STILL THE DEFAULT!"
                 if ESP32_IP == "192.168.1.10" else "")
print(f"  Robot target    : {ESP32_IP}:{UDP_PORT}{_default_note}")

# Best-effort reachability check: firmware answers "PING" with "PONG".
try:
    sock.sendto(b"PING", (ESP32_IP, UDP_PORT))
    _ping_reply, _ = sock.recvfrom(64)
    _robot_online = "PONG" in _ping_reply.decode(errors="replace")
except (socket.timeout, OSError):
    _robot_online = False
print(f"  Robot ping      : "
      f"{'PONG - online' if _robot_online else 'no reply (robot off or wrong IP)'}")
print("=" * 62)

_tk_root = tk.Tk()
_tk_root.withdraw()

# Single-instance guard: two planner windows would send conflicting commands
# to the same robot. A localhost TCP lock is released automatically by the OS
# if a process dies, so there is no stale-lock cleanup.
_instance_lock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
try:
    _instance_lock.bind(("127.0.0.1", 47289))
    _instance_lock.listen(1)
except OSError:
    print("Another Mecanum Planner instance holds lock port 47289 - exiting.")
    messagebox.showwarning(
        "Already running",
        "Another Mecanum Planner window is already open.\n\n"
        "Two instances send conflicting commands to the robot.\n"
        "Close the other window first. If no other window is\n"
        "visible, an old process may still be running - check\n"
        "Task Manager / Activity Monitor, or run: pkill -f test2.py")
    raise SystemExit(0)

# Detect duplicate ESP32_IP assignments: if the new IP was added as an extra
# line ABOVE the original, the original line later in the file silently wins.
try:
    with open(__file__, encoding="utf-8") as _src:
        _ip_lines = [i + 1 for i, _ln in enumerate(_src)
                     if re.match(r"\s*ESP32_IP\s*=(?!=)", _ln)]
    if len(_ip_lines) > 1:
        messagebox.showwarning(
            "Duplicate ESP32_IP",
            "This file assigns ESP32_IP more than once:\n"
            f"    lines {_ip_lines}\n\n"
            "The LAST assignment wins - your earlier edit is ignored.\n"
            "Edit the last line shown above (or delete the extras),\n"
            "save the file, then run it again.")
except OSError:
    pass

# Safety: intercept the classic mistake of running a copy whose ESP32_IP is
# still the shipped default - motion commands would go to the wrong machine.
if ESP32_IP == "192.168.1.10":
    if not messagebox.askyesno(
            "Check robot IP",
            "ESP32_IP in the file you just ran is still the default:\n\n"
            f"    {os.path.abspath(__file__)}\n\n"
            "Edit ESP32_IP (near the top) OF THIS EXACT FILE, save it,\n"
            "then run it again - or download the latest test2.py.\n\n"
            "Continue with 192.168.1.10 anyway?"):
        raise SystemExit(0)

# ---------------- Direction / heading ----------------
HEADING_TO_DELTA = {
    0:   (-1, 0),
    90:  (0, 1),
    180: (1, 0),
    270: (0, -1),
}

# ---------------- Pathfinding ----------------
SQRT2 = math.sqrt(2)
NEIGHBORS = [
    (-1,  0, "W", 1.0), ( 1,  0, "S", 1.0),
    ( 0, -1, "A", 1.0), ( 0,  1, "D", 1.0),
    (-1, -1, "Q", SQRT2), (-1,  1, "E", SQRT2),
    ( 1, -1, "Z", SQRT2), ( 1,  1, "C", SQRT2),
]

MOVE_HEADING  = {"W": 0, "D": 90, "S": 180, "A": 270}
DIAGONAL_CMDS = {"Q", "E", "Z", "C"}


def is_blocked(r, c):
    """A cell is blocked if it's a user obstacle (1) or detected obstacle (2)."""
    return grid[r][c] != 0


def neighbors(cell):
    r, c = cell
    for dr, dc, cmd, cost in NEIGHBORS:
        nr, nc = r + dr, c + dc
        if not (0 <= nr < ROWS and 0 <= nc < COLS):
            continue
        if is_blocked(nr, nc):
            continue
        if dr != 0 and dc != 0:
            if is_blocked(r + dr, c) or is_blocked(r, c + dc):
                continue
        yield (nr, nc), cmd, cost


def dijkstra(start, goal):
    distances = {start: 0.0}
    previous = {}
    command_to = {}
    queue = [(0.0, start)]
    while queue:
        dist, current = heapq.heappop(queue)
        if dist != distances.get(current):
            continue
        if current == goal:
            break
        for nxt, cmd, cost in neighbors(current):
            new_dist = dist + cost
            if new_dist < distances.get(nxt, float("inf")):
                distances[nxt]  = new_dist
                previous[nxt]   = current
                command_to[nxt] = cmd
                heapq.heappush(queue, (new_dist, nxt))
    if goal not in distances:
        return [], []
    cells = [goal]
    cmds  = []
    cur = goal
    while cur != start:
        cmds.append(command_to[cur])
        cur = previous[cur]
        cells.append(cur)
    cells.reverse()
    cmds.reverse()
    return cells, cmds


# ---------------- Heading planner ----------------
def shortest_rotation(current, target):
    diff = (target - current) % 360
    if diff == 0:   return []
    if diff == 90:  return ["R90"]
    if diff == 180: return ["R90", "R90"]
    if diff == 270: return ["L90"]
    return []


def expand_commands(raw_commands, start_heading=0):
    """Expand with optional starting heading (for replanning)."""
    expanded = []
    heading = start_heading
    for cmd in raw_commands:
        if cmd in DIAGONAL_CMDS:
            turns = shortest_rotation(heading, 0)
            expanded.extend(turns)
            heading = 0
            expanded.append(cmd)
        elif cmd in MOVE_HEADING:
            target = MOVE_HEADING[cmd]
            turns = shortest_rotation(heading, target)
            expanded.extend(turns)
            heading = target
            expanded.append("W")
    return expanded, heading


# ---------------- UDP ----------------
def udp_send(data, want_reply=True):
    """Send a command. Returns the reply string, or None on timeout."""
    try:
        sock.sendto(data.encode("ascii") if isinstance(data, str)
                    else data, (ESP32_IP, UDP_PORT))
    except OSError as e:
        print(f"Send failed: {e}")
        return None
    if not want_reply:
        return None
    try:
        reply, _ = sock.recvfrom(128)
        r = reply.decode(errors="replace")
        print(f"  ESP32: {r}")
        return r
    except socket.timeout:
        return None


def udp_wait_reply(keyword, timeout=TURN_REPLY_TO_S):
    """Wait for a specific keyword; also return early on OBSTACLE."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if abort_flag.is_set():
            return None
        try:
            reply, _ = sock.recvfrom(128)
            r = reply.decode(errors="replace")
            print(f"  ESP32: {r}")
            if keyword in r or "OBSTACLE" in r or "ERROR" in r \
                    or "STOPPED" in r:
                return r
        except socket.timeout:
            continue
    return None


def udp_check_obstacle_nonblocking():
    """Non-blocking peek: return True if OBSTACLE_DETECTED was received."""
    try:
        sock.settimeout(0.0)
        reply, _ = sock.recvfrom(128)
        r = reply.decode(errors="replace")
        if "OBSTACLE" in r:
            print(f"  >>> OBSTACLE received: {r}")
            return True
    except (socket.timeout, BlockingIOError, OSError):
        pass
    finally:
        sock.settimeout(SOCK_TIMEOUT_S)
    return False


def udp_drain():
    """Flush any stale packets sitting in the receive buffer."""
    try:
        sock.settimeout(0.0)
        while True:
            try:
                sock.recvfrom(256)
            except (socket.timeout, BlockingIOError, OSError):
                break
    finally:
        sock.settimeout(SOCK_TIMEOUT_S)


# ---------------- Car drawing ----------------
def draw_car_icon(ax_obj, row, col, heading_deg):
    size = 0.32
    body = mpatches.FancyBboxPatch(
        (col - size, row - size), size * 2, size * 2,
        boxstyle="round,pad=0.06",
        facecolor=COL_CAR_BODY, edgecolor=COL_CAR_EDGE,
        linewidth=2.0, zorder=15)
    ax_obj.add_patch(body)

    ws, wh = 0.18, 0.12
    angle_rad = math.radians(-heading_deg)
    wx = col - (-0.08) * math.sin(angle_rad)
    wy = row + (-0.08) * math.cos(angle_rad)
    windshield = mpatches.FancyBboxPatch(
        (wx - ws/2, wy - wh/2), ws, wh,
        boxstyle="round,pad=0.02",
        facecolor=COL_CAR_WIND, edgecolor="none", zorder=16)
    ax_obj.add_patch(windshield)

    angle_math = math.radians(-heading_deg + 90)
    dx = 0.32 * math.cos(angle_math)
    dy = -0.32 * math.sin(angle_math)
    ax_obj.annotate("", xy=(col + dx, row + dy), xytext=(col, row),
                    arrowprops=dict(arrowstyle="-|>", color="white",
                                    lw=2.5, mutation_scale=14), zorder=17)

    wheel_local = [(-0.26, -0.30), (0.26, -0.30),
                   (-0.26, 0.30),  (0.26, 0.30)]
    cr = math.cos(math.radians(-heading_deg))
    sr_v = math.sin(math.radians(-heading_deg))
    for lx, ly in wheel_local:
        rx = lx * cr - ly * sr_v
        ry = lx * sr_v + ly * cr
        whl = mpatches.Rectangle(
            (col + rx - 0.05, row + ry - 0.07), 0.10, 0.14,
            facecolor=COL_CAR_WHEEL, edgecolor="#555555",
            linewidth=0.7, zorder=16)
        ax_obj.add_patch(whl)


# ---------------- Figure setup ----------------
fig, ax = plt.subplots(figsize=(12, 7))
fig.patch.set_facecolor(COL_BG)
try:   # persistent reminder of which robot this window talks to
    fig.canvas.manager.set_window_title(
        f"Mecanum Planner  -  robot {ESP32_IP}:{UDP_PORT}")
except Exception:
    pass
plt.subplots_adjust(bottom=0.20)

status_ax = fig.add_axes([0.05, 0.13, 0.90, 0.04])
status_ax.set_facecolor(COL_BG)
status_ax.set_xticks([]); status_ax.set_yticks([])
for sp in status_ax.spines.values():
    sp.set_visible(False)
status_text = status_ax.text(
    0.5, 0.5,
    f"Ready  -  robot {ESP32_IP}:{UDP_PORT} "
    f"({'PONG - online' if _robot_online else 'no reply yet'})"
    f"  -  click cells to toggle obstacles",
    transform=status_ax.transAxes, ha="center", va="center",
    fontsize=10, color=COL_STATUS, fontstyle="italic", fontfamily="monospace")


def set_status(msg, color=COL_STATUS):
    status_text.set_text(msg)
    status_text.set_color(color)
    fig.canvas.draw_idle()


def redraw():
    ax.clear()
    ax.set_facecolor(COL_GRID_BG)

    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == 1:
                # User-placed obstacle
                rect = mpatches.FancyBboxPatch(
                    (c - 0.46, r - 0.46), 0.92, 0.92,
                    boxstyle="round,pad=0.04",
                    facecolor=COL_OBSTACLE, edgecolor=COL_OBS_EDGE,
                    linewidth=1.2, zorder=3)
                ax.add_patch(rect)
                ax.text(c, r, "X", ha="center", va="center",
                        fontsize=13, color="#7f849c", zorder=4,
                        fontweight="bold")
            elif grid[r][c] == 2:
                # Dynamically detected obstacle
                rect = mpatches.FancyBboxPatch(
                    (c - 0.46, r - 0.46), 0.92, 0.92,
                    boxstyle="round,pad=0.04",
                    facecolor=COL_NEW_OBS, edgecolor=COL_NEW_OBS_EDGE,
                    linewidth=2, zorder=3)
                ax.add_patch(rect)
                ax.text(c, r, "!", ha="center", va="center",
                        fontsize=14, color="white", zorder=4,
                        fontweight="bold")
            elif (r, c) in visited:
                rect = mpatches.FancyBboxPatch(
                    (c - 0.46, r - 0.46), 0.92, 0.92,
                    boxstyle="round,pad=0.04",
                    facecolor=COL_VISITED, edgecolor=COL_VISITED_EDGE,
                    linewidth=1, alpha=0.45, zorder=3)
                ax.add_patch(rect)

    if path and len(path) > 1:
        pc = [c for (r, c) in path]
        pr = [r for (r, c) in path]
        ax.plot(pc, pr, color="#000000", lw=5, alpha=0.2, zorder=5)
        ax.plot(pc, pr, color=COL_PATH_LINE, lw=2.5, alpha=0.8,
                linestyle="--", zorder=6)
        ax.scatter(pc, pr, s=30, color=COL_PATH, edgecolors="white",
                   linewidths=0.5, zorder=7, alpha=0.8)

    sr, sc = START
    start_circle = mpatches.Circle((sc, sr), 0.35, facecolor=COL_START,
                                   edgecolor="white", linewidth=2, zorder=10)
    ax.add_patch(start_circle)
    ax.text(sc, sr, "S", ha="center", va="center",
            fontsize=11, fontweight="bold", color="white", zorder=11)
    ax.annotate("", xy=(sc, sr - 0.38), xytext=(sc, sr),
                arrowprops=dict(arrowstyle="-|>", color="yellow", lw=2), zorder=12)
    ax.text(sc, sr + 0.47, "FRONT^", color="yellow",
            ha="center", va="top", fontsize=6, fontweight="bold", zorder=12)

    gr, gc = GOAL
    goal_circle = mpatches.Circle((gc, gr), 0.35, facecolor=COL_GOAL,
                                  edgecolor="white", linewidth=2, zorder=10)
    ax.add_patch(goal_circle)
    ax.text(gc, gr, "G", ha="center", va="center",
            fontsize=11, fontweight="bold", color="white", zorder=11)

    for x in range(COLS + 1):
        ax.axvline(x - 0.5, color=COL_GRID_LINE, linewidth=0.7, alpha=0.5)
    for y in range(ROWS + 1):
        ax.axhline(y - 0.5, color=COL_GRID_LINE, linewidth=0.7, alpha=0.5)

    # Cell coordinate labels are expensive (96 text objects) - skip while running.
    if not fast_draw:
        for r in range(ROWS):
            for c in range(COLS):
                if grid[r][c] == 0 and (r, c) not in (START, GOAL):
                    ax.text(c, r + 0.38, f"{r},{c}", ha="center", va="center",
                            fontsize=5, color="#555555", alpha=0.4, zorder=2)

    if car_pos is not None:
        draw_car_icon(ax, car_pos[0], car_pos[1], car_heading)

    ax.set_xlim(-0.5, COLS - 0.5)
    ax.set_ylim(ROWS - 0.5, -0.5)
    ax.set_xticks(range(COLS))
    ax.set_yticks(range(ROWS))
    ax.tick_params(colors="#777777", labelsize=8)

    mode_labels = {"obstacle": "[#] Obstacle",
                   "start":    "[S] Set Start",
                   "goal":     "[G] Set Goal"}
    ax.set_title(
        f"ESP32 Mecanum Robot  -  Dijkstra 8-adj  -  "
        f"Mode: {mode_labels.get(mode, mode)}  -  "
        f"Cell: {GRID_CELL_CM}cm  -  Grid: {ROWS}x{COLS}",
        fontsize=12, fontweight="bold", color=COL_TITLE, pad=12)

    # Prevent matplotlib minorTicks IndexError crash on redraw.
    ax.minorticks_on()
    fig.canvas.draw_idle()


# ---------------- UI event queue (any thread -> main thread) ----------------
def ui_post(event, *payload):
    """Queue a GUI update from a background thread; drained by ui_process_events."""
    ui_queue.put((event, payload))


def ui_process_events():
    """Main-thread timer callback: apply every pending GUI update in order."""
    while True:
        try:
            event, payload = ui_queue.get_nowait()
        except queue.Empty:
            return
        if event == "status":
            set_status(payload[0], payload[1] if len(payload) > 1 else COL_STATUS)
        elif event == "redraw":
            redraw()


# ---------------- Animation + obstacle polling ----------------
def animated_wait(deadline, to_r, to_c, hdg):
    """
    Snap car to target cell, then wait until `deadline` (absolute monotonic time)
    while polling for OBSTACLE_DETECTED.

    Because the deadline is anchored to the instant the UDP packet was sent,
    the time spent redrawing is absorbed into the robot's travel window instead
    of being added on top of it.
    """
    global car_pos, car_heading
    car_heading = hdg
    car_pos = (to_r, to_c)
    visited.add((to_r, to_c))
    ui_post("redraw")

    while time.monotonic() < deadline:
        if abort_flag.is_set():
            return "ABORT"
        if udp_check_obstacle_nonblocking():
            return "OBSTACLE"
        remaining = deadline - time.monotonic()
        time.sleep(min(POLL_STEP_S, max(0.0, remaining)))
    return "OK"


# ---------------- Click / mode handlers ----------------
def cell_from_event(event):
    if event.inaxes != ax or event.xdata is None:
        return None
    c = int(math.floor(event.xdata + 0.5))
    r = int(math.floor(event.ydata + 0.5))
    if 0 <= r < ROWS and 0 <= c < COLS:
        return (r, c)
    return None


def on_click(event):
    global START, GOAL, path, commands, car_pos
    if executing_lock.locked():
        set_status("[BUSY] Robot running - grid editing locked", COL_GOAL)
        return
    cell = cell_from_event(event)
    if cell is None:
        return
    r, c = cell
    if mode == "obstacle":
        if cell in (START, GOAL):
            return
        # Toggle only user obstacles (value 1), ignore detected (2)
        if grid[r][c] == 1:
            grid[r][c] = 0
        elif grid[r][c] == 0:
            grid[r][c] = 1
    elif mode == "start":
        if is_blocked(r, c):
            return
        START = cell
    elif mode == "goal":
        if is_blocked(r, c):
            return
        GOAL = cell
    path, commands = [], []
    visited.clear()
    car_pos = None
    redraw()


def set_mode(new_mode):
    global mode
    if executing_lock.locked():
        set_status("[BUSY] Robot running - mode locked", COL_GOAL)
        return
    mode = new_mode
    labels = {"obstacle": "Click cells to toggle walls",
              "start":    "Click a free cell to set START",
              "goal":     "Click a free cell to set GOAL"}
    set_status(labels.get(new_mode, ""), COL_STATUS)
    redraw()


def find_path(event=None):
    global path, commands, car_pos
    if executing_lock.locked():
        set_status("[BUSY] Robot running - plan again after it finishes", COL_GOAL)
        return
    if is_blocked(*START) or is_blocked(*GOAL):
        messagebox.showerror("Invalid map", "Start and goal must be on free cells.")
        return
    path, commands = dijkstra(START, GOAL)
    visited.clear()
    car_pos = None
    if not path:
        set_status("[!] No path found - check obstacles", "#ff6348")
        messagebox.showwarning("No route", "No path exists.")
    else:
        expanded, final_heading = expand_commands(commands)
        total_cm = sum(
            GRID_CELL_CM * (SQRT2 if c in DIAGONAL_CMDS else 1.0)
            for c in commands)
        turns = sum(1 for c in expanded if c in ("R90", "L90"))
        moves = len(expanded) - turns
        set_status(
            f"[OK] Path: {len(path)} cells  {total_cm:.0f}cm  "
            f"{moves} moves + {turns} turns  heading->{final_heading} deg",
            COL_PATH)
        print("Route cells  :", path)
        print("Expanded     :", expanded)
    redraw()


# ---------------- Obstacle handling ----------------
def get_obstacle_cell(current_cell, heading):
    """Return the grid cell directly in front of the robot."""
    dr, dc = HEADING_TO_DELTA.get(heading, (0, 0))
    nr, nc = current_cell[0] + dr, current_cell[1] + dc
    if 0 <= nr < ROWS and 0 <= nc < COLS:
        return (nr, nc)
    return None


def mark_obstacle(cell):
    """Mark a cell as dynamically detected (value 2)."""
    if cell and 0 <= cell[0] < ROWS and 0 <= cell[1] < COLS:
        if cell == GOAL:
            print(f"  WARNING: obstacle is on GOAL {cell} - not marking")
            return
        grid[cell[0]][cell[1]] = 2
        print(f"  NEW OBSTACLE marked at {cell}")


def replan_from(current_cell, current_heading):
    """Run Dijkstra from current cell to GOAL. Return (path, raw_cmds, expanded)."""
    global path, commands
    new_path, new_cmds = dijkstra(current_cell, GOAL)
    if not new_path:
        return None, None, None

    path = new_path
    commands = new_cmds
    expanded, _ = expand_commands(new_cmds, start_heading=current_heading)
    print(f"  REPLANNED from {current_cell}: {len(new_path)} cells, "
          f"{len(expanded)} steps")
    return new_path, new_cmds, expanded


# ---------------- Execution with obstacle handling ----------------
def _execute_worker(raw_cmds):
    global car_pos, car_heading, path, commands, fast_draw

    expanded, _ = expand_commands(raw_cmds)
    path_idx = 0
    heading = 0
    current_path = list(path)
    current_raw  = list(raw_cmds)
    raw_idx = 0

    fast_draw = True

    def handle_obstacle(current_cell, hdg):
        """Mark obstacle in front and replan. Returns new tuple or None."""
        obs_cell = get_obstacle_cell(current_cell, hdg)
        mark_obstacle(obs_cell)
        ui_post("status", f"[!] Obstacle at {obs_cell} - replanning...",
                COL_NEW_OBS)
        ui_post("redraw")
        udp_drain()
        return replan_from(current_cell, hdg)

    try:
        car_pos = (current_path[0][0], current_path[0][1])
        car_heading = 0
        visited.add(current_path[0])
        ui_post("status", f">> Starting - {len(expanded)} steps", COL_GOAL)
        ui_post("redraw")
        udp_drain()

        cmd_idx = 0
        while cmd_idx < len(expanded):
            if abort_flag.is_set():
                print("Execution aborted.")
                break

            command = expanded[cmd_idx]
            ui_post(
                "status",
                f">> {cmd_idx+1}/{len(expanded)}: {command}  "
                f"({current_path[path_idx][0]},{current_path[path_idx][1]})  "
                f"hdg {heading} deg", COL_GOAL)

            # ---------------- TURNS ----------------
            if command in ("R90", "L90"):
                print(f"Step {cmd_idx+1}: {command}")
                udp_drain()
                udp_send(command, want_reply=False)
                if command == "R90":
                    heading = (heading + 90) % 360
                else:
                    heading = (heading - 90) % 360
                car_heading = heading
                ui_post("redraw")

                r = udp_wait_reply("TURN_DONE", timeout=TURN_REPLY_TO_S)
                if r and "OBSTACLE" in r:
                    current_cell = current_path[path_idx]
                    new_path, new_raw, new_expanded = handle_obstacle(
                        current_cell, heading)
                    if new_expanded is None:
                        ui_post("status", "[X] No path around obstacle!",
                                "#ff4757")
                        break
                    current_path, current_raw, expanded = \
                        new_path, new_raw, new_expanded
                    path_idx = raw_idx = cmd_idx = 0
                    ui_post("status",
                            f"[R] Replanned - {len(expanded)} new steps",
                            COL_PATH)
                    ui_post("redraw")
                    continue
                if r and "TURN_DONE" in r:
                    if TURN_SETTLE_S > 0:
                        time.sleep(TURN_SETTLE_S)
                    cmd_idx += 1
                else:
                    # Timeout / ERROR / STOPPED without TURN_DONE: the turn
                    # did not complete - heading is uncertain, so stop.
                    if abort_flag.is_set():
                        ui_post("status", "[STOP] Aborted", "#ff4757")
                    else:
                        ui_post("status",
                                "[X] Turn failed/timeout - stopping",
                                "#ff4757")
                    print("Turn ended without TURN_DONE.")
                    break

            # ---------------- FORWARD ----------------
            elif command == "W":
                print(f"Step {cmd_idx+1}: W (hdg {heading})")
                if raw_idx < len(current_raw):
                    raw_idx += 1
                    from_r, from_c = current_path[path_idx]
                    if path_idx + 1 < len(current_path):
                        path_idx += 1
                    to_r, to_c = current_path[path_idx]

                    udp_drain()
                    t_send = time.monotonic()
                    reply = udp_send(f"W{SPEED_LEVEL},{STRAIGHT_MS}")

                    if reply and "OBSTACLE" in reply:
                        # Pre-move block: robot never started.
                        result = "OBSTACLE"
                    else:
                        deadline = t_send + STRAIGHT_MS / 1000.0 + GAP_AFTER_MOVE_S
                        result = animated_wait(deadline, to_r, to_c, heading)

                    if result == "OBSTACLE":
                        # Revert to previous cell
                        car_pos = (from_r, from_c)
                        visited.discard((to_r, to_c))
                        path_idx -= 1
                        current_cell = (from_r, from_c)

                        new_path, new_raw, new_expanded = handle_obstacle(
                            current_cell, heading)
                        if new_expanded is None:
                            ui_post("status",
                                    "[X] No path around obstacle!", "#ff4757")
                            break
                        current_path, current_raw, expanded = \
                            new_path, new_raw, new_expanded
                        path_idx = raw_idx = cmd_idx = 0
                        ui_post("status",
                                f"[R] Replanned - {len(expanded)} new steps",
                                COL_PATH)
                        ui_post("redraw")
                        continue

                    if result == "ABORT":
                        break

                cmd_idx += 1

            # ---------------- DIAGONALS ----------------
            elif command in DIAGONAL_CMDS:
                print(f"Step {cmd_idx+1}: {command}")
                if raw_idx < len(current_raw):
                    raw_idx += 1
                    from_r, from_c = current_path[path_idx]
                    if path_idx + 1 < len(current_path):
                        path_idx += 1
                    to_r, to_c = current_path[path_idx]

                    udp_drain()
                    t_send = time.monotonic()
                    reply = udp_send(f"{command}{SPEED_LEVEL},{DIAG_MS}")

                    if reply and "OBSTACLE" in reply:
                        result = "OBSTACLE"
                    else:
                        deadline = t_send + DIAG_MS / 1000.0 + GAP_AFTER_MOVE_S
                        result = animated_wait(deadline, to_r, to_c, heading)

                    if result == "OBSTACLE":
                        car_pos = (from_r, from_c)
                        visited.discard((to_r, to_c))
                        path_idx -= 1
                        current_cell = (from_r, from_c)

                        new_path, new_raw, new_expanded = handle_obstacle(
                            current_cell, heading)
                        if new_expanded is None:
                            ui_post("status",
                                    "[X] No path around obstacle!", "#ff4757")
                            break
                        current_path, current_raw, expanded = \
                            new_path, new_raw, new_expanded
                        path_idx = raw_idx = cmd_idx = 0
                        ui_post("status",
                                f"[R] Replanned - {len(expanded)} new steps",
                                COL_PATH)
                        ui_post("redraw")
                        continue

                    if result == "ABORT":
                        break

                cmd_idx += 1
            else:
                cmd_idx += 1

        udp_send("X0", want_reply=False)

        if not abort_flag.is_set():
            if car_pos == GOAL:
                ui_post("status", "[OK] GOAL REACHED!", "#2ecc71")
            else:
                ui_post("status", "[OK] Done", "#2ecc71")
        else:
            ui_post("status", "[STOP] Aborted", "#ff4757")

        fast_draw = False
        ui_post("redraw")

    finally:
        fast_draw = False
        executing_lock.release()


def execute_path(event=None):
    if not commands:
        messagebox.showinfo("No path", "Click 'Find Path' first.")
        return
    if not executing_lock.acquire(blocking=False):
        messagebox.showwarning("Busy", "Already running.")
        return
    expanded, final_heading = expand_commands(commands)
    msg = (f"Send {len(expanded)} steps to {ESP32_IP}?\n\n"
           f"Place robot on START facing grid-UP.\n"
           f"Final heading: {final_heading} deg\n\n"
           f"Ultrasonic obstacle detection is active.\n"
           f"Robot refuses to start a move if something is\n"
           f"already within 10cm, and stops mid-move too.")
    if not messagebox.askyesno("Start robot?", msg):
        executing_lock.release()
        return
    abort_flag.clear()
    visited.clear()
    udp_drain()
    snapshot = list(commands)
    thread = threading.Thread(target=_execute_worker,
                              args=(snapshot,), daemon=True)
    try:
        thread.start()
    except Exception:
        executing_lock.release()
        raise


def stop_robot(event=None):
    abort_flag.set()
    udp_send("X0", want_reply=False)
    set_status("[STOP] STOPPED", "#ff4757")


def strafe_demo(sign):
    """Demo: step one cell sideways (sign<0 = left, sign>0 = right) relative to
    the car's current heading. Sends a single A/D move and animates it."""
    if executing_lock.locked():
        set_status("[BUSY] Wait for the current move to finish", COL_GOAL)
        return

    # Work out the target cell on the main thread (state is stable while unlocked)
    base = car_pos if car_pos is not None else START
    heading = car_heading if car_pos is not None else 0
    lateral = HEADING_TO_DELTA[(heading + (-90 if sign < 0 else 90)) % 360]
    tr, tc = base[0] + lateral[0], base[1] + lateral[1]
    if not (0 <= tr < ROWS and 0 <= tc < COLS):
        set_status("[!] Grid edge - cannot strafe further", "#ff6348")
        return
    if is_blocked(tr, tc):
        set_status(f"[!] Cell ({tr},{tc}) is blocked", "#ff6348")
        return

    if not executing_lock.acquire(blocking=False):   # re-check, should not fail
        set_status("[BUSY] Wait for the current move to finish", COL_GOAL)
        return
    abort_flag.clear()
    udp_drain()
    thread = threading.Thread(target=_strafe_worker,
                              args=(sign, tr, tc, heading, base), daemon=True)
    try:
        thread.start()
    except Exception:
        executing_lock.release()
        raise


def _strafe_worker(sign, to_r, to_c, heading, from_pos):
    """Background thread: animate one strafe step; all GUI updates via ui_queue."""
    global car_pos, car_heading, fast_draw
    fast_draw = True
    label = "left" if sign < 0 else "right"
    cmd = "A" if sign < 0 else "D"
    try:
        car_pos, car_heading = from_pos, heading
        ui_post("status", f">> Strafe {label}: ({from_pos[0]},{from_pos[1]})"
                f" -> ({to_r},{to_c})", COL_GOAL)
        ui_post("redraw")
        udp_drain()
        t_send = time.monotonic()
        udp_send(f"{cmd}{SPEED_LEVEL},{STRAFE_MS}", want_reply=False)
        deadline = t_send + STRAFE_MS / 1000.0 + GAP_AFTER_MOVE_S
        result = animated_wait(deadline, to_r, to_c, heading)
        if result == "OK":
            ui_post("status", f"[OK] Strafed {label} to ({to_r},{to_c})",
                    COL_PATH)
        else:
            car_pos = from_pos
            visited.discard((to_r, to_c))
            ui_post("status",
                    "[STOP] Strafe aborted" if result == "ABORT"
                    else "[!] Obstacle during strafe - reverted",
                    "#ff4757" if result == "ABORT" else COL_NEW_OBS)
        ui_post("redraw")
    finally:
        fast_draw = False
        executing_lock.release()


def reset_map(event=None):
    global grid, START, GOAL, path, commands, car_pos
    if executing_lock.locked():
        set_status("[BUSY] Robot running - reset locked", COL_GOAL)
        return
    grid = [[0]*COLS for _ in range(ROWS)]
    START, GOAL = (0, 0), (ROWS-1, COLS-1)
    path, commands = [], []
    visited.clear()
    car_pos = None
    set_status("Map reset", COL_STATUS)
    redraw()


def clear_path(event=None):
    global path, commands, car_pos
    if executing_lock.locked():
        set_status("[BUSY] Robot running - clear locked", COL_GOAL)
        return
    path, commands = [], []
    visited.clear()
    car_pos = None
    # Also clear detected obstacles (value 2)
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == 2:
                grid[r][c] = 0
    set_status("Path cleared (detected obstacles removed)", COL_STATUS)
    redraw()


# ---------------- Buttons ----------------
def make_btn(label, x, cb, w=0.10, face=COL_BTN_FACE):
    bax = fig.add_axes([x, 0.03, w, 0.06])
    bax.set_facecolor(face)
    b = Button(bax, label, color=face, hovercolor="#1e5f8a")
    b.label.set_color(COL_BTN_TEXT)
    b.label.set_fontweight("bold")
    b.label.set_fontsize(9)
    b.on_clicked(cb)
    return b


buttons = [
    make_btn("# Obstacle", 0.020, lambda e: set_mode("obstacle"), w=0.086),
    make_btn("S Start",    0.117, lambda e: set_mode("start"),    w=0.086),
    make_btn("G Goal",     0.213, lambda e: set_mode("goal"),     w=0.086),
    make_btn("Find Path",  0.310, find_path, w=0.086),
    make_btn(">> SEND",    0.406, execute_path, w=0.086, face="#0a7e1f"),
    make_btn("!! STOP",    0.503, stop_robot,   w=0.086, face="#8e1010"),
    make_btn("Clear",      0.600, clear_path,   w=0.086),
    make_btn("Reset",      0.696, reset_map,    w=0.086),
    make_btn("◄ STRAFE L", 0.793, lambda e: strafe_demo(-1),
             w=0.086, face="#5b3a9e"),
    make_btn("STRAFE R ►", 0.889, lambda e: strafe_demo(1),
             w=0.086, face="#5b3a9e"),
]

# Drain worker -> GUI events on the main thread while the figure is shown.
ui_timer = fig.canvas.new_timer(interval=50)
ui_timer.add_callback(ui_process_events)
ui_timer.start()

fig.canvas.mpl_connect("button_press_event", on_click)
redraw()
plt.show()

try:
    sock.sendto(b"X0", (ESP32_IP, UDP_PORT))
except OSError:
    pass
sock.close()