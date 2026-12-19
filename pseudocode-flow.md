# Pseudocode Flow — maccanum-robot

Plain-language pseudocode for both halves of the system: the Python planner/GUI
(`test2.py`) and the ESP32 firmware (`test2.ino`). Mirrors the real code 1:1,
with the actual constants where they matter.

---

## 1. Python side — `test2.py`

### 1.1 Startup

```
INITIALIZE
    open UDP socket (timeout 0.12 s) to ESP32 at ESP32_IP:8888
    print banner: absolute path of this file + target ESP32_IP:UDP_PORT
    ping the robot once (UDP "PING" → firmware replies "PONG");
        result printed in banner + shown in the status bar
    create hidden Tk root (for message boxes)
    single-instance guard: bind localhost TCP 47289
        if bind fails → "Already running" warning dialog → exit
        (a dead process releases the lock automatically)
    if ESP32_IP still equals the shipped default 192.168.1.10
        → "Check robot IP" confirm dialog (shows the executed file's
          absolute path); No = exit  (catches a stale copy)
    scan own source: if ESP32_IP is assigned more than once
        → warning with both line numbers (the LAST assignment wins,
          so an edit added above the original line is ignored)
    create matplotlib window:
        window title = "Mecanum Planner - robot <IP>:8888"
        status bar starts with "Ready - robot <IP>:8888 - ..."
        dark-themed 8×12 grid (cell = 20 cm)
        status bar
        buttons: [# Obstacle] [S Start] [G Goal] [Find Path] [>> SEND] [!! STOP] [Clear] [Reset] [◄ STRAFE L] [STRAFE R ►]
    start 50 ms main-thread timer that drains ui_queue (see 1.4)
    draw grid  (START=(0,0), GOAL=(7,11), no obstacles)

WAIT for user interaction (plt.show blocks here)

ON WINDOW CLOSE:
    send "X0" (motor stop) to robot
    close socket
```

### 1.2 Click handling (modes)

```
ON CLICK(cell):
    if mode == "obstacle":  toggle cell free <-> user obstacle (never START/GOAL)
    if mode == "start":     set START  (only on free cell)
    if mode == "goal":      set GOAL   (only on free cell)
    clear path, visited, car icon; redraw

ON BUTTON "Clear":  wipe path + detected obstacles (grid value 2)
ON BUTTON "Reset":  wipe everything, START/GOAL back to corners
ON BUTTON "STOP":   abort_flag = true; send "X0"
ON BUTTON "◄/► STRAFE":  see 1.4b — single sideways demo step

ALL handlers above refuse to act while executing_lock is held ("[BUSY]" status),
so the grid/path/mode cannot change underneath a running motion worker.
```

### 1.3 Path finding (Dijkstra, 8-adjacency)

```
FIND PATH:
    if START or GOAL blocked → error dialog; stop
    path, commands ← DIJKSTRA(START, GOAL)
    if no path → "No route" dialog; stop
    status ← "N cells, X cm, M moves + T turns, final heading H°"

DIJKSTRA(start, goal):
    dist[start] = 0;  push (0, start) into priority queue
    while queue not empty:
        (d, cell) ← pop smallest
        if d > dist[cell]: continue          // stale entry
        if cell == goal: break
        for each of 8 neighbors (incl. diagonals):
            skip if out of bounds
            skip if target cell blocked (value 1 or 2)
            skip if diagonal would CUT A CORNER (either adjacent cardinal cell blocked)
            if d + cost < dist[neighbor]:    // cost = 1.0 cardinal, √2 diagonal
                dist/prev/command updated; push
    reconstruct cell list + raw command list (W/S/A/D/Q/E/Z/C)

EXPAND COMMANDS(raw, start_heading):          // turns + moves the robot actually executes
    heading ← start_heading
    for cmd in raw:
        if cmd is diagonal (Q/E/Z/C):
            emit shortest rotations to face heading 0°   // "R90","R90" or "L90" or none
            emit the diagonal cmd itself
            heading ← 0
        if cmd is cardinal (W/S/A/D):
            emit shortest rotations to face that direction (0/90/180/270)
            emit "W" (forward step)
            heading ← target
    return expanded list, final heading
```

### 1.4 Execution (background thread + UDP + animation)

```
THREADING MODEL: motion always runs in ONE background worker at a time.
The worker NEVER calls matplotlib/Tk — it posts ui_post("status"|"redraw")
into a queue, and a 50 ms main-thread timer (ui_process_events) drains it.
All buttons except STOP are locked while the worker holds executing_lock.

PUSH ">> SEND":
    if no path → info dialog; stop
    if worker already running (lock held) → "Busy" dialog; stop
    confirm dialog: "N steps to <ESP32_IP>? Place robot on START facing grid-UP."
    if declined → release lock; stop
    abort_flag.clear(); clear visited; drain stale UDP packets
    snapshot ← list(commands)
    start THREAD → EXECUTE_WORKER(snapshot)

EXECUTE_WORKER(raw_cmds):
    expanded ← EXPAND_COMMANDS(raw_cmds)          // assumes start heading = 0°
    fast_draw = true                               // skip cell labels for speed
    current_path ← path;  path_idx = 0;  cmd_idx = 0;  raw_idx = 0;  heading = 0
    mark car at start cell; redraw

    while cmd_idx < len(expanded):
        if abort_flag: break
        cmd ← expanded[cmd_idx]

        if cmd is TURN (R90 / L90):
            drain UDP; send "R90"/"L90" (fire-and-forget)
            update heading ±90°, rotate car icon; redraw
            wait up to 6 s for "TURN_DONE"  (also returns on OBSTACLE/ERROR/STOPPED)
            if reply contains OBSTACLE → goto OBSTACLE_HANDLER (cell = current cell)
            if reply contains TURN_DONE → sleep 0.2 s (settle); cmd_idx++
            else  →  aborted? "[STOP] Aborted" : "[X] Turn failed/timeout"
                     heading is uncertain → STOP execution

        if cmd is FORWARD "W":                    // diagonals identical, with DIAG_MS
            from_cell ← current_path[path_idx]
            path_idx++ (if possible);  to_cell ← current_path[path_idx]
            t_send ← now
            reply ← send "W4,350"  and wait up to 0.12 s for reply
            if reply contains OBSTACLE:            // PRE-MOVE block: robot never started
                result ← OBSTACLE
            else:
                deadline ← t_send + 0.35 s + 0.10 s gap
                result ← ANIMATED_WAIT(deadline, to_cell):
                    snap car icon to to_cell; mark visited; redraw
                    until deadline:
                        if abort → ABORT
                        if non-blocking UDP peek sees OBSTACLE → OBSTACLE
                        sleep ≤0.03 s
            if result == OBSTACLE:
                car ← back to from_cell; un-mark to_cell; path_idx--
                goto OBSTACLE_HANDLER (cell = from_cell)
            if result == ABORT: break
            cmd_idx++

        else: cmd_idx++                           // safety: never stall

    send "X0" (final stop)
    status ← GOAL REACHED / Done / Aborted
    fast_draw = false; redraw; release lock

OBSTACLE_HANDLER(current_cell, heading):
    front ← cell directly ahead (heading → Δrow/Δc)
    mark front cell as DETECTED obstacle (value 2)  — unless it's the GOAL (then warn only)
    drain UDP buffer
    new_path, new_raw ← DIJKSTRA(current_cell, GOAL)
    if none → status "No path around obstacle!"; END
    new_expanded ← EXPAND_COMMANDS(new_raw, start_heading = current_heading)
    reset path_idx = raw_idx = cmd_idx = 0
    status ← "Replanned — K new steps"
    continue main loop
```

### 1.4b Strafe demo buttons

```
PUSH "◄ STRAFE L" / "STRAFE R ►":
    if executing_lock held → "[BUSY]" status; stop        // cannot overlap a run
    base  ← car_pos (or START if no car yet);  heading ← car_heading (or 0)
    step  ← cell one lateral of heading: left = heading−90°, right = heading+90°
    if target out of bounds or blocked → status; stop
    acquire lock; abort_flag.clear(); drain UDP
    start THREAD → STRAFE_WORKER(sign, target, heading, base)

STRAFE_WORKER:
    fast_draw = true; snap car to base; ui_post status+redraw
    send "A4,STRAFE_MS" (left) or "D4,STRAFE_MS" (right) // fire-and-forget
    deadline ← t_send + STRAFE_MS + 0.10 s   // STRAFE_MS = 350 ms default
    result ← ANIMATED_WAIT(deadline, target, heading)     // same helper as moves
    OK      → ui_post "[OK] Strafed left/right to (r,c)"
    OBSTACLE/ABORT → revert car to base, un-mark cell, ui_post reason
    finally: fast_draw = false; release lock
```

### 1.5 Networking primitives

```
SEND(cmd, want_reply):
    send UDP packet
    if want_reply: recv up to 0.12 s → return string or None

WAIT_REPLY(keyword, timeout=6 s):           // 6 s > firmware turn timeout (5 s)
    loop until deadline: recv; return early on keyword / "OBSTACLE" / "ERROR"
    / "STOPPED"; check abort

PEEK_OBSTACLE():          // non-blocking, used during animated wait
    set timeout 0; recv one packet; true if "OBSTACLE"; restore timeout

DRAIN():                  // throw away stale packets (called before moves / on replan)
    set timeout 0; recv until empty; restore timeout
```

---

## 2. ESP32 side — `test2.ino`

### 2.1 Setup

```
SETUP:
    serial 115200
    configure 12 motor GPIOs as outputs
    STBY pins = -1 in code → not driven (tie HIGH on module)
    ultrasonic: TRIG=4 out, ECHO=2 in
    stop all motors
    init I2C (SDA=21, SCL=22) + MPU6050 (0x68)
        if missing → print error, halt forever (motors kept stopped)
    gyro range ±500 °/s, filter 21 Hz
    CONNECT WIFI (STA, no sleep, 20 s timeout) → open UDP port 8888
    CALIBRATE GYRO: 500 samples × 3 ms, robot still → bias
    print "ROBOT_READY"
```

### 2.2 Main loop

```
LOOP (forever):
    if WiFi not connected:
        stop motors; try reconnect (10 s); re-open UDP; return

    if isMoving and not turnActive and millis() >= movementEndTime:
        stop motors; print "MOVEMENT_COMPLETE"

    if turnActive:
        UPDATE_TURN()                     // advances gyro turn; replies async

    if isMoving:
        APPLY_HEADING_CORRECTION()

    every 50 ms:                          // ultrasonic, moving OR idle
        dist ← pulseIn(ECHO)  (30 ms timeout → 999 cm if no echo)
        if dist < 10 cm and isMoving and not turnActive and alert not yet sent
           and direction in {W, Q, E}:    // forward-facing only, never mid-turn
            stop motors
            send "OBSTACLE_DETECTED" to last remote address
            mark alert sent (one per move)

    if UDP packet arrived:
        PROCESS_COMMAND(payload, remote)

    delay 1 ms
```

### 2.3 Heading correction (during straight moves)

```
APPLY_HEADING_CORRECTION:                  // only for W/S/A/D
    dt ← time since last call
    gyroRate ← read Y-axis °/s − bias
    headingError += gyroRate × dt          // P-on-integral: drifted angle so far
    correction ← KP × headingError         // KP=15 straight, 10 strafe; clamp ±80 / ±60
    leftPWM  ← basePWM + correction
    rightPWM ← basePWM − correction        // both clamped to ≥210 (MIN_MOVE_PWM)
    drive wheels with differential
    (debug print every 100 ms if enabled)
```

### 2.4 Command processing (UDP)

```
PROCESS_COMMAND(raw, remote):
    save remote as reply target
    trim + UPPERCASE

    "PING"            → reply "PONG"
    "X0" / "X"        → stop motors; reply "STOPPED"
    "R90" / "L90"     → START_TURN(+72° / −72°)   // non-blocking; reject
                        // with "ERROR: BUSY" if a turn is already running;
                        // reply "TURN_DONE"/"ERROR" sent later by UPDATE_TURN
    "X0" during turn  → stop motors (clears turn); reply "STOPPED"

    "<DIR>,<SPEED>,<DUR>":                    e.g. "W4,350"
        DIR ∈ {W,S,A,D,Q,E,Z,C}; SPEED 1..5; DUR > 0 (clamped to 5000 ms)
        if turnActive → reply "ERROR: BUSY", do not move
        if DIR forward-facing (W/Q/E):        // PRE-MOVE obstacle check
            if dist < 10 cm → reply "OBSTACLE_DETECTED", do not move
        START_TIMED_MOVE(DIR, SPEED, DUR)
        reply "MOVE_STARTED"
    else → reply "ERROR: UNKNOWN_COMMAND"

START_TIMED_MOVE(dir, speed, dur):
    stop first
    pwm ← effectivePWM(dir, speed)           // base = {0,210,225,240,250,255}[speed]
                                             // +boost (straight +15), floor 210; A/D fixed 255
    drive pattern for dir (fwd/back/strafe/4 diagonals)
    isMoving = true;  movementEndTime = millis() + dur
    clear obstacle-alert latch; reset heading integrator
```

### 2.5 Gyro turn (non-blocking state machine)

```
START_TURN(target):                        // +72° = R90, −72° = L90
    if turnActive → reply "ERROR: BUSY"; return
    stop motors (clears any old turn); save remote address for the reply
    turnActive ← true; accumulated ← 0; sample timers
    drive at TURN_PWM (190); isMoving ← true

UPDATE_TURN():                             // called from loop() every pass
    if not turnActive: return
    accumulated += (gyroRate − bias) × dt   // true elapsed dt
    remaining ← target − accumulated
    if |remaining| ≤ 2.5°  → stop motors (clears turnActive)
                             → reply "TURN_DONE"
    if |remaining| ≤ 25°   → slow to TURN_SLOW_PWM (160)   // decelerate
    if elapsed ≥ 5 s       → stop motors → reply "ERROR: TURN_TIMEOUT"
    // X0 during a turn: handled by the normal command path (stop + "STOPPED")
    // ultrasonic alerts suppressed while turnActive — a mid-turn stop would
    // leave the robot at an angle the host cannot map to the grid
```

---

## 3. End-to-end sequence (one successful move with a hidden obstacle)

```
User: click cells → [Find Path] → [>> SEND] → confirm dialog
  │
  ├─ Python: Dijkstra → raw cmds → expand (turns+forward) → thread starts
  │
  ├─ for each step:
  │     TURN:  "R90" ──────────────► ESP32 turns 72° (gyro) ── "TURN_DONE" ──► Python
  │     MOVE:  "W4,350" ──────────► pre-check OK → motors on 350 ms ─ "MOVE_STARTED"
  │            Python animates car + polls UDP for OBSTACLE until deadline
  │            ESP32 loop: ultrasonic every 50 ms during the move
  │
  ├─ obstacle found mid-move:
  │     ESP32 stops → "OBSTACLE_DETECTED" ──► Python reverts car one cell,
  │         marks cell (r,c) as detected obstacle,
  │         re-runs Dijkstra from current cell, re-expands, continues
  │
  └─ last step done → Python sends "X0" → status "GOAL REACHED!"
```

---

## 4. PS4 Bluetooth remote — `ps4_remote/ps4_remote.ino`

Standalone sketch using the **Bluepad32** board package (`esp32_bluepad32`,
installed via Boards Manager — not a Library Manager library): the DualShock 4
pairs directly with the ESP32 over Bluetooth — no PC, no WiFi, no UDP.
Motor pins are copied unchanged from `test2.ino` (same wiring).

```
setup:
    init motor pins (same table as test2.ino), stopRobot()
    BP32.setup(onConnected, onDisconnected); BP32.enableVirtualDevice(false)
onConnected       → store ControllerPtr in first free slot
onDisconnected    → clear slot + stopRobot()   // motors cut on link loss
loop (~100 Hz):
    BP32.update()                              // runs the callbacks
    no pad connected / watchdog (no data for >1 s) / Circle held
        → stopRobot()
    sticks: left Y = forward/back, left X = strafe, right X = spin
    per-stick effort: deadzone 60 → proportional PWM [150..255]
    mecanum mix (same wheel-sign convention as test2.ino):
        fl = -f + s - t      fr = -f - s + t
        rl = -f - s - t      rr = -f + s + t
    normalise to ±255 (direction preserved); L1 held → cap at SLOW_CAP
    driveWheels(fl, fr, rl, rr)
```

Pairing: hold SHARE + PS on the controller until the light bar flashes;
if it was previously paired to a PC, call `BP32.forgetBluetoothKeys()`
once (see header comment in the sketch). To return to the WiFi grid app,
upload `test2.ino` again — each sketch replaces the other.
