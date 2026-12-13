# LiDAR Mapper: complete project briefing

*For writing an article and making a video about this project. Every number below was checked against the code, the test output or a fresh run of the code on 6 December 2026.*

---

## 0. Read this first (instructions for the writer)

- **Use only the facts in this briefing.** If something isn't here, it wasn't built or measured. Don't fill gaps with guesses.
- **The owner is a beginner** (high-school level). They built this with an AI coding assistant (Claude Code on the web) working in their GitHub repository. The owner chose what to build, wrote the specs, built and wired the real hardware, uploaded the firmware, tested it, and reviewed and merged every change. Describe it honestly as "built with an AI coding assistant". Don't claim the owner hand-typed every line, and don't claim the AI did everything on its own.
- **The project has three parts, built in this order:**
  1. A **Python simulator** (a robot exploring a pretend house).
  2. A **website** version of the simulator, which can also load any floor plan.
  3. A **real hardware scanner** (ESP32 + laser distance sensor on a servo) with a **"Real sensor" mode** on the website.
- **The robot that explores and plans paths exists only in the simulation.** The real hardware is a **stationary scanner on a servo**. It does not drive, explore, avoid obstacles or plan paths. A person places it, and can move it to new spots by hand.
- **This is not full SLAM.** In both the simulator and the real scanner, the position is always known: the code is told it, or the person clicks it. The project does the *mapping* half of SLAM, not the *localization* half.
- **The real scanner sweeps 180°, not 360°.** It sees half a circle at a time. "Turn 180°" lets you scan the other half by turning it around by hand.
- **Test numbers are from simulations, not from the real room.** There are no measured accuracy numbers for the real scanner.
- **Check which changes are live.** The round 4 m map and the new tab order (PR #6) are merged and live. PR #7 (removed objects clear on the next sweep, and no gray speckles between beams) is merged and live. Zoom (PR #8, with the buttons moved onto their own row in PR #9) is merged and live. Wall dots joined into lines (PR #10) is merged and live. Objects too close to measure (PR #11) is merged, but needs the new firmware uploaded to the ESP32. The latest fix (PR #12: the ESP32 no longer freezes when the sensor is disconnected) was **open, not yet merged**, when this was written. Section 7 explains all of these.

---

## 1. The project in one paragraph

**LiDAR Mapper** recreates three classic robotics ideas:
- **occupancy grid mapping** (Moravec & Elfes, 1985),
- **frontier-based exploration** (Yamauchi, 1997),
- **A\* path planning** (Hart, Nilsson & Raphael, 1968).

It started as a Python simulation of a small round robot with a spinning laser sensor. The robot explores a 4-room house on its own, builds a map, then plans the shortest safe path across it. That became a website where anyone can load *any* floor plan, click a start point, and watch the robot map it live. Finally, the owner built a real laser scanner from an ESP32 microcontroller, a VL53L1X laser distance sensor and a small servo motor. The website's "Real sensor" mode reads that scanner over USB and draws a live, radar-style map of a real room, using the same mapping code as the simulation.

- **GitHub repository:** https://github.com/aashed2408/Lidar-Mapper
- **Live website (GitHub Pages):** https://aashed2408.github.io/Lidar-Mapper/
- **Tagline on the website:** "Load any floor plan and watch a robot map it with a laser."

---

## 2. Timeline (from the GitHub history)

| Date | What happened | Pull request |
|---|---|---|
| 14 Nov 2026 | A website plan (`website-plan.md`) was uploaded through GitHub's web page, and the README image was replaced with a screenshot of the site | (direct commits) |
| 15 Nov 2026 | **Python simulator** built (Steps 1–5) | #1 "LiDAR mapping simulator: Steps 1–5" (merged) |
| 15 Nov 2026 | **Website version** built (Steps 1–5) | #2 "Website version: Steps 1–5" (merged) |
| 15 Nov 2026 | README "Findings" sections written | #3 (merged) |
| 20 Nov 2026 | **Real hardware**: ESP32 firmware + "Real sensor" mode + tests + README hardware section | #4 (merged) |
| 6 Dec 2026 | Real sensor improvements: visible cursor, scanner starts in the centre, **Start/Stop with a resting position**, **"newest scan wins"** | #5 (merged) |
| 6 Dec 2026 | **Round 4 m map**, "no obstacle = white to the edge", Real sensor becomes the first tab | #6 (merged) |
| 6 Dec 2026 | **Removed objects clear on the next sweep**, **gaps between beams filled** (no gray speckles), README rewritten for the finished project, this briefing added | #7 (merged) |
| 6 Dec 2026 | **Zoom in and out** on the real-sensor map, for more detail in small spaces | #8 (merged) |
| 6 Dec 2026 | Zoom buttons moved onto their own row, with the current zoom shown between them | #9 (merged) |
| 6 Dec 2026 | **Wall dots joined into lines** (unless there's a big jump between them) | #10 (merged) |
| 6 Dec 2026 | **Objects too close to measure** are no longer painted as empty space; the firmware now sends the sensor's status code | #11 (merged) |
| 13 Dec 2026 | The ESP32 **no longer freezes** at start-up when a sensor wire is loose; it prints the "sensor not found" error instead | #12 (**open, not yet merged**) |

The owner uploaded the firmware to their own ESP32 between #5 and #6 and confirmed it works.

---

## 3. The big ideas, in plain words

### LiDAR
A LiDAR measures distance with light. It sends out a laser pulse and times how long the light takes to bounce back. Spin it around and you get a ring of distances: a picture of the walls around you.
- **The simulated LiDAR** fires **180 beams, one every 2°, all the way round (360°)**.
- **The real sensor** (VL53L1X) measures one distance at a time, up to about **4 m**. A servo turns it **2° at a time from 0° to 180°**.

### Occupancy grid map
The floor is cut into small squares ("cells") of **5 cm × 5 cm**. Each cell stores a number called **log-odds**: how sure we are that the cell is blocked.
- **0 = unknown** (gray). Every cell starts at 0.
- **Every cell a beam passes through gets −0.4** (more likely free).
- **The cell where a beam hits something gets +0.85** (more likely occupied).
- **Values are kept between −5 and +5** ("clamped"), so the map can still change its mind later.
- **Reading the map:** below **−0.3** = free (white), above **+0.3** = occupied (black), in between = unknown (gray).
- **The "one cell short" rule:** for a hit, the free marking stops **one cell before** the hit point. A noisy reading that lands a little short then can't erase the wall cell.
- **A "miss"** (the beam reached max range without hitting anything) marks cells free all the way to max range, and marks nothing occupied.
- The main function is `updateMap(logodds, x, y, anglesRad, distancesM, hits)` (Python: `update_map`). It works with **any list of readings**. That's what let the same mapping logic be reused for the real sensor.

### Frontier exploration (Yamauchi, 1997)
A **frontier** is the border between known free space and unknown space. The robot keeps driving to the nearest frontier, scanning and updating the map, until no frontier is left. Then the map is complete.

### A\* path planning (Hart, Nilsson & Raphael, 1968)
A\* finds the shortest route on a grid. It explores the most promising cells first, guided by a guess of the remaining distance (here, the straight-line distance). Moves can go in 8 directions (including diagonals). Unknown cells and cells too close to walls count as blocked.

### Noise
Real sensors are never perfect. The simulator adds random **Gaussian (bell-curve) noise** to each distance that hits something. The default is **σ = 2 cm**. The noise test tries 0, 2, 5 and 10 cm.

---

## 4. Part 1: the Python simulator

**Files:**

| File | What it does |
|---|---|
| `world.py` | the house |
| `lidar.py` | the fake LiDAR |
| `mapping.py` | the map |
| `explore.py` | frontiers, A\* and the measurements |
| `radar_demo.py` | Step 1 |
| `explore_demo.py` | Step 2 |
| `noise_test.py` | Step 3 |
| `path_test.py` | Step 4 |

- **Dependencies:** only numpy, matplotlib and imageio (`requirements.txt`), run in a `.venv` virtual environment.
- **Random seed:** fixed at **42**, so results repeat.

### The house (the "real world")
- **Size:** 10 m wide × 8 m tall, 5 cm cells, so **200 × 160 cells**. The origin is at the bottom-left.
- **Solid rectangles**, given as (x0, y0)–(x1, y1) in metres:
  - **Outer walls**, 10 cm thick: (0,0)–(10,0.1), (0,7.9)–(10,8), (0,0)–(0.1,8), (9.9,0)–(10,8)
  - **Middle wall with 2 doorways:** (5,0)–(5.1,1.5), (5,2.5)–(5.1,5.5), (5,6.5)–(5.1,8). The doorways are y = 1.5–2.5 and y = 5.5–6.5.
  - **Left wall with 1 doorway:** (0,4)–(2,4.1), (3,4)–(5,4.1). The doorway is x = 2–3.
  - **Right wall with 1 doorway:** (5,3)–(7,3.1), (8,3)–(10,3.1). The doorway is x = 7–8.
  - **Furniture:** couch (1,1)–(2.2,1.8), table (2.5,5.5)–(3.5,7), bed (7.5,5)–(9,6)
- **Rooms:** Living room (bottom-left, where the robot starts), Kitchen (top-left), Office (bottom-right), Bedroom (top-right).
- **Solid cells:** 3,548 of the 32,000 cells are solid.

### The robot and the fake LiDAR
- **Robot:** a circle with a radius of **0.15 m** (15 cm). It starts at **(1.0, 3.0)** in the Living room and always knows its exact position.
- **Beams:** 180, one every 2°, all the way around. **Max range: 4.0 m**, chosen to match the real VL53L1X.
- **Ray casting:** each beam steps forward in **2.5 cm** steps until it enters a solid cell (a hit) or reaches 4 m (a miss).
- **Noise:** Gaussian, default σ = 2 cm, added to **hits only**. Distances are clipped to 0.01–4.0 m.

### Exploration rules (each "turn")
1. **Scan** and update the map.
2. **Safety zone:** grow the map's occupied cells outward by **0.18 m** (the robot's 0.15 m radius plus a 3 cm margin). The robot can't plan through the safety zone.
3. **Escape rule:** within **30 cm (6 cells)** of the robot, only the map's occupied cells block it, not the safety zone. Without this, the robot gets trapped when it discovers a wall right next to itself.
4. **Find the nearest frontier.** A frontier is a free cell, outside the safety zone, that touches an unknown cell (up, down, left or right). The search is a **breadth-first search in 8 directions** through free, safe cells.
5. **Move** up to **0.5 m** (10 cells) along that path, then scan again.
6. **Ignore rule:** if the robot reaches its frontier target, a **7 × 7-cell** area around that target is ignored from then on. Without this, the robot would chase unknown cells *inside* walls forever.
7. **Bump check:** before each cell of a move, check the *real* house. If that cell is solid, stop and count a **bump**.
8. **Stop** when no frontier can be reached ("Done: map complete"), or after **400 scans** ("Stopped: scan limit").

### Measurements
- **Coverage:** the percentage of *reachable floor* that the map marks as free. Reachable floor is a flood fill from the start through the real house, with walls grown by 0.18 m. That's **23,844 cells** in the example house.
- **Accuracy:** of all cells the map marks free or occupied, the percentage that match the real house.
- **Walls found:** of the real wall cells that touch open floor (**1,500 cells**), the percentage the map marks as occupied.
- **Also counted:** metres driven, number of scans and number of bumps.

### What each script makes (all in `results/`)
- **Step 1, `radar_demo.py`:** one 360° scan from the start.
  - `radar_scan.gif`: black background, green radar look, range rings every 1 m. A beam sweeps once around in **60 frames at 20 fps = 3 s**, and each hit appears as a dot when the beam passes it.
  - `one_scan_map.png`: two panels. Left: the real house with the 180 red beams and the robot. Right: the robot's map after one scan.
- **Step 2, `explore_demo.py`:** full exploration.
  - `exploration.gif`: left "Real house" (floor plan, robot, orange trail, faint red beams), right "Robot's map". **One frame per scan at 8 fps**, with the caption "Coverage: X%  Driven: Y m". About 2.4 MB, kept under 5 MB so it shows on GitHub.
  - `coverage.png`: coverage % vs metres driven.
  - `exploration_stats.md`: the final numbers.
- **Step 3, `noise_test.py`:** `noise_test.png` (the 4 final maps side by side, titled with noise, accuracy and walls found) and `noise_test.md`.
- **Step 4, `path_test.py`:** `path_plan.png`, the final map with:
  - the A\* path (blue),
  - a dashed red straight line from start to goal,
  - start (green dot) and goal (orange star),
  - room labels,
  - the title "A\* path: 9.7 m vs straight line: 9.0 m".

### Python results (noise 2 cm, seed 42)

| Scans | Metres driven | Coverage | Accuracy | Walls found | Bumps |
|---|---|---|---|---|---|
| 85 | 40.8 | 100.0% | 99.3% | 97.9% | 0 |

**Coverage over the drive** (Python, re-checked):

| After | First scan (0 m) | 5 m | 10 m | 15 m | 20 m | 30 m | End (40.8 m) |
|---|---|---|---|---|---|---|---|
| Coverage | 17.5% | 44.3% | 58.1% | 93.4% | 96.2% | 96.3% | 100% |

- It first passed 90% at 14.4 m and 95% at 17.3 m.
- **So the last ~5% of the map took more than half of the driving.**

**Python noise test (seed 42):**

| Noise | Scans | Metres | Coverage | Accuracy | Walls found | Bumps |
|---|---|---|---|---|---|---|
| 0 cm | 87 | 41.8 | 100.0% | 100.0% | 99.5% | 0 |
| 2 cm | 85 | 40.8 | 100.0% | 99.3% | 97.9% | 0 |
| 5 cm | 79 | 37.6 | 100.0% | 98.4% | 87.8% | 0 |
| 10 cm | 99 | 47.4 | 100.0% | 97.0% | 60.3% | 0 |

**Python A\*** from (1.0, 3.0) to the Bedroom (9.0, 7.2): **9.74 m**, vs **9.04 m** in a straight line. It never came closer than **21 cm** to a real wall. The Python exploration takes about 2 seconds to run.

---

## 5. Part 2: the website (simulation)

- **Technology:** plain HTML, CSS and JavaScript modules. No frameworks, no libraries, no build step and no server, so it runs on GitHub Pages as static files.
- **Logic vs page:** all robot logic is in modules with **no browser code**, so Node can test it. Only `js/app.js` touches the page.
- **Randomness:** seeded with **mulberry32 (seed 42)**, with **Box-Muller** turning even random numbers into Gaussian noise.

### Files

| File | What it does |
|---|---|
| `index.html`, `style.css` | the page and its look |
| `js/rng.js` | seeded random numbers (mulberry32, Box-Muller) |
| `js/world.js` | the built-in example house; `imageToGrid` (picture → grid); `worldToRgba` (grid → picture) |
| `js/lidar.js` | the fake LiDAR (steps in **half-cell** steps, 2.5 cm for 5 cm cells) |
| `js/mapping.js` | `updateMap` and the map rules (same numbers as Python) |
| `js/explore.js` | the `Explorer` class (`explorer.step()` = one turn), BFS frontier search, A\* (binary heap), and the measurements |
| `js/sensor.js` | real-sensor line reading (Part 3) |
| `js/scanstore.js` | "newest scan wins" (Part 3) |
| `js/app.js` | everything on the page: controls, drawing, animation, USB |
| `tests/test.mjs` | Node tests; writes `results/test_results.md` |

### What the page does (Simulation tab)
- **Floor plan:**
  - "Example house" (the same house as Python, default start (1.0, 3.0)), or "Upload your own" (PNG or JPG).
  - A "Real width (m)" box (default 10).
  - The tip: *"Works best with simple black-on-white plans. Door-swing arcs, text and furniture symbols become walls, so erase them and leave doorways as open gaps."*
  - The cell size is shown on the page.
- **Uploading:** `imageToGrid(rgba, imgWidth, imgHeight, realWidthMetres)`.
  - Dark pixels (brightness below 128) are walls. Transparent pixels count as white.
  - Cells are 5 cm, unless that makes the long side more than **400 cells**. Then the cells get bigger so it fits.
  - When shrinking, a cell is solid if **any** pixel inside it is dark, so thin lines don't disappear.
  - A **1-cell solid border** is added so the robot can't leave the picture.
- **Sliders:**
  - Sensor noise 0–10 cm (default 2).
  - LiDAR range 1–8 m (default 4).
  - Speed 1–30 scans per second (default 8). The animation does at most 5 turns per frame to stay smooth.
  - Changing noise or range restarts the run.
- **Buttons:** Start, Pause, Reset, and "Download example floor plan". The download saves the example house as a black-on-white PNG, 4 pixels per cell = **800 × 640 px**, named `example_floor_plan.png`.
- **Choosing the start:** click the real floor plan to set it. If the spot is a wall or too close to one, the page says *"That spot is a wall or too close to one. Pick an open spot."* and keeps the old start.
- **Two canvases side by side** (stacked on narrow screens):
  - "Real floor plan": the plan, room labels, the robot (blue circle), its orange trail, and faint red beams from the latest scan.
  - "Robot's map": gray / white / black, plus the robot and trail.
- **Live stats:** Scans, Metres driven, Coverage, Accuracy, Walls found, Bumps, Status.
- **Live chart:** "Coverage vs metres driven".
- **Path planning:** when exploring finishes, the page says *"Click the robot's map to plan a path"*. Clicking draws:
  - the A\* path (blue),
  - a dashed red straight line,
  - a green goal dot,
  - and the message *"Path: X m (straight line: Y m)"*.
  - If no path exists, it says so: *"No path to that spot: it is unknown, a wall, or too close to a wall."*
- **"How it works":** a section at the bottom with 5 bullets (LiDAR, Map, Frontiers, A\*, Noise).
- **Cursor:** a crosshair over the map canvases (see Part 3, change 1 for the story behind it).

### Website test results (`node tests/test.mjs`, seed 42)

**Test 1, the example house at 2 cm noise:**

| Scans | Metres | Coverage | Accuracy | Walls found | Bumps | Status |
|---|---|---|---|---|---|---|
| 87 | 41.7 | 100.0% | 99.3% | 98.7% | 0 | Done: map complete |

**Coverage over the drive** (website, re-checked):

| After | First scan | 5 m | 10 m | 15 m | 20 m | 30 m | End (41.7 m) |
|---|---|---|---|---|---|---|---|
| Coverage | 17.5% | 44.3% | 58.1% | 93.4% | 96.2% | 96.2% | 100% |

- It first passed 90% at 14.5 m and 95% at 17.4 m.
- The first scan alone shows **17.5%** of the floor (about a sixth).

**Test 2, the noise test:**

| Noise | Scans | Metres | Coverage | Accuracy | Walls found | Bumps |
|---|---|---|---|---|---|---|
| 0 cm | 87 | 41.8 | 100.0% | 100.0% | 99.5% | 0 |
| 2 cm | 87 | 41.7 | 100.0% | 99.3% | 98.7% | 0 |
| 5 cm | 88 | 42.2 | 100.0% | 98.6% | 92.9% | 0 |
| 10 cm | 118 | 52.4 | 100.0% | 97.1% | 60.9% | 9 |

**Test 3, A\*** from (1.0, 3.0) to (9.0, 7.2): **9.74 m** vs **9.04 m** straight line. It is never closer than **21 cm** to a wall, never goes through unknown cells, and never enters a solid cell.

**Test 4, `imageToGrid`:**
- A 2000 × 1600 px image said to be 50 m wide becomes a **400 × 320** grid with **12.5 cm** cells.
- A 1-pixel-wide line stays solid.
- The border is solid.
- Transparent pixels count as white.

**Test 5:** downloading the example floor plan (800 × 640 px) and reading it back gives a 200 × 160 grid with **0 cells different** from the built-in house.

**Overall:** the test file has **103 checks in 11 tests, all passing** (Tests 6–11 are the real-sensor tests in Part 3).

### Findings (from the README; keep their meaning)
1. **The robot can map a whole house on its own.** At 2 cm noise: 100% of the floor seen, 99.3% correct, 0 bumps, 87 scans, about 42 m driven.
2. **Most of the map comes quickly. The last corners take the longest.** The first scan shows 17.5%, about 44% after 5 m, more than 90% after about 15 m. The last ~5% took more than half of the driving.
3. **A worse sensor mostly hurts the walls, not the floor.**
   - At 10 cm noise: still 100% coverage and 97% accuracy, but walls found fell from 99.5% (perfect sensor) to about 61%.
   - Why: cells are 5 cm, so a 10 cm error is two cells, but the one-cell-short rule only protects one cell. Some readings "see through" the wall surface and wipe parts of it.
4. **A worse sensor also makes the robot less safe.**
   - At 10 cm noise the robot drove further (52 m vs 42 m) and bumped **9 times**. It had 0 bumps at 0, 2 and 5 cm.
   - The README says bumps depend a lot on luck: other random seeds gave anywhere from 0 to 9 bumps. The Python version had 0 bumps even at 10 cm.
5. **The planned path is short and safe:** 9.7 m vs 9.0 m straight, about 8% longer, never closer than 21 cm to a wall.
6. **The website and Python agree.**
   - At 0 cm noise both give identical results (87 scans, 41.8 m, 99.5% walls found).
   - With noise they differ slightly, because the two use different random number generators.
7. **Uploaded plans work.** Download-then-upload matches exactly. Big plans get bigger cells. Empty space outside the outer walls lowers "walls found", because the robot can never see the outside faces of those walls.

---

## 6. Part 3: the real hardware

### Parts
| Part | Job |
|---|---|
| **ESP32-WROOM-32 DevKit** (30-pin, CP2102 USB chip, USB-C) | The little computer: moves the servo, reads the sensor, talks to the laptop |
| **Adafruit VL53L1X** time-of-flight laser distance sensor | Measures distance, up to about 4 m |
| **MG90S** micro servo (metal gear) | Turns the sensor from 0° to 180° |
| USB-C **data** cable | Power, and the readings going to the laptop (charge-only cables don't work) |
| Jumper wires, breadboard, tape or hot glue | Connections; fixing the sensor to the servo arm |

### Wiring
| From | To (ESP32) |
|---|---|
| VL53L1X VIN | 3V3 |
| VL53L1X GND | GND |
| VL53L1X SDA | GPIO21 |
| VL53L1X SCL | GPIO22 |
| Servo signal (orange) | GPIO18 |
| Servo power (red) | VIN (5 V from USB) |
| Servo ground (brown) | GND |

The sensor talks over **I2C** at address **0x29**.

### The firmware (`firmware/lidar_scanner/lidar_scanner.ino`, current version)
- **Libraries:** `Adafruit_VL53L1X` (by Adafruit) and `ESP32Servo` (by Kevin Harrington). It's uploaded with the Arduino IDE, using the board **"ESP32 Dev Module"** from the "esp32 by Espressif Systems" boards package.
- **Sensor settings:**
  - **long distance mode** (mode 2, up to about 4 m),
  - **50 ms timing budget**,
  - inter-measurement period 50 ms,
  - continuous ranging.
  - In the Adafruit library the distance mode has to be set through the underlying ST function `VL53L1X_SetDistanceMode(2)`, and it must be set before the timing budget.
- **Servo:** 50 Hz, pulses of 500–2400 µs for 0–180°.
- **Resting position:** the servo at **90°**, pointing straight ahead.
- **Power-on sequence:**
  1. Prints `LiDAR scanner starting`.
  2. Moves the servo to 90°.
  3. Looks for the sensor. If it isn't found, it prints this every second, forever: `ERROR: VL53L1X sensor not found. Check the wiring: VIN->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22.` (Until PR #12, a sensor that didn't answer at all made it freeze silently instead: see section 7.)
  4. Prints `VL53L1X sensor found`, then `READY`, then `STATUS,STOPPED`.
  5. **Waits.** It doesn't sweep until it receives START.
- **Commands** (one per line at **115200 baud**; upper/lower case, spaces and `\r` are ignored):
  - `START`: start sweeping and reply `STATUS,SCANNING`. If it's already scanning, it just repeats the status.
  - `STOP`: stop right away, move the servo to 90° and reply `STATUS,STOPPED`.
  - `STATUS`: repeat the current status line.
  - Anything else is ignored.
- **Sweeping:**
  - It goes from 0° to 180° in **2° steps (91 readings)**, prints `SWEEP_END`, then goes from 180° back to 0° (91 readings) and prints `SWEEP_END`, over and over. The end angles are read twice, once at the end of one sweep and again at the start of the next.
  - After START it moves to 0° and waits **300 ms** (a big move) before the first reading.
  - After every 2° step it waits **about 40 ms** for the servo to stop shaking. Then it throws away any old reading and waits for a fresh one, giving up after **150 ms**.
- **Never blocks:** the sweep is written as a non-blocking "state machine". It checks the clock and returns instead of pausing, and **it checks for new commands between every step**, so STOP works within a fraction of a second.
- **Reading lines:**
  - One line per reading: `angle_degrees,distance_mm,ok`, for example `90,1234,1`. (PR #11 added a 4th part, the sensor's status code: see section 7.)
  - `ok` = 1 if valid, 0 if not. A bad reading prints a distance of 0, like `60,0,0`.
  - "Bad" means the sensor reported a range error (too far, too dark, a weak signal), or no reading arrived in time.
- **Speed:** in a timing simulation with a pretend 50 ms sensor, each step took about 91 ms, so **one 0→180° sweep takes roughly 8 seconds**. This is an estimate; it wasn't timed on the real board.
- **Guide comment:** the top of the file explains how to upload with the Arduino IDE and how to test the commands in the Serial Monitor (115200 baud, line ending "Newline").

**History of the firmware:**
- **First version (PR #4):** moved to 90°, waited 5 seconds so you could attach the servo arm, then swept forever on its own, with simple blocking waits.
- **PR #5:** replaced this with the Start/Stop version above.

**How it was checked:**
- No full ESP32 build was possible in the AI's cloud environment, because the Arduino download server was blocked there. Instead:
  - the sketch was syntax-checked against the real Adafruit library headers;
  - it was compiled and run on a normal computer with a pretend clock, sensor and servo, to test START, STOP and STATUS.
- **Real upload (owner):** it compiled and uploaded successfully (after the owner picked the board "ESP32 Dev Module" and the right USB port).
  - Sketch size: 314,567 bytes (23% of program storage).
  - Global variables: 23,944 bytes (7% of memory).
  - The board reported its chip as ESP32-D0WD-V3 (revision v3.1). The owner's ESP32 showed up as COM15 on Windows.
  - The owner confirmed the scanner works with the website.

### The serial "conversation" (example)
```
LiDAR scanner starting
VL53L1X sensor found
READY
STATUS,STOPPED
            <- laptop sends START
STATUS,SCANNING
0,1500,1
2,1497,1
...
180,2210,1
SWEEP_END
180,2208,1
178,2215,1
...
            <- laptop sends STOP
STATUS,STOPPED
```
(The distances here are made up, to show the format.)

### The website's "Real sensor" mode
- **Web Serial API:** the page talks to the ESP32 over USB. This only works in **Chrome or Edge on a computer**. Other browsers see: *"Your browser can't talk to USB devices. Please use Chrome or Edge on a computer (not a phone or tablet)."*, and the Connect button is greyed out.
- **The scanner starts in the centre**, facing straight up, with nothing to click first. "Clear map" puts it back in the centre, facing up.
- **Scanner panel:**
  - a "Scanner faces" slider (0–355°, steps of 5°, default 90°): the way the sensor points when the servo is at 90°. 0° = right on the map, 90° = up, 180° = left, 270° = down.
  - the scanner's position in metres,
  - "Turn 180°: on/off" and "Flip left/right: on/off".
- **"Latest reading" panel:**
  - Scanner status: **Not connected / Stopped (resting) / Scanning**. Scanning is shown in green, stopped in blue.
  - Angle, Distance ("no reading" if ok = 0), the number of Readings, and Sweeps.
- **Buttons:**
  - **Connect sensor** becomes **Disconnect** while connected.
  - **Start** and **Stop** only work while connected.
  - **Clear map**, **Move scanner**, **Turn 180°**, **Flip left/right**, **Download map as PNG**.
- **Connecting:**
  1. The browser shows a list of USB devices; you pick the ESP32 (it may be called "CP2102" or "USB to UART").
  2. The page opens it at 115200 baud and shows *"Connected. Click Start to begin scanning."*
  3. It sends `STATUS`. Opening the port usually **restarts the ESP32**, so that first STATUS is often lost. That's fine: the ESP32 then sends `READY`, which the page treats as "stopped".
  - If the port can't be opened (usually because the Arduino Serial Monitor still has it), the page says to close the Serial Monitor and try again.
- **Start:**
  - The page sends `START`. If no `STATUS,SCANNING` arrives within **2 seconds**, it sends START once more.
  - If there's still no answer 2 seconds later, it shows *"Scanner not responding. Unplug the USB, plug it back in, and connect again."*
- **Stop:** sends `STOP`.
- **Disconnect:** sends `STOP` first, then closes the port, so the scanner always ends at rest. When the page is closed or left, it also tries to send STOP.
- **Messages:** any other text from the ESP32 (like the wiring warning) appears on the page as *"ESP32 says: …"*.
- **Turning a reading into the map:**
  - Degrees become radians and millimetres become metres.
  - **Direction on the map = facing + (180° if Turn 180° is on) + (servo angle − 90°)**. The last part is flipped to (90° − servo angle) when Flip left/right is on. Servo angles go counterclockwise by default.
  - **A reading is a hit if ok = 1 and it's under 4 m.** Anything else is a "miss" that marks free space out to 4 m. (See section 7 for how ok = 0 is treated now.)
- **Radar look:**
  - a thin green half-circle shows what the sensor can see,
  - a green sweep line runs from the scanner to the latest reading,
  - green dots show the hits, with newer dots brighter,
  - the scanner is a blue dot with an arrow showing which way it faces.
- **Download map as PNG:** saves `lidar_room_map.png` at 4 pixels per cell (640 × 640 px): gray unknown, white free, black walls. (After PR #8 it saves the map at the current zoom.)
- **Code structure:**
  - **`js/sensor.js`** (no browser code):
    - `parseLine(line)` reads one line as a reading, `SWEEP_END`, `READY`, a STATUS line, a message, or an empty line (ignored).
    - `LineSplitter` joins the random-sized chunks USB delivers back into whole lines.
    - `readingToBeam` turns a reading into a beam; `mapToRgba` turns the map into a picture.
  - **`js/scanstore.js`**: "newest scan wins" (below).

### The four improvements in PR #5 (6 Dec 2026)
1. **The disappearing cursor.**
   - The mouse cursor vanished over the map. Nothing was hiding it: the CSS already asked for a crosshair.
   - The real cause: on Windows, the crosshair cursor is drawn by **inverting the colours under it**, and the map's "unknown" gray is exactly middle gray (128, 128, 128). Inverted, middle gray becomes 127, practically the same colour, so the cursor became invisible.
   - **Fix:** a custom-drawn crosshair (black lines with a white outline) that shows on any background, used on all map canvases. The normal arrow shows everywhere else.
2. **The scanner starts in the middle**, facing up, so you can start scanning without clicking. "Move scanner" still needs a click.
3. **Start and Stop with a resting position.** This was both a firmware change and a website change; the details are above.
4. **"Newest scan wins."**
   - **The problem:** the map used to add up every reading ever taken. Scan an empty room, put a box in front of the scanner and scan again, and the map showed the box *and* the old wall behind it.
   - **The fix:** every reading is stored under a key made of **scanner position + servo angle (rounded to the nearest 2°) + whether Turn 180° was on**. A new reading for the same key **replaces** the old one.
   - **Rebuilding:** the page wipes the log-odds grid and **rebuilds the whole map** from the stored readings with the same `updateMap`.
   - **Speed:** the rebuild happens **at most once per animation frame**, not once per reading.
   - **Facing and Flip:** each reading's direction is worked out again at every rebuild, using the current facing and Flip settings. So changing either one redraws the whole map correctly.
   - **Radar dots:** they follow the same rule, one dot per direction, the newest, for the current scanner position.
   - **Other positions:** readings from other scanner positions stay until a newer reading from that same position and direction replaces them.
   - **Clear map** deletes all stored readings.
   - **Failed readings:** at first, a reading with ok = 0 never replaced a good one, so a glitch couldn't erase a wall. PR #7 changed this (see section 7).
   - **Result (checked in a browser test with a pretend ESP32):** with a box at 1 m between 80° and 100°, the box appears and the 3 m wall behind it turns gray (unknown), while every other direction still shows the wall at 3 m.

---

## 7. The newest changes: PRs #6 to #10 (merged), and PR #11 (open when this was written)

### PR #6

1. **Round map with a 4 m radius.**
   - The Real sensor map is now a **circle with a 4 m radius** (8 m across), matching the sensor's 4 m reach, with the scanner starting at its centre.
   - It's drawn **centred on the page**, with a thin gray edge.
   - Underneath it's still a 160 × 160 grid of 5 cm cells. Only the circle is shown, and the downloaded PNG is round, with see-through corners.
   - The map title is "Robot's map (4 m all around the scanner)".
   - Before PR #6 it was a square 8 m × 8 m map titled "Robot's map (8 m x 8 m room)".
2. **No obstacle = white to the edge.**
   - When the sensor sees nothing within 4 m, it sends ok = 0. That direction now turns **white all the way to the edge of the circle**, with no wall.
   - Before, ok = 0 directions stayed gray.
   - In PR #6, to keep the earlier promise that a glitch can't erase a wall, **ok = 0 never replaced a valid reading already stored for that direction**. The owner chose this option.
   - The trade-off showed up in real use: when the owner took an object away with nothing behind it within 4 m, its "dent" stayed on the map. PR #7 fixes this (below).
3. **Tab order.** The page now opens on **Real sensor** (the first tab). **Simulation** is the second tab and is unchanged.

### PR #7 (two bugs the owner found while using the real scanner)
1. **A removed object's dent stayed on the map.**
   - **Cause:** with nothing behind the object within 4 m, the sensor sends ok = 0 for those angles, and ok = 0 wasn't allowed to replace the stored hit.
   - **Fix:** the newest reading always wins, including ok = 0. The dent turns white to the edge on the next sweep, and an object put back shows again on the next sweep.
   - **Trade-off:** if the sensor glitches on a real wall, that bit of wall shows white for one sweep, then comes back on the next good reading.
2. **Gray speckles between the beams in open space.**
   - **Cause:** the beams are 2° apart, so thin wedges between neighbouring beams were never crossed and stayed gray.
   - **Fix:** after each rebuild, the wedge between every two stored neighbouring beams (same position, same Turn 180° state) is filled as free:
     - up to one cell short of the nearer reading, if either beam hit something;
     - to the edge of the round map, if both saw nothing.
   - **Only cells that are still gray are filled**, so walls and everything the real beams marked are never changed.
   - In a test with nothing within 4 m, the beams alone left **3,257** gray speckles in the half circle in front of the scanner; after filling there were **0**.
   - A rebuild takes about 3 ms for one scanner position.

Both were tested in Node and in a headless browser with a pretend ESP32 copying the owner's screenshot.

### PR #8 (zoom, for scanning small spaces)
- Two new buttons: **Zoom out −** and **Zoom in +**. The round map can reach **4, 3, 2, 1.5, 1 or 0.5 m** from the middle (4 m is the normal, zoomed-out view).
- **Zooming in really adds detail, not just bigger pixels.** The map always has **160 × 160** squares, so a smaller map means smaller squares: 5 cm at 4 m, 3.75 cm at 3 m, 2.5 cm at 2 m, 1.875 cm at 1.5 m, 1.25 cm at 1 m, and 0.625 cm at 0.5 m.
- The page shows the size, for example "Each square is 1.25 cm. Anything farther than 1 m from the middle is off the map." The map title shows the radius too.
- The zoomed map stays **centred on the middle of the map** (where the scanner starts).
- **Nothing is lost.** The map is rebuilt from the stored readings ("newest scan wins") at the new square size, so zooming back out shows everything again. Readings farther away than the zoomed map make the floor in front of them white, up to the edge.
- The radar dots, sweep line, Move scanner clicks and the PNG download all follow the zoom.
- The limit on detail: the beams are still 2° apart, so even at 1 m, neighbouring beams land about 3.5 cm apart. Walls look like finer dotted lines, and the gap filling keeps the floor white. The VL53L1X's own error (around 1–2 cm) also matters at the smallest zoom levels.
- How it works in the code: positions are always stored in the full 8 m map's metres, and `rebuild` gets an `origin` (where the zoomed map's corner is) so everything lines up.

### PR #9 (zoom buttons on their own row)
- On a normal laptop screen the two zoom buttons had been split across two lines. Now they sit together on their own row: **[Zoom out −] Map: 4 m all around [Zoom in +]**.
- The text between them changes on every click. This matters because on an empty (all gray) map, zooming looks the same, and the owner first thought the buttons did nothing.

### PR #10 (wall dots joined into lines)
- **The problem:** zoomed in, the walls were only dots. Each beam marks just one square as a wall, and the beams are 2° apart.
- **The fix:** after each rebuild, the hit points of every two neighbouring beams (same position, same Turn 180° state) are joined with a straight black line, if they are the same wall:
  - both beams must have hit something;
  - the two dots must be close: at most **3 × the beam spacing** at that distance (the spacing is distance × 2°, about 3.5 cm at 1 m and 14 cm at 4 m), or **10 cm**, whichever is bigger.
- **Big jumps are not joined.** For example, a box at 1 m in front of a wall at 3 m stays separate from the wall. This was the owner's own requirement.
- When two dots are joined, the white fill goes right up to the line between them, so there are no gray specks just inside the walls.
- The lines are worked out again from the stored readings on every rebuild, so "newest scan wins" still works: take something away and its line is gone on the next sweep.
- In the code: `connectWalls` and `sameWall` in `js/scanstore.js`, with the two settings `WALL_JOIN_SPACINGS = 3` and `WALL_JOIN_MIN_M = 0.1`.
- A rebuild takes about 7 ms with 5 scanner positions (both halves) at the normal zoom, and about 28 ms at the 1 m zoom.

### PR #11 (objects too close to measure)
- **The problem:** with an object right in front of the sensor (about 1–2 cm), the map painted that direction white, as if it were empty.
- **Hardware part:** the VL53L1X can't measure closer than about 4 cm (its minimum range).
- **Software part (the cause of the white):** the Adafruit library's `distance()` returns −1 for *every* kind of failed reading, so the firmware sent ok = 0, and since PR #7 the website treats ok = 0 as "nothing within 4 m", which is white to the edge.
- **Firmware fix:** each line now has a 4th part, the sensor's **range status** code: `angle_degrees,distance_mm,ok,status` (for example `90,15,0,13`). The firmware reads the status and distance itself with `VL53L1X_GetRangeStatus` and `VL53L1X_GetDistance`, and always sends the measured distance. ok is still 1 only when the status is 0. A timeout or I2C error sends status 255.
- **Status codes** (from the library): 0 = valid, 1 = sigma fail, 2 = signal fail (usually nothing within range), **3 = too close, distance clipped**, 4 = out of bounds, 5 = hardware fail, 7 = wrap-around, **13 = minimum range fail**, 255 = no reading in time.
- **Website fix:** a reading with status **3 or 13** counts as an object right in front of the scanner, at its measured distance but at least 1 cm (`usableReading` in `js/sensor.js`). So it's a black mark at the scanner, with a **gray (unknown) shadow** behind it instead of white. Every other failed reading is still "nothing there" (white), so removed objects still clear on the next sweep.
- "Latest reading" has a new **Sensor code** row (for example "13: too close"), and Distance says "too close (under 4 cm)".
- Old firmware (3-part lines) still works, with the old behaviour.
- Checked: the firmware against the real library headers (syntax) and in the host simulation (it sends `90,15,0,13` for a pretend object 15 mm away, and `0,0,0,2` for open space), and the website in a headless browser with a pretend ESP32.
- It hasn't been tested on the real sensor yet, so the exact code the owner's sensor gives at 1–2 cm still has to be confirmed. The Sensor code row shows it.

### PR #12 (the ESP32 froze when the sensor didn't answer)
- **What the owner saw:** the website said "Scanner not responding". In the Arduino Serial Monitor, after pressing EN, the ESP32 printed its boot text and "LiDAR scanner starting", then nothing. Typing START did nothing.
- **Cause:** a sensor wire problem, so the sensor didn't answer on the I2C bus. The firmware expected the library's `begin()` to return false, so it could print "sensor not found". But the library's I2C write loops `while(status != 0)` forever when nothing answers, so `begin()` never returned, and `loop()` (which reads START) never ran.
- **Fix:** before `begin()`, the firmware sends a quick "hello" to address 0x29 (`Wire.beginTransmission` / `endTransmission`). If nothing answers, it prints the "sensor not found" error every second, instead of freezing.
- Checked: syntax against the real library headers, and the host simulation with the sensor connected (normal start) and disconnected (the error every second).

### Real-sensor tests (Tests 6–11, 87 of the 103 checks)
**Test 6:**
- line reading: valid readings, ok = 0 readings, `SWEEP_END`, empty lines, the wiring warning, and broken lines treated as messages;
- chunks joined into whole lines;
- the angle maths for facing, Turn 180° and Flip;
- ok = 0 and ≥ 4 m both count as misses;
- a pretend sweep of a 3 m-wide room turned into a map with walls in the right places;
- PNG colours, and the round PNG's see-through corners.

**Test 7:**
- `READY`, `STATUS,SCANNING` and `STATUS,STOPPED`;
- lower case and spaces;
- STATUS lines are never readings;
- a whole start-up conversation arriving in odd-sized chunks.

**Test 8 (newest scan wins):**
- box replaces wall;
- ok = 0 replaces an old wall in that direction;
- angles rounded to 2°;
- no obstacle → white to the edge;
- a box replaces the white, and taking it away (ok = 0) makes it white to the edge again;
- an object taken away: the dent is white again after the next sweep, and putting it back shows it again;
- gaps between beams: open space goes from 3,257 gray speckles to 0, inside 3 m walls is fully white, nothing beyond the walls turns white, and every wall cell is unchanged;
- Turn 180° on and off are kept separately;
- two scanner positions are kept separately;
- Clear map empties everything;
- Flip mirrors every wall point left ↔ right.

**Test 9 (zoom):**
- zoom levels from 4 m to 0.5 m; 160 × 160 squares at every zoom (5 cm normally, 1.25 cm at 1 m);
- a small room with walls 0.5 m away: zoomed to 1 m it has 181 black squares instead of 66, and 4,060 squares inside instead of 256, with no gray inside;
- every wall point is in the same place on the zoomed and normal maps;
- zooming in and back out gives an identical map;
- a wall 3 m away is off a 1 m map, and the floor in front of it is white;
- the zoomed PNG download is still round.

**Test 10 (wall dots joined into lines):**
- a straight wall (2 m away at the normal zoom, 0.5 m away at the 1 m zoom) has 26 holes with dots only, and 0 after joining;
- the joined wall stays on the wall (nothing black in the room in front of it);
- a box at 1 m in front of a wall at 3 m is not joined to the wall, but the box's own front is a joined-up line;
- a single wall dot with open space on both sides stays a single dot;
- taking a wall away (newest scan wins) also removes its line.

**Test 11 (objects too close to measure):**
- 4-part lines with a status code, and the old 3-part lines;
- bad status codes become messages;
- status 3 and 13 count as too close, and status 2 doesn't;
- the plain-words names of the codes;
- a too-close reading becomes a hit at least 1 cm away;
- on the map, the space behind a too-close object is gray, not white; the object is black; open space to the side stays white;
- with old firmware the same spot is white, as before;
- taking the object away makes it white again after the next sweep.

---

## 8. Problems solved along the way (good story material)

- **The robot trapped by a wall it just discovered.** The escape rule ignores the safety zone within 30 cm of the robot.
- **The robot chasing unknown cells inside walls forever.** The ignore rule skips a 7 × 7 area around a reached target.
- **Noise erasing walls.** Free marking stops one cell short of a hit. At 10 cm noise (two cells) this isn't enough, which is why "walls found" drops to about 61%.
- **Thin lines vanishing when shrinking uploaded plans.** A cell is solid if any of its pixels is dark.
- **The robot escaping an uploaded picture.** A 1-cell solid border.
- **Browsers block JavaScript modules opened straight from a file**, so the site must be served (GitHub Pages or a local web server).
- **USB delivers text in random-sized chunks**, so `LineSplitter` rebuilds whole lines.
- **Only one program can use the USB port.** Close the Arduino Serial Monitor before connecting the website.
- **Opening the USB port restarts the ESP32.** The page waits for `READY` instead of trusting the first STATUS reply.
- **STOP has to work instantly.** The firmware became non-blocking and checks for commands between every step.
- **The invisible cursor.** The Windows inverting crosshair over middle gray.
- **Old walls staying on the map.** "Newest scan wins".
- **"Failed reading" and "nothing there" look the same** (both ok = 0). At first ok = 0 could only fill white where no wall had been seen. Real use showed that a removed object then left a dent, so now the newest reading always wins.
- **Dotted walls.** The beams are 2° apart and spread out with distance: at 3 m, neighbouring beams land about 10 cm apart. So far walls showed as dotted black lines, until PR #10 joined neighbouring dots (but not across big jumps). Open space used to show gray speckles between the white beam lines, until PR #7 filled the gaps between neighbouring beams.

---

## 9. Numbers cheat sheet
- **Cells:** 5 cm. **Example house:** 10 × 8 m = 200 × 160 cells.
- **Robot:** radius 15 cm. **Safety margin:** 18 cm. **Escape zone:** 30 cm. **Move per turn:** up to 0.5 m. **Ignore area:** 7 × 7 cells. **Scan limit:** 400.
- **LiDAR:** 180 beams, every 2°, 4 m range. **Default noise:** 2 cm. **Seed:** 42.
- **Map rules:** −0.4 free, +0.85 occupied, clamp ±5, thresholds ±0.3.
- **Website exploration (2 cm):** 87 scans, 41.7 m, 100% coverage, 99.3% accuracy, 98.7% walls found, 0 bumps.
- **Python exploration (2 cm):** 85 scans, 40.8 m, 100% coverage, 99.3% accuracy, 97.9% walls found, 0 bumps.
- **A\*:** 9.74 m vs 9.04 m straight; at least 21 cm from walls.
- **Real scanner:**
  - 0–180°, 2° steps, 91 readings per sweep, about 8 s per sweep (estimate);
  - 40 ms settle per step, 300 ms before the first reading;
  - 115200 baud, 50 ms timing budget, long mode, about 4 m range.
- **Real map:** circle of 4 m radius (PR #6); before that, an 8 × 8 m square.
- **Tests:** 103 checks in 11 tests, all passing.

---

## 10. Limitations (state these honestly)
- **Position is always known.** Real SLAM also works out the robot's position from its sensors (localization), which is the hardest part. This project does the mapping half.
- **2D only.** Real drones and self-driving cars map in 3D.
- **Perfect movement in the simulation:** no wheel slip or drift.
- **Simple sensor model in the simulation:** Gaussian noise only, with no reflections, glass, sunlight or dark surfaces.
- **Nothing moves** in the simulated floor plans.
- **Uploaded plans are read pixel by pixel**, so door arcs, text and symbols become walls.
- **The real scanner:**
  - It sweeps 180°, not 360°, and doesn't move on its own.
  - Glass, mirrors, shiny and very dark surfaces can give bad readings.
  - Far walls look dotted because the beams spread out.
  - It needs Chrome or Edge on a computer.
  - If the ESP32 keeps restarting when the servo moves, the USB port may not give enough power (try another port or a powered USB hub).

---

## 11. Pictures and clips you can use
- **In the repo (`results/`):**
  - `radar_scan.gif` (radar sweep), `one_scan_map.png` (house + beams vs map after one scan),
  - `exploration.gif` (side-by-side live exploration), `coverage.png` (coverage vs distance),
  - `noise_test.png` (4 maps at 0/2/5/10 cm), `path_plan.png` (A\* path with labels).
- **The README** includes a screenshot of the website.
- **To film:**
  - the website exploring the example house live (the map filling in room by room) and clicking to plan a path;
  - uploading a hand-drawn black-on-white plan;
  - the real scanner sweeping next to the laptop while green radar dots appear on the screen;
  - the "box test": scan an empty area, put a box in front, and watch the wall behind it disappear from the map;
  - pressing Stop and the servo returning to straight ahead;
  - the Arduino Serial Monitor showing `READY`, `START`, the reading lines and `SWEEP_END`.

## 12. Credits
- Moravec & Elfes (1985): occupancy grid maps
- Yamauchi (1997): frontier-based exploration
- Hart, Nilsson & Raphael (1968): the A\* algorithm
- Libraries on the ESP32: Adafruit_VL53L1X (Adafruit), ESP32Servo (Kevin Harrington)
- Built by the project owner with Claude Code (an AI coding assistant) in the GitHub repository aashed2408/Lidar-Mapper
