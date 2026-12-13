# LiDAR Mapper

A homemade laser scanner that maps a real room live in the web browser, built on top of a simulator where a robot explores and maps a house all on its own.

**Live site:** https://aashed2408.github.io/Lidar-Mapper/

The project recreates three classic ideas from robotics:

- **Occupancy grid maps** (Moravec & Elfes, 1985): split the floor into small squares and work out which ones are free and which are blocked.
- **Frontier-based exploration** (Yamauchi, 1997): keep driving to the edge of what you've already seen until nothing is left to explore.
- **A\* path planning** (Hart, Nilsson & Raphael, 1968): find the shortest safe route through the map.

It was built in two versions:

1. **Version 1, the simulation.** A pretend robot with a pretend laser explores a house on its own, builds a map, then plans paths through it. It was written first in Python, then rebuilt as a website where you can load any floor plan.
2. **The final version, the real scanner.** A real laser distance sensor on a servo, controlled by an ESP32, sends its readings to the website over USB. The website draws a live map of the real room, using the same mapping code as the simulation.

## Contents

- [The real scanner](#the-real-scanner)
- [Version 1: the simulation](#version-1-the-simulation)
- [Limitations](#limitations)
- [Running it yourself](#running-it-yourself)
- [Project files](#project-files)
- [Credits](#credits)

---

# The real scanner

A VL53L1X laser distance sensor sits on a small servo motor. The servo turns it from 0° to 180° and back, 2° at a time, taking one distance reading at each step. The ESP32 sends every reading to the laptop over USB. The website's **Real sensor** tab (the first tab) reads them and draws a live, radar-style map of the room.

## What it can do

- **Live radar view:** a green sweep line follows the sensor, and a green dot appears wherever the laser hits something.
- **A round map 4 m all around the scanner:** the sensor can see about 4 m, so the map is a circle with a 4 m radius (8 m across), centred on the page. If the sensor sees nothing within 4 m in a direction, the map is white all the way to the edge of the circle.
- **Start and Stop from the website:** when stopped, the scanner rests at 90°, pointing straight ahead.
- **Newest scan wins:** the map shows the room as it is *now*. Put a box in front of the scanner and the next sweep shows the box, and the old wall behind it disappears from the map. Take the box away and the next sweep clears it again.
- **No gray speckles:** the gaps between the beams are filled in, so open space shows as solid white.
- **Walls are joined-up lines:** neighbouring wall dots are connected, unless there's a big jump between them (like a box in front of a wall).
- **Mapping a bigger area:** turn the scanner around to see the other half of the room, or move it to new spots. Readings from every spot stay on the map.
- **Download the map** as a PNG picture.

## How it works

1. **The ESP32** moves the servo 2°, waits about 40 ms for it to stop shaking, and then takes one reading from the sensor.
2. **It sends one line of text per reading** over USB at 115200 baud: `angle_degrees,distance_mm,ok,status`. For example, `90,1234,1,0` means 1.234 m straight ahead, and the reading is good. `ok` is 0 if the sensor couldn't measure. `status` is the sensor's own code saying why: for example 2 usually means nothing was within range, and 3 or 13 mean something is too close to measure. After each sweep it sends `SWEEP_END`. (Older firmware leaves out `,status`, and the website still understands it.)
3. **The website** reads the lines with the Web Serial API. It turns degrees into radians and millimetres into metres, and works out each beam's direction from the way the scanner faces.
4. **The same `updateMap` function as the simulation** turns each reading into the map:
   - the squares the beam passed through become "more free";
   - the square it hit becomes "more occupied".
   - A reading is a hit if it is good (`ok` = 1) and under 4 m. Anything else marks free space out to 4 m.

## Parts

| Part | What it does |
|---|---|
| ESP32-WROOM-32 DevKit (30-pin, CP2102, USB-C) | The little computer: moves the servo, reads the sensor, talks to the laptop |
| Adafruit VL53L1X time-of-flight sensor | The laser: measures distance up to about 4 m |
| MG90S servo | Turns the sensor from 0° to 180° |
| USB-C **data** cable | Power, and the readings going to the laptop (charge-only cables don't work) |
| Jumper wires, breadboard | Connections |
| Tape or hot glue | Fixes the sensor to the servo arm |

## Wiring

| From | To (ESP32 pin) |
|---|---|
| VL53L1X VIN | 3V3 |
| VL53L1X GND | GND |
| VL53L1X SDA | GPIO21 |
| VL53L1X SCL | GPIO22 |
| Servo signal (orange) | GPIO18 |
| Servo power (red) | VIN (5 V from USB) |
| Servo ground (brown) | GND |

## The firmware

The Arduino code is [firmware/lidar_scanner/lidar_scanner.ino](firmware/lidar_scanner/lidar_scanner.ino). It uses the `Adafruit_VL53L1X` and `ESP32Servo` libraries.

**Sensor and servo settings:**
- The sensor uses **long distance mode** with a **50 ms timing budget**.
- The servo sweeps **0° → 180° → 0°** in **2° steps**, which is 91 readings per sweep.

**At power-on**, the servo moves to its **resting position** (90°, straight ahead), and the ESP32 prints `READY` and then `STATUS,STOPPED`. Then it waits. It never sweeps until it is told to.

**Commands** (one per line; upper or lower case both work):

| Command | What happens | Reply |
|---|---|---|
| `START` | Starts sweeping from 0°. It waits 300 ms at 0° before the first reading. | `STATUS,SCANNING` |
| `STOP` | Stops straight away and goes back to 90° | `STATUS,STOPPED` |
| `STATUS` | Nothing. It just reports what it is doing. | `STATUS,SCANNING` or `STATUS,STOPPED` |

The sweep never pauses the program for long, and the ESP32 checks for new commands between every step, so **Stop works within a fraction of a second**. If the sensor isn't found, the ESP32 prints a message every second telling you to check the wiring.

## Using it

1. **Upload the firmware.** Open the `.ino` file in the Arduino IDE. The guide at the top of the file explains how to:
   - add ESP32 support (board: **ESP32 Dev Module**);
   - install the two libraries;
   - choose the right port;
   - upload.
2. **Attach the servo arm** so that, at rest (90°), the sensor points straight ahead.
3. **Optional check in the Serial Monitor:**
   1. Set it to 115200 baud and the line ending to "Newline".
   2. Press the EN button on the ESP32. You should see `READY` and `STATUS,STOPPED`.
   3. Type `START` to see readings scroll past, and `STOP` to stop.
   4. **Close the Serial Monitor afterwards**, because only one program can use the USB port at a time.
4. **Open the website in Chrome or Edge on a computer.** Web Serial doesn't work in Firefox, Safari or on phones. The page opens on the **Real sensor** tab.
5. **The scanner starts in the middle of the map, facing up.** If your sensor points a different way, set the **Scanner faces** slider: it sets the way the sensor points when the servo is at 90° (0° = right on the map, 90° = up, 180° = left, 270° = down).
6. **Click Connect sensor** and pick the ESP32 (it may be called "CP2102" or "USB to UART"). The status shows **Stopped (resting)**.
7. **Click Start.** The status changes to **Scanning** and the radar view fills in. **Click Stop** to stop, and the servo goes back to 90°. If the scanner doesn't answer Start, the page tries once more, then asks you to unplug the USB, plug it back in and connect again.
8. **Click Disconnect** when you're done. The page sends Stop first, so the scanner always ends at rest. It also tries to send Stop if you close the page.

Other buttons:

- **Turn 180°:** turn the real scanner around, then click this to map the other half of the room. Click it again to switch it off.
- **Move scanner:** move the real scanner, click this, then click its new spot on the map.
- **Flip left/right:** if the map comes out mirrored (a wall on your left shows on the right), click this. The whole map is redrawn the right way round.
- **Clear map:** deletes everything and puts the scanner back in the middle, facing up.
- **Download map as PNG:** saves the round map as a picture (at the current zoom).
- **Zoom in + / Zoom out −:** for scanning small spaces. The map can reach 4, 3, 2, 1.5, 1 or 0.5 m from the middle. It always has 160 squares across, so zooming in makes the squares smaller and shows more detail: 5 cm squares at 4 m, 1.25 cm at 1 m, and about 0.6 cm at 0.5 m. The map stays centred on the middle (where the scanner starts), and anything farther away is off the map. Zooming never loses readings: zoom back out and everything is still there.

## Newest scan wins

At first, the map added up every reading ever taken, so old walls stayed even after something new was put in front of them. Now, for every direction, the page keeps only the **latest reading**. A "direction" means:
- the scanner's position,
- the servo angle (to the nearest 2°),
- and whether Turn 180° is on.

When a new reading arrives for the same direction, it replaces the old one. The page then clears the map and rebuilds it from the stored readings with `updateMap`, at most once per screen frame, so it stays fast.

A few details:
- **"Nothing there" counts too.** When the sensor sees nothing within 4 m, it sends `ok` = 0. That reading also replaces the old one, and that direction turns white to the edge of the circle. So when you take an object away, the dent it left fills in white on the next sweep, and when you put it back, it shows again on the next sweep. The catch: if the sensor glitches on a real wall (for example a dark or shiny one), that bit of wall shows white for one sweep, then comes back on the next good reading.
- **Readings from other scanner positions stay** until a newer reading from the same position and direction replaces them.
- **Changing the facing or Flip redraws everything.** Each reading's direction is worked out again on every rebuild, so changing the **Scanner faces** slider or **Flip left/right** redraws the whole map correctly.
- **The radar dots follow the same rule:** one dot per direction, the newest.

## Filling the gaps between beams

The beams are 2° apart and spread out with distance, so between two neighbouring beams there's a thin wedge that no beam passes through. Without help, those squares stay gray, and open space looks like a mix of white and gray dots.

After every rebuild, the page fills the wedge between each pair of neighbouring beams with white:
- **If either beam hit something:** up to one square short of the nearer of the two readings.
- **If both saw nothing within 4 m:** all the way to the edge of the circle.

It only fills squares that are still gray, so it never paints over a wall or anything the real beams found.

## Joining the wall dots into lines

Each beam only marks one square as a wall, so on their own the walls are dotted lines, which is easy to see when you zoom in. So the page joins the dots of neighbouring beams with a straight black line, as long as they belong to the same wall:
- **Both beams must have hit something.** A dot next to open space stays a dot.
- **The two dots must be close together.** Neighbouring beams spread apart with distance (about 3.5 cm apart at 1 m, 14 cm at 4 m). Two dots are joined if they are at most 3 times that apart, or 10 cm, whichever is bigger.
- **A bigger jump means two different things,** like a box in front of a wall, so they are not joined.

When two dots are joined, the floor in front of the line is filled white right up to it. The lines are worked out again from the stored readings on every rebuild, so when something is taken away, its line disappears on the next sweep too.

## Tips

- **Wall corners can be slightly cut or rounded.** The beams are 2° apart and spread out with distance (3 m away, neighbouring beams land about 10 cm apart), and a wall line is drawn straight from one dot to the next. A wall seen almost edge-on can have dots too far apart to be joined, so it may still look dotted.
- **Some surfaces give bad readings.** Glass, mirrors, shiny and very dark surfaces can confuse the sensor.
- **Objects closer than about 4 cm can't be measured.** That's the sensor's minimum range. When the sensor reports that something is too close (status 3 or 13), the map marks an object right in front of the scanner and leaves the space behind it gray (unknown), instead of painting it white. "Latest reading" shows "too close" and the sensor's code. This needs the current firmware uploaded to the ESP32.
- **If the ESP32 keeps restarting when the servo moves,** the USB port may not give enough power. Try another port or a powered USB hub.
- **If the website says "Scanner not responding",** open the Arduino Serial Monitor (115200 baud, New Line) and press the ESP32's EN button. If it prints `ERROR: VL53L1X sensor not found`, a sensor wire is loose: check VIN→3V3, GND→GND, SDA→GPIO21 and SCL→GPIO22. (Before the current firmware, a loose sensor wire made the ESP32 freeze silently after "LiDAR scanner starting".)
- **If no port shows up in the Arduino IDE,** try another USB cable (many only charge), or install the CP210x driver from silabs.com.

---

# Version 1: the simulation

Before the hardware, the project was a simulation: a small round robot (15 cm radius) with a spinning laser that explores a house **on its own**, builds a map, and then plans the shortest safe path across it. It was written first in **Python**, then rebuilt as the website's **Simulation** tab, where you can load any floor plan.

<img width="2545" height="1279" alt="Screenshot of the LiDAR Mapper website" src="https://github.com/user-attachments/assets/a64d6811-94ec-40ad-aae6-018d9c6748df" />

## How it works

- **LiDAR:** the robot shoots 180 laser beams all around it, one every 2°, and measures how far each one goes (up to 4 m) before it hits something.
- **Map:** the floor is split into 5 cm squares. Each beam makes the squares it passes through "more free" and the square it hits "more occupied". Gray means the robot doesn't know yet.
- **Frontiers:** the robot drives to the nearest edge between known free space and unknown space, scans again, and repeats until nothing is left to explore.
- **A\*:** once the map is done, the A* algorithm finds the shortest path, staying 18 cm away from walls and out of unknown areas.
- **Noise:** real sensors make small mistakes, so a random error (2 cm by default) is added to every distance. More noise makes the walls on the map thicker and fuzzier.

A few rules keep the robot out of trouble:
- **Safety zone:** the robot can't plan a path within 18 cm of a wall (its 15 cm radius plus a margin).
- **Escape rule:** within 30 cm of the robot, the safety zone is ignored, so it doesn't get trapped when it discovers a wall right next to itself.
- **Ignore rule:** once the robot reaches a frontier, a small area around that spot is ignored, so it doesn't chase unknown squares inside walls forever.
- **Bump check:** every step is checked against the real floor plan, and any collision is counted as a "bump".

## The example house

A 10 m × 8 m house (200 × 160 squares) with four rooms: Living room (where the robot starts, at (1.0, 3.0)), Kitchen, Office and Bedroom. It has doorways between the rooms, and a couch, a table and a bed.

## The website simulation

- **Floor plans:** use the built-in example house, or **upload your own** floor plan (PNG or JPG) and set its real width in metres. It works best with simple black-on-white plans. Door-swing arcs, text and furniture symbols become walls, so erase them and leave doorways as open gaps. **Download example floor plan** saves the example house as a picture, to show the format.
- **Click the real floor plan** to choose where the robot starts.
- **Sliders:** sensor noise (0–10 cm), LiDAR range (1–8 m) and speed (1–30 scans per second).
- **Live views:** the real floor plan with the robot, its trail and its laser beams, side by side with the robot's map as it fills in room by room.
- **Live stats and a chart:** scans, metres driven, coverage, accuracy, walls found and bumps, plus a chart of coverage against metres driven.
- **Path planning:** when exploring is done, click the robot's map to plan a path. The page draws the A* path and a dashed straight line, and shows both lengths.

## Results

From [results/test_results.md](results/test_results.md) (example house, random seed 42):

| Noise (cm) | Scans | Metres driven | Coverage | Accuracy | Walls found | Bumps |
|---|---|---|---|---|---|---|
| 0 | 87 | 41.8 | 100.0% | 100.0% | 99.5% | 0 |
| 2 | 87 | 41.7 | 100.0% | 99.3% | 98.7% | 0 |
| 5 | 88 | 42.2 | 100.0% | 98.6% | 92.9% | 0 |
| 10 | 118 | 52.4 | 100.0% | 97.1% | 60.9% | 9 |

- **Coverage:** the share of the floor the robot could reach that its map marks as free.
- **Accuracy:** of all the squares the map marks as free or blocked, the share that are right.
- **Walls found:** the share of the real wall edges the map marks as blocked.

A* from the Living room (1.0, 3.0) to the Bedroom (9.0, 7.2): **9.74 m**, against 9.04 m in a straight line. It is never closer than 21 cm to a wall.

## Findings

**1. The robot can map a whole house on its own.**
With a normal-quality sensor (about 2 cm of error), the robot explored all four rooms without any help. It saw 100% of the floor, 99.3% of its map was correct, and it never hit a wall. This took 87 scans and about 42 metres of driving.

**2. Most of the map comes quickly. The last corners take the longest.**
The first scan alone showed 17.5% of the floor (about a sixth). After 5 metres of driving, the robot had seen about 44%, and after about 15 metres, more than 90%. The rest of the drive was spent filling in small gaps, such as corners and the spaces behind furniture. The last 5% of the map took more than half of the driving.

**3. A worse sensor mostly hurts the walls, not the floor.**
Even at 10 cm of error, the robot still found 100% of the floor, and its map was still 97% correct. The walls are what suffered. With a perfect sensor, the map found 99.5% of the wall edges. At 10 cm of error, it found only about 61%, and the walls looked patchy and fuzzy. This happens because the map's squares are 5 cm wide. A 10 cm error is two squares, but the map only protects one square in front of each wall. So some readings "see through" the surface of a wall and wipe out parts of it.

**4. A worse sensor also makes the robot less safe.**
At 10 cm of error, the robot drove further (52 m instead of 42 m) and bumped into walls 9 times. With 0, 2 or 5 cm of error, it never bumped. The number of bumps depends a lot on luck: running the same test with different random numbers gave anywhere from 0 to 9 bumps. At 10 cm the robot is at risk, but it doesn't crash every time.

**5. The planned path is short and safe.**
To get from the living room to the bedroom, the planner found a 9.7 m path. That is only about 8% longer than a straight line (9.0 m), even though the robot has to go through doorways and keep 18 cm away from every wall. The path never came closer than 21 cm to a wall, and it never went through any area the robot hadn't seen.

**6. The website and the Python version agree.**
With a perfect sensor, both versions give exactly the same results. With a noisy sensor, the numbers are close but not identical, because the two programs use different random numbers. This gives confidence that both versions work correctly.

**7. Uploaded floor plans work, with a few things to watch out for.**
A plan downloaded from the site and uploaded again gives exactly the same map as the built-in house. Very large plans are split into bigger squares (for example 6 cm instead of 5 cm), so the map is a bit less detailed. If a picture has empty space outside the outer walls, the "walls found" score is lower. The robot can never see the outside face of those walls, but the score still counts them.

## The Python version

The very first version: the same simulator in Python, for the example house only. Instead of a live page, it makes pictures, GIFs and tables.

![Exploration](results/exploration.gif)

**One scan, radar style**

![Radar scan](results/radar_scan.gif)

![One scan map](results/one_scan_map.png)

**Exploration:** numbers in [exploration_stats.md](results/exploration_stats.md)

![Coverage](results/coverage.png)

**Noise test:** numbers in [noise_test.md](results/noise_test.md)

![Noise test](results/noise_test.png)

**Path planning**

![Path plan](results/path_plan.png)

### Python findings

**1. One scan only shows the room you are in.**
From its starting spot, a single scan mapped the living room's walls and the couch, plus a little of the kitchen through the open doorway. The rest of the house stayed unknown, because the laser cannot go through walls. This is why the robot has to move around to build a full map.

**2. The robot mapped the whole house without hitting anything.**
With 2 cm of sensor error, the robot saw 100% of the floor after 85 scans and 40.8 metres of driving. 99.3% of its map was correct, and it had 0 bumps. Coverage climbed fast at first (about 44% after 5 m and 96% after 20 m). The last few percent took the longest to fill in.

**3. More sensor error means fuzzier walls.**
In the noise test, the robot still saw 100% of the floor at every level, and accuracy only dropped from 100% to 97%. The walls changed the most. The share of wall edges found fell from 99.5% with a perfect sensor to about 60% at 10 cm of error. The noise test picture shows this clearly: the walls go from thin, sharp lines to thick, speckled ones.

**4. Luck plays a part.**
In the Python run, the robot never bumped into a wall, even at 10 cm of error. It also drove a little less at 5 cm than at 2 cm. When the same test was run with different random numbers, some runs at 10 cm did bump into walls. Small differences between runs are partly luck, so the overall trend matters more than any single number.

**5. The planned route is close to the shortest possible.**
The path from the living room to the bedroom was 9.7 m long, compared with 9.0 m in a straight line. It went through the doorways and stayed at least 21 cm from every wall.

---

# Limitations

- **The position is always known.** The simulated robot is told exactly where it is, and you click where the real scanner is. Real SLAM (Simultaneous Localization And Mapping) also has to work out the position from the sensors, which is the hardest part. This project does the mapping half.
- **2D only.** Real drones and self-driving cars map in 3D.
- **The real scanner sees half a circle at a time** (0° to 180°). You turn it around or move it by hand to see more, and it doesn't drive or explore on its own.
- **Real sensors have limits.** Glass, mirrors, shiny and very dark surfaces can give bad readings, and far walls look dotted because the beams spread out.
- **The simulated movement is perfect:** no wheel slip or drift.
- **The simulated sensor is simple:** Gaussian noise only, with no reflections, glass, sunlight or dark surfaces.
- **Nothing moves** in the simulated floor plans.
- **Uploaded plans are read pixel by pixel,** so door arcs, text and symbols become walls.
- **The real sensor mode needs Chrome or Edge on a computer,** because other browsers don't support Web Serial.

# Running it yourself

**The website:** open the [live site](https://aashed2408.github.io/Lidar-Mapper/). To run it from your own computer, use a local web server, because browsers block JavaScript modules opened straight from a file.

**The tests** (need Node). They check the simulation, floor plan uploads, the line reading for the real sensor, "newest scan wins", zoom, joining the wall dots, and objects too close to measure (103 checks), and write the results to [results/test_results.md](results/test_results.md):

```bash
node tests/test.mjs
```

**The Python version** (needs Python 3):

```bash
python3 -m venv .venv
```

```bash
.venv/bin/pip install -r requirements.txt
```

```bash
.venv/bin/python radar_demo.py
```

```bash
.venv/bin/python explore_demo.py
```

```bash
.venv/bin/python noise_test.py
```

```bash
.venv/bin/python path_test.py
```

All Python outputs are saved in `results/`.

# Project files

| File | What it is |
|---|---|
| `firmware/lidar_scanner/lidar_scanner.ino` | The ESP32 code for the real scanner |
| `index.html`, `style.css` | The website |
| `js/app.js` | Everything on the page: controls, drawing, animation and the USB connection |
| `js/sensor.js` | Reads the scanner's lines and turns readings into beams |
| `js/scanstore.js` | "Newest scan wins" for the real scanner |
| `js/mapping.js` | The map (`updateMap`), used by both the simulation and the real scanner |
| `js/lidar.js` | The simulated laser |
| `js/explore.js` | Frontier exploration, A* path planning and the measurements |
| `js/world.js` | The example house, and turning an uploaded picture into a floor plan |
| `js/rng.js` | Repeatable random numbers |
| `tests/test.mjs` | The tests |
| `world.py`, `lidar.py`, `mapping.py`, `explore.py` | The Python version |
| `radar_demo.py`, `explore_demo.py`, `noise_test.py`, `path_test.py` | The Python scripts that make the pictures in `results/` |
| `PROJECT_BRIEFING.md` | A detailed write-up of the whole project |

# Credits

- Moravec & Elfes (1985), occupancy grid maps
- Yamauchi (1997), frontier-based exploration
- Hart, Nilsson & Raphael (1968), the A* algorithm
- Adafruit (the `Adafruit_VL53L1X` library) and Kevin Harrington (the `ESP32Servo` library)
