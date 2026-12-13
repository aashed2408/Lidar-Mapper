// Node tests for the robot logic. Run with:  node tests/test.mjs
// Prints the results and writes them to results/test_results.md
import { writeFileSync, mkdirSync } from "node:fs";
import { makeExampleHouse, imageToGrid, worldToRgba, toCell, cellCenter } from "../js/world.js";
import { Explorer, planPath, pathLength } from "../js/explore.js";
import { isUnknown, isFree, isOccupied, updateMap } from "../js/mapping.js";
import { parseLine, LineSplitter, readingToBeam, beamEnd, newRoomMap, mapToRgba, ZOOM_RADII, usableReading, isTooClose, statusText } from "../js/sensor.js";
import { ScanStore } from "../js/scanstore.js";

const lines = [];      // the lines of the results file
let failures = 0;

function log(text = "") {
  console.log(text);
  lines.push(text);
}

// Print a check and remember if it failed.
function check(name, ok) {
  log(`- ${ok ? "PASS" : "FAIL"}: ${name}`);
  if (!ok) failures++;
}

// Run a full exploration of the example house.
function runExample(noise) {
  const world = makeExampleHouse();
  const ex = new Explorer(world, world.start, { noise, maxRange: 4.0, seed: 42 });
  while (!ex.done) ex.step();
  return ex;
}

const f1 = (v) => v.toFixed(1);

log("# Test results");
log();

// ---------- Test 1: full exploration, noise 2 cm ----------
log("## Test 1: Example house, noise 2 cm, seed 42");
log();
const t0 = Date.now();
const ex = runExample(0.02);
const secs = (Date.now() - t0) / 1000;
log("| Measure | Value |");
log("|---|---|");
log(`| Scans | ${ex.scans} |`);
log(`| Metres driven | ${f1(ex.driven)} |`);
log(`| Coverage | ${f1(ex.stats.coverage)}% |`);
log(`| Accuracy | ${f1(ex.stats.accuracy)}% |`);
log(`| Walls found | ${f1(ex.stats.wallsFound)}% |`);
log(`| Bumps | ${ex.bumps} |`);
log(`| Status | ${ex.status} |`);
log();
console.log(`(took ${secs.toFixed(1)} s)`);
check("coverage at least 95%", ex.stats.coverage >= 95);
check("accuracy at least 96%", ex.stats.accuracy >= 96);
check("0 bumps", ex.bumps === 0);
check("finished with 'Done: map complete'", ex.status === "Done: map complete");
log();

// ---------- Test 2: noise test ----------
log("## Test 2: Noise test (seed 42)");
log();
log("| Noise (cm) | Scans | Metres | Coverage | Accuracy | Walls found | Bumps |");
log("|---|---|---|---|---|---|---|");
for (const cm of [0, 2, 5, 10]) {
  const r = cm === 2 ? ex : runExample(cm / 100);
  log(`| ${cm} | ${r.scans} | ${f1(r.driven)} | ${f1(r.stats.coverage)}% | ` +
      `${f1(r.stats.accuracy)}% | ${f1(r.stats.wallsFound)}% | ${r.bumps} |`);
}
log();

// ---------- Test 3: A* on the final map from test 1 ----------
log("## Test 3: A* from (1.0, 3.0) to the Bedroom (9.0, 7.2)");
log();
{
  const world = ex.world;
  const start = { x: 1.0, y: 3.0 }, goal = { x: 9.0, y: 7.2 };
  const path = planPath(ex.map, toCell(world, start.x, start.y), toCell(world, goal.x, goal.y));
  check("a path was found", path !== null);
  if (path) {
    const length = pathLength(path, world.cell);
    const straight = Math.hypot(goal.x - start.x, goal.y - start.y);
    // Closest distance from any path cell to any real solid cell (centre to centre).
    let closest = Infinity;
    for (const p of path) {
      for (let i = 0; i < world.solid.length; i++) {
        if (!world.solid[i]) continue;
        const d = Math.hypot(p.r - Math.floor(i / world.nx), p.c - (i % world.nx));
        if (d < closest) closest = d;
      }
    }
    closest *= world.cell;
    const throughUnknown = path.some((p) => isUnknown(ex.map.data[p.r * world.nx + p.c]));
    log(`Path: ${length.toFixed(2)} m (straight line: ${straight.toFixed(2)} m). ` +
        `Closest to a real wall: ${(closest * 100).toFixed(0)} cm.`);
    log();
    check("path is 9.5-10.5 m", length >= 9.5 && length <= 10.5);
    check("path stays at least 18 cm from walls", closest >= 0.18 - 1e-9);
    check("path never goes through unknown cells", !throughUnknown);
    // Which doorways does it use? A doorway is crossed when the path passes a wall line.
    const pts = path.map((p) => cellCenter(world, p.r, p.c));
    const crossesWallLines = pts.every((p) => !world.solid[toCell(world, p.x, p.y).r * world.nx + toCell(world, p.x, p.y).c]);
    check("path never enters a solid cell", crossesWallLines);
  }
}
log();

// ---------- Test 4: imageToGrid ----------
log("## Test 4: imageToGrid");
log();
{
  // A made-up white image, 2000 x 1600 pixels, with a 1-pixel-wide dark vertical line.
  const w = 2000, h = 1600, lineX = 1001;
  const rgba = new Uint8ClampedArray(w * h * 4).fill(255);
  for (let y = 0; y < h; y++) {
    const i = (y * w + lineX) * 4;
    rgba[i] = rgba[i + 1] = rgba[i + 2] = 0;
  }
  // 50 m wide: 5 cm cells would be 1000 cells, so the cells must grow to fit 400.
  const g = imageToGrid(rgba, w, h, 50);
  log(`Image ${w} x ${h} px, 50 m wide -> grid ${g.nx} x ${g.ny} cells, cell size ${(g.cell * 100).toFixed(1)} cm`);
  log();
  check("long side is at most 400 cells", Math.max(g.nx, g.ny) <= 400);
  const lineCol = Math.floor(lineX / (w / g.nx));
  let lineSolid = true;
  for (let r = 0; r < g.ny; r++) if (!g.solid[r * g.nx + lineCol]) lineSolid = false;
  check("the 1-pixel line is still solid after shrinking", lineSolid);
  let border = true;
  for (let c = 0; c < g.nx; c++) if (!g.solid[c] || !g.solid[(g.ny - 1) * g.nx + c]) border = false;
  for (let r = 0; r < g.ny; r++) if (!g.solid[r * g.nx] || !g.solid[r * g.nx + g.nx - 1]) border = false;
  check("the 1-cell border is solid", border);
  check("open white areas stay open", !g.solid[Math.floor(g.ny / 2) * g.nx + 10]);
  // Transparent pixels count as white.
  const clear = new Uint8ClampedArray(20 * 20 * 4); // all zeros = black but fully transparent
  const gc = imageToGrid(clear, 20, 20, 1);
  check("transparent pixels count as white", !gc.solid[10 * gc.nx + 10]);
}
log();

// ---------- Test 5: download the example floor plan, then upload it again ----------
log("## Test 5: Example floor plan PNG -> imageToGrid matches the built-in example");
log();
{
  const house = makeExampleHouse();
  // The same pixels that "Download example floor plan" saves (4 pixels per cell).
  const png = worldToRgba(house, 4);
  const g = imageToGrid(png.rgba, png.width, png.height, 10);
  let different = 0;
  for (let i = 0; i < house.solid.length; i++) if (g.solid[i] !== house.solid[i]) different++;
  log(`Image ${png.width} x ${png.height} px -> grid ${g.nx} x ${g.ny} cells, ${different} cells different`);
  log();
  check("same grid size and cell size", g.nx === house.nx && g.ny === house.ny && Math.abs(g.cell - house.cell) < 1e-12);
  check("every cell matches", different === 0);
}
log();

// ---------- Test 6: real sensor lines -> map ----------
log("## Test 6: Real sensor: reading the ESP32's lines");
log();
{
  // parseLine: one line of text -> a reading, a sweep end, or a message.
  const a = parseLine("90,1234,1");
  check("'90,1234,1' is a valid reading", a.type === "reading" && a.angleDeg === 90 && a.distanceMm === 1234 && a.ok === true);
  const b = parseLine("178,0,0\r");
  check("'178,0,0' is a reading with ok = 0", b.type === "reading" && b.angleDeg === 178 && b.ok === false);
  check("'SWEEP_END' ends a sweep", parseLine("SWEEP_END").type === "sweepEnd");
  check("an empty line is ignored", parseLine("   ") === null);
  const w = parseLine("ERROR: VL53L1X sensor not found. Check the wiring: VIN->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22.");
  check("the wiring warning is a message", w.type === "message" && w.text.startsWith("ERROR"));
  check("broken lines are messages, not readings",
    ["90,12", "90,abc,1", "90,100,2", ",100,1", "1,2,3,4"].every((t) => parseLine(t).type === "message"));

  // LineSplitter: chunks that break in the middle of a line.
  const sp = new LineSplitter();
  const got = [...sp.push("0,50"), ...sp.push("0,1\r\n2,51"), ...sp.push("0,1\r\nSWEEP_"), ...sp.push("END\r\n")];
  check("chunks are joined back into whole lines", JSON.stringify(got) === JSON.stringify(["0,500,1", "2,510,1", "SWEEP_END"]));

  // readingToBeam: degrees and mm -> radians and metres, hit or miss.
  const close = (p, q) => Math.abs(p - q) < 1e-9;
  const ahead = readingToBeam({ angleDeg: 90, distanceMm: 1500, ok: true }, 90);
  check("90 degrees points the way the scanner faces", close(ahead.angleRad, Math.PI / 2) && close(ahead.distanceM, 1.5) && ahead.hit);
  const left = readingToBeam({ angleDeg: 180, distanceMm: 1000, ok: true }, 90);
  check("180 degrees is 90 degrees to the left", close(left.angleRad, Math.PI));
  const right = readingToBeam({ angleDeg: 180, distanceMm: 1000, ok: true }, 90, true);
  check("flipped: 180 degrees is 90 degrees to the right", close(right.angleRad, 0));
  const turned = readingToBeam({ angleDeg: 90, distanceMm: 1000, ok: true }, 270);
  check("turned 180: 90 degrees points down", close(turned.angleRad, 1.5 * Math.PI));
  const bad = readingToBeam({ angleDeg: 0, distanceMm: 1200, ok: false }, 90);
  check("ok = 0 is a miss out to 4 m", !bad.hit && bad.distanceM === 4);
  const far = readingToBeam({ angleDeg: 0, distanceMm: 4000, ok: true }, 90);
  check("4 m or more is a miss", !far.hit && far.distanceM === 4);

  // End to end: a fake sweep of a square room, sent as text lines like the ESP32 does.
  // The scanner is at (4, 4) facing up. Real walls are 1.5 m to the left, right and front.
  const map = newRoomMap();
  check("the round map's grid is 8 m x 8 m (160 x 160 cells, a 4 m circle inside)", map.nx === 160 && map.ny === 160 && map.cell === 0.05);
  const sx = 4, sy = 4, heading = 90, wall = 1.5;
  let text = "";
  for (let deg = 0; deg <= 180; deg += 2) {
    const t = ((heading + deg - 90) * Math.PI) / 180;
    const dx = Math.cos(t), dy = Math.sin(t);
    // Distance to the nearest of the three walls along this beam.
    const d = Math.min(dx > 1e-9 ? wall / dx : Infinity, dx < -1e-9 ? -wall / dx : Infinity, dy > 1e-9 ? wall / dy : Infinity);
    text += `${deg},${Math.round(d * 1000)},${d < 4 ? 1 : 0}\r\n`;
  }
  text += "SWEEP_END\r\n";
  const splitter = new LineSplitter();
  let readings = 0, sweeps = 0;
  for (let k = 0; k < text.length; k += 7) { // arrive in small chunks
    for (const line of splitter.push(text.slice(k, k + 7))) {
      const msg = parseLine(line);
      if (!msg) continue;
      if (msg.type === "sweepEnd") sweeps++;
      if (msg.type !== "reading") continue;
      const beam = readingToBeam(msg, heading);
      updateMap(map, sx, sy, [beam.angleRad], [beam.distanceM], [beam.hit]);
      readings++;
    }
  }
  check("91 readings and 1 sweep end were read", readings === 91 && sweeps === 1);
  const cellAt = (x, y) => map.data[Math.floor(y / map.cell) * map.nx + Math.floor(x / map.cell)];
  // Is any cell in the 3 x 3 block around (x, y) occupied? (Hits are a few cm apart.)
  const wallNear = (x, y) => [-1, 0, 1].some((i) => [-1, 0, 1].some((j) => isOccupied(cellAt(x + i * map.cell, y + j * map.cell))));
  check("the wall in front (y = 5.5 m) is occupied", wallNear(4, 5.5) && wallNear(3, 5.5) && wallNear(5, 5.5));
  check("the wall on the left (x = 2.5 m) is occupied", wallNear(2.5, 4) && wallNear(2.5, 4.5) && wallNear(2.5, 5));
  check("the wall on the right (x = 5.5 m) is occupied", wallNear(5.5, 4) && wallNear(5.5, 4.5) && wallNear(5.5, 5));
  check("the floor in front of the scanner is free", isFree(cellAt(4, 5)));
  check("behind the scanner is still unknown", isUnknown(cellAt(4, 3)));

  // mapToRgba: gray unknown, white free, black occupied.
  const png = mapToRgba(map, 2);
  const pixel = (x, y) => png.rgba[((png.height - 1 - Math.floor(y / map.cell * 2)) * png.width + Math.floor(x / map.cell * 2)) * 4];
  const round = mapToRgba(map, 2, true);
  const alphaAt = (x, y) => round.rgba[((round.height - 1 - Math.floor(y / map.cell * 2)) * round.width + Math.floor(x / map.cell * 2)) * 4 + 3];
  check("round PNG: inside the 4 m circle is solid, the corners are see-through",
    alphaAt(4, 4) === 255 && alphaAt(4, 7.9) === 255 && alphaAt(0.2, 0.2) === 0 && alphaAt(7.8, 7.8) === 0);
  check("PNG colours: white free, black wall, gray unknown",
    png.width === 320 && pixel(4, 5) === 255 && pixel(4, 5.51) === 0 && pixel(4, 3) === 128);
}
log();

// ---------- Test 7: the Start/Stop status lines ----------
log("## Test 7: Real sensor: READY and STATUS lines");
log();
{
  check("'READY' means the ESP32 just started", parseLine("READY\r").type === "ready");
  const sc = parseLine("STATUS,SCANNING");
  check("'STATUS,SCANNING' is a status: scanning", sc.type === "status" && sc.scanning === true);
  const st = parseLine("STATUS,STOPPED");
  check("'STATUS,STOPPED' is a status: stopped", st.type === "status" && st.scanning === false);
  check("lower case and spaces work too", parseLine("  status,scanning \r").scanning === true);
  check("STATUS lines are not readings", parseLine("STATUS,SCANNING").type !== "reading");
  check("other text is a message", parseLine("LiDAR scanner starting").type === "message" &&
    parseLine("VL53L1X sensor found").type === "message" && parseLine("STATUS").type === "message");

  // A whole start-up conversation, arriving in odd-sized chunks.
  const text = "LiDAR scanner starting\r\nVL53L1X sensor found\r\nREADY\r\nSTATUS,STOPPED\r\n" +
    "STATUS,SCANNING\r\n0,1500,1\r\n2,0,0\r\nSWEEP_END\r\nSTATUS,STOPPED\r\n";
  const sp = new LineSplitter();
  const types = [];
  for (let k = 0; k < text.length; k += 5) {
    for (const line of sp.push(text.slice(k, k + 5))) {
      const m = parseLine(line);
      if (m) types.push(m.type === "status" ? `status:${m.scanning ? "scanning" : "stopped"}` : m.type);
    }
  }
  check("a start-up conversation is read line by line without errors",
    types.join(" ") === "message message ready status:stopped status:scanning reading reading sweepEnd status:stopped");
}
log();

// Garbage from the ESP32 restarting when the port opens.
{
  const g = parseLine("\uFFFD\uFFFD\uFFFD\u0000\u00FF6,556,1,0");
  check("garbage symbols in front of a reading are thrown away (it is still a reading)",
    g.type === "reading" && g.angleDeg === 6 && g.distanceMm === 556 && g.ok === true && g.status === 0);
  check("garbage symbols in front of READY are thrown away", parseLine("\uFFFD\uFFFDREADY").type === "ready");
  check("a line of only garbage is ignored", parseLine("\uFFFD\uFFFD\u0000") === null);
}
log();

// ---------- Test 8: newest scan wins ----------
log("## Test 8: Real sensor: newest scan wins");
log();
{
  const HEADING = 90;
  // Is the cell where this stored reading's beam ends occupied?
  const endCell = (store, map, x, y, angleDeg, mm, turned = false, flipped = false) => {
    const beam = store.beamFor({ angleStep: angleDeg, distanceMm: mm, turned }, HEADING, flipped);
    const e = beamEnd(x, y, beam);
    return map.data[Math.floor(e.y / map.cell) * map.nx + Math.floor(e.x / map.cell)];
  };
  // A full sweep from 0 to 180 degrees, every reading at `mm`.
  const sweep = (store, pos, mm, turned = false, from = 0, to = 180) => {
    for (let a = from; a <= to; a += 2) store.add(pos, { angleDeg: a, distanceMm: mm, ok: true }, turned);
  };

  // 1. An empty room, then a box at 1 m between 80 and 100 degrees.
  const store = new ScanStore();
  const map = newRoomMap();
  const p = store.addPosition(4, 4);
  sweep(store, p, 3000);
  store.rebuild(map, HEADING, false);
  check("empty room: the wall at 3 m straight ahead is occupied", isOccupied(endCell(store, map, 4, 4, 90, 3000)));
  sweep(store, p, 1000, false, 80, 100);
  store.rebuild(map, HEADING, false);
  let boxOk = true, wallGone = true;
  for (let a = 80; a <= 100; a += 2) {
    if (!isOccupied(endCell(store, map, 4, 4, a, 1000))) boxOk = false;
    if (isOccupied(endCell(store, map, 4, 4, a, 3000))) wallGone = false;
  }
  check("box: the cells at 1 m from 80 to 100 degrees are occupied", boxOk);
  check("box: the old wall at 3 m behind the box is no longer occupied", wallGone);
  check("box: other directions still show the wall at 3 m",
    [0, 30, 60, 78, 102, 130, 180].every((a) => isOccupied(endCell(store, map, 4, 4, a, 3000))));
  check("box: 91 directions stored (new readings replaced old ones)", store.readings.size === 91);

  // 2. Newest wins, even for ok = 0 ("nothing within 4 m"): it replaces the old wall.
  const stored = store.add(p, { angleDeg: 30, distanceMm: 0, ok: false }, false);
  store.rebuild(map, HEADING, false);
  check("ok = 0: it replaces the stored reading for that direction", stored === true && store.readings.size === 91);
  check("ok = 0: the old wall at 3 m is gone", !isOccupied(endCell(store, map, 4, 4, 30, 3000)));

  // Angles are rounded to the nearest 2 degrees: 31 replaces 30 (31/2 = 15.5 rounds to 16 -> 32).
  store.add(p, { angleDeg: 29.4, distanceMm: 2000, ok: true }, false);
  check("angles are rounded to the nearest 2 degrees (29.4 replaces 30)", store.readings.size === 91 &&
    store.readings.get(`${p}|30|0`).distanceMm === 2000);

  // No obstacle within 4 m (ok = 0) in a new direction: white all the way to the edge.
  {
    const s = new ScanStore(), m = newRoomMap();
    const q = s.addPosition(4, 4);
    s.add(q, { angleDeg: 90, distanceMm: 0, ok: false }, false); // straight up: nothing seen
    s.rebuild(m, HEADING, false);
    const at = (y) => m.data[Math.floor(y / m.cell) * m.nx + 80];
    let white = true;
    for (let y = 4.05; y < 7.95; y += 0.05) if (!isFree(at(y))) white = false;
    check("no obstacle: white all the way to the edge of the 4 m circle, no wall", white && !isOccupied(at(7.98)));
    s.add(q, { angleDeg: 90, distanceMm: 2000, ok: true }, false); // now a box at 2 m
    s.rebuild(m, HEADING, false);
    check("no obstacle, then a box: the box replaces the white", isOccupied(at(6.01)) && !isFree(at(7)));
    s.add(q, { angleDeg: 90, distanceMm: 0, ok: false }, false);   // the box is taken away
    s.rebuild(m, HEADING, false);
    let whiteAgain = true;
    for (let y = 4.05; y < 7.95; y += 0.05) if (!isFree(at(y))) whiteAgain = false;
    check("box taken away (ok = 0): white all the way to the edge again", whiteAgain && !isOccupied(at(6.01)));
  }

  // An object taken away: the dent fills itself in on the next sweep.
  {
    const s = new ScanStore(), m = newRoomMap();
    const q = s.addPosition(4, 4);
    // Sweep 1: nothing within 4 m, except an object 1 m away between 80 and 100 degrees.
    for (let a = 0; a <= 180; a += 2) {
      const obj = a >= 80 && a <= 100;
      s.add(q, { angleDeg: a, distanceMm: obj ? 1000 : 0, ok: obj }, false);
    }
    s.rebuild(m, HEADING, false);
    const ahead = (d) => m.data[Math.floor((4 + d) / m.cell) * m.nx + 80];
    check("object: there is a dent (object at 1 m, gray behind it)", isOccupied(ahead(1.01)) && isUnknown(ahead(2)));
    // Sweep 2: the object is gone, so the sensor sees nothing within 4 m everywhere.
    for (let a = 0; a <= 180; a += 2) s.add(q, { angleDeg: a, distanceMm: 0, ok: false }, false);
    s.rebuild(m, HEADING, false);
    check("object taken away: the dent is white again after the next sweep",
      !isOccupied(ahead(1.01)) && isFree(ahead(1.01)) && isFree(ahead(2)) && isFree(ahead(3.9)));
    // Sweep 3: the object is put back. It shows again (the other way round).
    for (let a = 80; a <= 100; a += 2) s.add(q, { angleDeg: a, distanceMm: 1000, ok: true }, false);
    s.rebuild(m, HEADING, false);
    check("object put back: it shows again after the next sweep", isOccupied(ahead(1.01)) && !isFree(ahead(2)));
  }

  // Gaps between beams: open space is filled fully white, with no gray speckles.
  {
    const s = new ScanStore();
    const q = s.addPosition(4, 4);
    for (let a = 0; a <= 180; a += 2) s.add(q, { angleDeg: a, distanceMm: 0, ok: false }, false);
    // Count gray cells in the half circle in front of the scanner (3.9 m, away from the edges).
    const grayInFront = (m) => {
      let n = 0;
      for (let r = 0; r < m.ny; r++) for (let c = 0; c < m.nx; c++) {
        const dx = (c + 0.5) * m.cell - 4, dy = (r + 0.5) * m.cell - 4;
        if (dy > 0.1 && Math.hypot(dx, dy) < 3.9 && isUnknown(m.data[r * m.nx + c])) n++;
      }
      return n;
    };
    // Without the gap filling (only the real beams), to show how many speckles there were.
    const plain = newRoomMap();
    const beams = [...s.readings.values()].map((r) => s.beamFor(r, HEADING, false));
    updateMap(plain, 4, 4, beams.map((b) => b.angleRad), beams.map((b) => b.distanceM), beams.map((b) => b.hit));
    const filled = s.rebuild(newRoomMap(), HEADING, false);
    log(`Gaps: ${grayInFront(plain)} gray speckles in open space from the beams alone, ${grayInFront(filled)} after filling the gaps`);
    check("gaps: open space has gray speckles without filling", grayInFront(plain) > 0);
    check("gaps: open space is fully white after filling the gaps", grayInFront(filled) === 0);

    // An empty room with walls 3 m away: the gaps fill up to the wall, and the wall stays.
    const w = new ScanStore();
    const wq = w.addPosition(4, 4);
    for (let a = 0; a <= 180; a += 2) w.add(wq, { angleDeg: a, distanceMm: 3000, ok: true }, false);
    const wm = w.rebuild(newRoomMap(), HEADING, false);
    let grayInside = 0, freeBeyond = 0;
    for (let r = 0; r < wm.ny; r++) for (let c = 0; c < wm.nx; c++) {
      const dx = (c + 0.5) * wm.cell - 4, dy = (r + 0.5) * wm.cell - 4, d = Math.hypot(dx, dy);
      const v = wm.data[r * wm.nx + c];
      if (dy > 0.1 && d < 2.85 && isUnknown(v)) grayInside++;
      if (d > 3.05 && isFree(v)) freeBeyond++;
    }
    check("gaps: inside the 3 m walls is fully white", grayInside === 0);
    check("gaps: nothing beyond the walls is made white", freeBeyond === 0);
    check("gaps: the walls are still there",
      [0, 30, 60, 90, 120, 150, 180].every((a) => isOccupied(endCell(w, wm, 4, 4, a, 3000))));

    // Filling only paints gray cells: every cell the real beams made white or black is unchanged.
    const wb = [...w.readings.values()].map((r) => w.beamFor(r, HEADING, false));
    const wplain = newRoomMap();
    updateMap(wplain, 4, 4, wb.map((x) => x.angleRad), wb.map((x) => x.distanceM), wb.map((x) => x.hit));
    // (The gap filling on its own. The wall lines added after it are checked in Test 10.)
    const wgaps = { ...wplain, data: Float64Array.from(wplain.data) };
    w.fillGaps(wgaps, HEADING, false);
    let changed = 0, walls = 0;
    for (let i = 0; i < wplain.data.length; i++) {
      if (isOccupied(wplain.data[i])) walls++;
      if (!isUnknown(wplain.data[i]) && wplain.data[i] !== wgaps.data[i]) changed++;
    }
    check(`gaps: only gray cells are filled (all ${walls} wall cells and every white cell unchanged)`, walls > 0 && changed === 0);
  }

  // 3. Turn 180° on and off are kept separately.
  {
    const s = new ScanStore(), m = newRoomMap();
    const q = s.addPosition(4, 4);
    s.add(q, { angleDeg: 90, distanceMm: 2000, ok: true }, false); // ahead, 2 m
    s.add(q, { angleDeg: 90, distanceMm: 1000, ok: true }, true);  // turned around, 1 m
    s.rebuild(m, HEADING, false);
    check("Turn 180°: both readings are kept", s.readings.size === 2);
    check("Turn 180°: wall 2 m ahead (y = 6) AND 1 m behind (y = 3) are occupied",
      isOccupied(endCell(s, m, 4, 4, 90, 2000)) && isOccupied(endCell(s, m, 4, 4, 90, 1000, true)));
  }

  // 4. Two scanner positions are kept separately.
  {
    const s = new ScanStore(), m = newRoomMap();
    const a = s.addPosition(4, 4), b = s.addPosition(2, 2);
    s.add(a, { angleDeg: 90, distanceMm: 1000, ok: true }, false);
    s.add(b, { angleDeg: 90, distanceMm: 1000, ok: true }, false);
    s.add(b, { angleDeg: 90, distanceMm: 1500, ok: true }, false); // newer, from position b only
    s.rebuild(m, HEADING, false);
    check("two positions: one reading each is kept", s.readings.size === 2);
    check("two positions: position A's wall stays, position B's is replaced",
      isOccupied(endCell(s, m, 4, 4, 90, 1000)) && isOccupied(endCell(s, m, 2, 2, 90, 1500)) &&
      !isOccupied(endCell(s, m, 2, 2, 90, 1000)));
  }

  // 5. Clear map removes everything.
  store.clear();
  store.rebuild(map, HEADING, false);
  check("Clear map: no readings, no positions, the map is all unknown",
    store.readings.size === 0 && store.positions.length === 0 && map.data.every((v) => v === 0));

  // 6. Flip left/right mirrors the rebuilt map (the scanner is at the centre, x = 4 m).
  {
    const s = new ScanStore();
    const q = s.addPosition(4, 4);
    for (let a = 0; a <= 180; a += 2) {
      // A lopsided room, so the mirror is easy to see: near on one side, far on the other.
      s.add(q, { angleDeg: a, distanceMm: 1000 + a * 10, ok: true }, false);
    }
    const normal = s.rebuild(newRoomMap(), HEADING, false);
    const flippedMap = s.rebuild(newRoomMap(), HEADING, true);
    // Every wall point must land at its mirror image (x -> 8 - x, same y),
    // and be occupied on the flipped map.
    let mirrored = true, occupied = true;
    for (let a = 0; a <= 180; a += 2) {
      const mm = 1000 + a * 10;
      const e1 = beamEnd(4, 4, s.beamFor({ angleStep: a, distanceMm: mm, turned: false }, HEADING, false));
      const e2 = beamEnd(4, 4, s.beamFor({ angleStep: a, distanceMm: mm, turned: false }, HEADING, true));
      if (Math.abs(e2.x - (8 - e1.x)) > 1e-9 || Math.abs(e2.y - e1.y) > 1e-9) mirrored = false;
      if (!isOccupied(endCell(s, flippedMap, 4, 4, a, mm, false, true))) occupied = false;
    }
    check("Flip: every wall point moves to its mirror image (left <-> right)", mirrored);
    check("Flip: the mirrored wall points are occupied on the rebuilt map", occupied);
    // Servo 0 degrees (the near wall, 1 m) is on the right normally, and on the left when flipped.
    check("Flip: the near wall moves from the right (x = 5 m) to the left (x = 3 m)",
      isOccupied(endCell(s, normal, 4, 4, 0, 1000)) &&
      isOccupied(flippedMap.data[Math.floor(4 / 0.05) * 160 + Math.floor(3.01 / 0.05)]) &&
      !isOccupied(flippedMap.data[Math.floor(4 / 0.05) * 160 + Math.floor(5.0 / 0.05)]));
  }
}
log();

// ---------- Test 9: zoom ----------
log("## Test 9: Real sensor: zoom");
log();
{
  const HEADING = 90;
  // A small box: walls 0.5 m away from the scanner in the middle, all the way round
  // (both halves, using Turn 180°).
  const s = new ScanStore();
  const q = s.addPosition(4, 4);
  for (const turned of [false, true]) {
    for (let a = 0; a <= 180; a += 2) s.add(q, { angleDeg: a, distanceMm: 500, ok: true }, turned);
  }
  // The cell where the beam straight ahead (servo 90 degrees) ends, on a map zoomed to `radius`.
  const aheadCell = (map, radius) => {
    const o = { x: 4 - radius, y: 4 - radius };
    const e = beamEnd(4 - o.x, 4 - o.y, s.beamFor({ angleStep: 90, distanceMm: 500, turned: false }, HEADING, false));
    return map.data[Math.floor(e.y / map.cell) * map.nx + Math.floor(e.x / map.cell)];
  };
  // Count the gray cells inside the walls (closer than 0.45 m), and the black cells.
  const counts = (map, radius) => {
    let gray = 0, black = 0, inside = 0;
    for (let r = 0; r < map.ny; r++) for (let c = 0; c < map.nx; c++) {
      const d = Math.hypot((c + 0.5) * map.cell - radius, (r + 0.5) * map.cell - radius);
      const v = map.data[r * map.nx + c];
      if (isOccupied(v)) black++;
      if (d < 0.45) { inside++; if (isUnknown(v)) gray++; }
    }
    return { gray, black, inside };
  };

  check("zoom levels go from 4 m (zoomed out) to 0.5 m (zoomed in)",
    ZOOM_RADII[0] === 4 && ZOOM_RADII[ZOOM_RADII.length - 1] === 0.5);
  const full = newRoomMap(), zoomed = newRoomMap(1);
  check("not zoomed: 160 x 160 squares of 5 cm (same as before)", full.nx === 160 && full.ny === 160 && Math.abs(full.cell - 0.05) < 1e-12);
  check("zoomed to 1 m: still 160 x 160 squares, now 1.25 cm each (4 times more detail)",
    zoomed.nx === 160 && zoomed.ny === 160 && Math.abs(zoomed.cell - 0.0125) < 1e-12);

  s.rebuild(full, HEADING, false);
  s.rebuild(zoomed, HEADING, false, { x: 3, y: 3 });
  const cf = counts(full, 4), cz = counts(zoomed, 1);
  log(`  Walls 0.5 m away. Not zoomed: ${cf.black} black squares, ${cf.inside} squares inside. Zoomed to 1 m: ${cz.black} black squares, ${cz.inside} squares inside.`);
  check("the wall straight ahead is occupied, zoomed out and zoomed in", isOccupied(aheadCell(full, 4)) && isOccupied(aheadCell(zoomed, 1)));
  check("zoomed in, the same room is drawn with many more squares (more detail)", cz.inside > 10 * cf.inside && cz.black > cf.black);
  check("zoomed in, the inside of the room is fully white (no gray)", cz.gray === 0);

  // The zoomed map must line up with the full map: a wall at a spot on one is a wall at the same spot on the other.
  let lined = true;
  for (let a = 0; a <= 180; a += 2) {
    const e = beamEnd(4, 4, s.beamFor({ angleStep: a, distanceMm: 500, turned: false }, HEADING, false)); // full-map metres
    const vf = full.data[Math.floor(e.y / full.cell) * 160 + Math.floor(e.x / full.cell)];
    const vz = zoomed.data[Math.floor((e.y - 3) / zoomed.cell) * 160 + Math.floor((e.x - 3) / zoomed.cell)];
    if (!isOccupied(vf) || !isOccupied(vz)) lined = false;
  }
  check("every wall point is in the same place on the zoomed and not-zoomed maps", lined);

  // Zooming in and back out gives exactly the same map (nothing is lost).
  const again = s.rebuild(newRoomMap(), HEADING, false);
  check("zooming in and back out loses nothing (the map is identical)", again.data.every((v, i) => v === full.data[i]));

  // A wall farther away than the zoomed map: only the part inside the map is drawn, as white.
  const far = new ScanStore();
  const fq = far.addPosition(4, 4);
  for (let a = 0; a <= 180; a += 2) far.add(fq, { angleDeg: a, distanceMm: 3000, ok: true }, false);
  const fz = far.rebuild(newRoomMap(1), HEADING, false, { x: 3, y: 3 });
  let anyBlack = false;
  for (const v of fz.data) if (isOccupied(v)) anyBlack = true;
  const aheadZ = fz.data[Math.floor((4 + 0.9 - 3) / 0.0125) * 160 + Math.floor((4 - 3) / 0.0125)];
  check("zoomed to 1 m, a wall 3 m away is off the map, and the floor in front of it is white", !anyBlack && isFree(aheadZ));

  // The PNG download is round at every zoom.
  const png = mapToRgba(zoomed, 1, true);
  check("download when zoomed: the corners are see-through and the middle is not",
    png.rgba[3] === 0 && png.rgba[(80 * png.width + 80) * 4 + 3] === 255);
}
log();

// ---------- Test 10: wall dots joined into lines ----------
log("## Test 10: Real sensor: wall dots joined into lines");
log();
{
  const HEADING = 90;
  // A straight wall D metres in front of the scanner (y = 4 + D), seen from servo 30 to 150 degrees.
  // The distance along each beam to a straight wall is D / sin(angle).
  // Zoom 4 m: the wall is 2 m away. Zoom 1 m: 0.5 m away (so it fits on the map).
  const wallDist = (zoomRadius) => (zoomRadius >= 2 ? 2 : 0.5);
  const makeWall = (zoomRadius) => {
    const D = wallDist(zoomRadius);
    const s = new ScanStore();
    const q = s.addPosition(4, 4);
    for (let a = 30; a <= 150; a += 2) {
      s.add(q, { angleDeg: a, distanceMm: Math.round((D * 1000) / Math.sin((a * Math.PI) / 180)), ok: true }, false);
    }
    const map = newRoomMap(zoomRadius);
    s.rebuild(map, HEADING, false, { x: 4 - zoomRadius, y: 4 - zoomRadius });
    return { s, map };
  };
  // Walk along the middle of the wall (D metres either side of straight ahead) and count
  // the spots with no black square within one square of the wall line.
  const holesInWall = (map, zoomRadius) => {
    const o = 4 - zoomRadius, D = wallDist(zoomRadius);
    let holes = 0;
    for (let x = 4 - D / 2; x <= 4 + D / 2; x += map.cell / 2) {
      const c = Math.floor((x - o) / map.cell), r = Math.floor((4 + D - o) / map.cell);
      let found = false;
      for (let dr = -1; dr <= 1; dr++) if (isOccupied(map.data[(r + dr) * map.nx + c])) found = true;
      if (!found) holes++;
    }
    return holes;
  };
  // The same wall with only the beam dots (no joining), to compare.
  const dotsOnly = (zoomRadius) => {
    const { s } = makeWall(zoomRadius);
    const m = newRoomMap(zoomRadius);
    const o = 4 - zoomRadius;
    for (const r of s.readings.values()) {
      const b = s.beamFor(r, HEADING, false);
      updateMap(m, 4 - o, 4 - o, [b.angleRad], [b.distanceM], [b.hit]);
    }
    return m;
  };

  for (const zoom of [4, 1]) {
    const { map } = makeWall(zoom);
    const before = holesInWall(dotsOnly(zoom), zoom), after = holesInWall(map, zoom);
    log(`  Zoom ${zoom} m, wall ${wallDist(zoom)} m away: ${before} holes along the wall with dots only, ${after} after joining.`);
    check(`zoom ${zoom} m: the wall is a joined-up line with no holes`, before > 0 && after === 0);
  }
  {
    const { map } = makeWall(1);
    // The wall line (0.5 m away) must not spill into the room: nothing black closer than 0.47 m.
    let blackInRoom = 0;
    for (let r = 0; r < map.ny; r++) for (let c = 0; c < map.nx; c++) {
      const x = 3 + (c + 0.5) * map.cell, y = 3 + (r + 0.5) * map.cell;
      if (y > 4.02 && y < 4.47 && Math.abs(x - 4) < 0.5 && isOccupied(map.data[r * map.nx + c])) blackInRoom++;
    }
    check("the joined wall stays on the wall (nothing black in the room in front of it)", blackInRoom === 0);
  }

  // A big jump: a box at 1 m (servo 80-100 degrees) in front of a wall 3 m away.
  // The box and the wall must NOT be joined.
  {
    const s = new ScanStore();
    const q = s.addPosition(4, 4);
    for (let a = 0; a <= 180; a += 2) s.add(q, { angleDeg: a, distanceMm: a >= 80 && a <= 100 ? 1000 : 3000, ok: true }, false);
    const map = s.rebuild(newRoomMap(), HEADING, false);
    // Between the box (1 m) and the wall (3 m), along the 79 and 101 degree directions, there should be no black.
    let bridge = 0;
    for (const a of [79, 101]) {
      const rad = ((HEADING + a - 90) * Math.PI) / 180;
      for (let d = 1.15; d <= 2.85; d += 0.01) {
        const c = Math.floor((4 + d * Math.cos(rad)) / map.cell), r = Math.floor((4 + d * Math.sin(rad)) / map.cell);
        if (isOccupied(map.data[r * map.nx + c])) bridge++;
      }
    }
    check("big jump (box at 1 m, wall at 3 m): the box and the wall are not joined", bridge === 0);
    // The box itself and the wall itself are each joined up.
    let boxJoined = true;
    for (let x = 3.9; x <= 4.1; x += 0.01) {
      const c = Math.floor(x / map.cell);
      const near = [-1, 0, 1].some((dr) => isOccupied(map.data[(Math.floor(5 / map.cell) + dr) * map.nx + c]));
      if (!near) boxJoined = false;
    }
    check("big jump: the box's own front is still a joined-up line", boxJoined);
  }

  // Readings with nothing within 4 m (ok = 0) next to a wall dot are not joined to anything.
  {
    const s = new ScanStore();
    const q = s.addPosition(4, 4);
    for (let a = 0; a <= 180; a += 2) s.add(q, a === 90 ? { angleDeg: a, distanceMm: 2000, ok: true } : { angleDeg: a, distanceMm: 0, ok: false }, false);
    const map = s.rebuild(newRoomMap(), HEADING, false);
    let black = 0;
    for (const v of map.data) if (isOccupied(v)) black++;
    check("a single wall dot with open space either side stays a single dot", black === 1);
  }

  // Taking the wall away (newest scan wins) also removes its line.
  {
    const { s } = makeWall(4);
    for (let a = 30; a <= 150; a += 2) s.add(0, { angleDeg: a, distanceMm: 0, ok: false }, false);
    const map = s.rebuild(newRoomMap(), HEADING, false);
    check("wall taken away: its line is gone after the next sweep", map.data.every((v) => !isOccupied(v)));
  }
}
log();

// ---------- Test 11: an object too close to measure ----------
log("## Test 11: Real sensor: an object too close to measure");
log();
{
  const HEADING = 90;
  // The new 4-part lines, with the sensor's status code.
  const v = parseLine("90,1234,1,0");
  check("'90,1234,1,0' is a valid reading with status 0",
    v.type === "reading" && v.angleDeg === 90 && v.distanceMm === 1234 && v.ok === true && v.status === 0);
  const c = parseLine("90,15,0,13");
  check("'90,15,0,13' is a too-close reading (status 13)", c.type === "reading" && c.ok === false && c.status === 13 && isTooClose(c));
  check("status 3 (distance clipped) also counts as too close", isTooClose(parseLine("90,0,0,3")));
  const n = parseLine("90,0,0,2");
  check("'90,0,0,2' (nothing found) is not too close", n.type === "reading" && !isTooClose(n));
  check("old 3-part lines still work, with no status", parseLine("90,1234,1").status === undefined && !isTooClose(parseLine("90,0,0")));
  check("a bad status turns the line into a message",
    ["90,1,1,x", "90,1,1,256", "90,1,1,-1", "90,1,1,1.5", "90,1,1,"].every((t) => parseLine(t).type === "message"));
  check("status codes are explained in plain words",
    statusText(0) === "0: valid" && statusText(13) === "13: too close" && statusText(2) === "2: nothing found (signal fail)" &&
    statusText(9) === "9: failed" && statusText(undefined) === "-");
  check("a too-close reading becomes a hit 1 cm away (at least)",
    usableReading(c).ok === true && usableReading(c).distanceMm === 15 &&
    usableReading(parseLine("90,0,0,13")).distanceMm === 10 && usableReading(n) === n);

  // On the map: a box right in front of the scanner (servo 80-100 degrees, 1.5 cm away), open space elsewhere.
  const s = new ScanStore();
  const q = s.addPosition(4, 4);
  for (let a = 0; a <= 180; a += 2) {
    s.add(q, parseLine(a >= 80 && a <= 100 ? `${a},15,0,13` : `${a},0,0,2`), false);
  }
  const map = s.rebuild(newRoomMap(1), HEADING, false, { x: 3, y: 3 });
  // Straight ahead, from 10 cm to 90 cm: before this fix it was white (empty).
  let whiteAhead = 0, grayAhead = 0;
  for (let d = 0.1; d <= 0.9; d += 0.01) {
    const v2 = map.data[Math.floor((1 + d) / map.cell) * map.nx + Math.floor(1 / map.cell)];
    if (isFree(v2)) whiteAhead++;
    if (isUnknown(v2)) grayAhead++;
  }
  check("too close: the space behind the object is NOT white (it is gray: unknown)", whiteAhead === 0 && grayAhead > 0);
  const hitCell = map.data[Math.floor((1 + 0.015) / map.cell) * map.nx + Math.floor(1 / map.cell)];
  check("too close: the object itself is black, right in front of the scanner", isOccupied(hitCell));
  const side = map.data[Math.floor(1 / map.cell) * map.nx + Math.floor((1 + 0.5) / map.cell)];
  check("too close: the open space to the side is still white", isFree(side));
  // The same with the old rule (no status): the space ahead was white.
  const old = new ScanStore();
  const oq = old.addPosition(4, 4);
  for (let a = 0; a <= 180; a += 2) old.add(oq, parseLine(`${a},0,0`), false);
  const oldMap = old.rebuild(newRoomMap(1), HEADING, false, { x: 3, y: 3 });
  check("without the status code (old firmware), the same spot is white, as before",
    isFree(oldMap.data[Math.floor(1.5 / oldMap.cell) * oldMap.nx + Math.floor(1 / oldMap.cell)]));
  // Take the object away: the next sweep says "nothing found", and it is white again.
  for (let a = 80; a <= 100; a += 2) s.add(q, parseLine(`${a},0,0,2`), false);
  s.rebuild(map, HEADING, false, { x: 3, y: 3 });
  check("object taken away: white again after the next sweep",
    isFree(map.data[Math.floor(1.5 / map.cell) * map.nx + Math.floor(1 / map.cell)]));
}
log();

log(failures === 0 ? "All checks passed." : `${failures} check(s) failed.`);
mkdirSync(new URL("../results/", import.meta.url), { recursive: true });
writeFileSync(new URL("../results/test_results.md", import.meta.url), lines.join("\n") + "\n");
console.log("Saved results/test_results.md");
process.exitCode = failures === 0 ? 0 : 1;
