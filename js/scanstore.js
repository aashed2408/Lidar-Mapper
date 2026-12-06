// "Newest scan wins": remember only the latest reading in each direction,
// and rebuild the map from those.
//
// Without this, the map adds up every reading ever taken. If you scan an empty
// room and then put a box in front of the scanner, the old wall behind the box
// would stay on the map. Here a new reading REPLACES the old one for the same
// direction, so the map shows only the box in that direction.
//
// A "direction" is: which scanner position + servo angle (to the nearest 2 degrees)
// + whether "Turn 180°" was on.
//
// The beams are 2 degrees apart, so between two neighbouring beams there is a thin
// wedge that no beam passes through. After the rebuild, those gray gaps are filled
// in as free (see fillGaps), so open space looks fully white.
// The wall dots of neighbouring beams are also joined into lines (see connectWalls),
// unless the two dots are too far apart to be the same wall.
//
// Zoom: positions are always stored in the full 8 m map's metres (the middle is (4, 4)).
// A zoomed-in map only covers part of that, so rebuild takes `origin`: the full-map
// point where the zoomed map's bottom-left corner is. Because the map is rebuilt from
// the stored readings, zooming in or out never loses anything.
// This file uses NO browser APIs, so Node can test it.

import { updateMap, isUnknown, isOccupied, FREE_ADD, OCC_ADD } from "./mapping.js";
import { readingToBeam, beamEnd, usableReading } from "./sensor.js";

export const ANGLE_STEP = 2; // the servo moves 2 degrees per reading

// Joining wall dots: two neighbouring dots are joined if they are at most
// WALL_JOIN_SPACINGS times the gap between the beams apart, or WALL_JOIN_MIN_M,
// whichever is bigger. (Neighbouring beams spread apart with distance: 2 degrees is
// about 3.5 cm at 1 m and 14 cm at 4 m, so a far wall needs a bigger allowance.)
// Anything farther apart is a "big jump": two different things, so they are not joined.
export const WALL_JOIN_SPACINGS = 3;
export const WALL_JOIN_MIN_M = 0.1;

export class ScanStore {
  constructor() {
    this.positions = [];         // every place the scanner has been: { id, x, y }
    this.readings = new Map();   // the latest valid reading for each direction
    this.count = 0;              // counts readings, so we know which are newest
  }

  // Remember a new scanner position (metres). Returns its id.
  addPosition(x, y) {
    const id = this.positions.length;
    this.positions.push({ id, x, y });
    return id;
  }

  // Add one reading taken from position `positionId`.
  //   reading: { angleDeg, distanceMm, ok } from parseLine
  //   turned: true if "Turn 180°" was on
  // Every reading is stored, and the newest one always wins.
  // A reading with ok = 0 usually means "nothing within 4 m", so it makes that
  // direction free (white) all the way to the edge, and replaces an old wall or
  // object there. That way, when you take an object away, the next sweep clears it.
  // But if the sensor says something is too close to measure (status 3 or 13), it is
  // stored as an object right in front of the scanner, not as empty space.
  add(positionId, raw, turned) {
    const reading = usableReading(raw);
    const angleStep = Math.round(reading.angleDeg / ANGLE_STEP) * ANGLE_STEP;
    const key = `${positionId}|${angleStep}|${turned ? 1 : 0}`;
    // Delete first, so the newest reading moves to the end of the list.
    this.readings.delete(key);
    this.readings.set(key, {
      positionId,
      angleStep,
      turned: Boolean(turned),
      distanceMm: reading.ok ? reading.distanceMm : 0,
      ok: Boolean(reading.ok),
      order: this.count++,
    });
    return true;
  }

  // "Clear map": forget every reading and every position.
  clear() {
    this.positions = [];
    this.readings.clear();
    this.count = 0;
  }

  // Turn one stored reading into a beam, using the CURRENT facing direction and flip.
  beamFor(stored, headingDeg, flipped) {
    const heading = headingDeg + (stored.turned ? 180 : 0);
    return readingToBeam({ angleDeg: stored.angleStep, distanceMm: stored.distanceMm, ok: stored.ok !== false },
      heading, flipped);
  }

  // Rebuild the map from scratch: reset it to unknown, then add every stored
  // reading with the normal updateMap. Readings under 4 m are hits; the rest
  // (and ok = 0 readings) mark free space up to 4 m (readingToBeam decides this).
  //   origin: where the map's bottom-left corner is, in full-map metres (see Zoom above).
  rebuild(map, headingDeg, flipped, origin = { x: 0, y: 0 }) {
    map.data.fill(0);
    // Group the readings by position, so each position is one updateMap call (faster).
    for (const pos of this.positions) {
      const angles = [], distances = [], hits = [];
      for (const r of this.readings.values()) {
        if (r.positionId !== pos.id) continue;
        const beam = this.beamFor(r, headingDeg, flipped);
        angles.push(beam.angleRad);
        distances.push(beam.distanceM);
        hits.push(beam.hit);
      }
      // The position measured from the map's own bottom-left corner.
      if (angles.length > 0) updateMap(map, pos.x - origin.x, pos.y - origin.y, angles, distances, hits);
    }
    this.fillGaps(map, headingDeg, flipped, origin);
    this.connectWalls(map, headingDeg, flipped, origin);
    return map;
  }

  // Every pair of stored readings 2 degrees apart, from the same position and the
  // same Turn 180° state: [first, second].
  neighbourPairs() {
    const groups = new Map();
    for (const r of this.readings.values()) {
      const key = `${r.positionId}|${r.turned ? 1 : 0}`;
      if (!groups.has(key)) groups.set(key, new Map());
      groups.get(key).set(r.angleStep, r);
    }
    const pairs = [];
    for (const byAngle of groups.values()) {
      for (const [step, r1] of byAngle) {
        const r2 = byAngle.get(step + ANGLE_STEP);
        if (r2) pairs.push([r1, r2]);
      }
    }
    return pairs;
  }

  // Are two neighbouring beams' hits the same wall? Both must be hits, and their
  // hit points e1, e2 close enough (see WALL_JOIN_SPACINGS above).
  sameWall(b1, b2, e1, e2) {
    if (!b1.hit || !b2.hit) return false;
    // How far apart neighbouring beams are at this distance (arc length = distance x angle).
    const spacing = Math.min(b1.distanceM, b2.distanceM) * (ANGLE_STEP * Math.PI / 180);
    const limit = Math.max(WALL_JOIN_MIN_M, WALL_JOIN_SPACINGS * spacing);
    return Math.hypot(e2.x - e1.x, e2.y - e1.y) <= limit;
  }

  // Join the wall dots of neighbouring beams into lines.
  // If both beams hit something and the two hit points are close enough (see
  // WALL_JOIN_SPACINGS above), every square on the straight line between them
  // becomes a wall. If they are far apart (a "big jump", like a box in front of a
  // wall), they are left as separate dots.
  connectWalls(map, headingDeg, flipped, origin = { x: 0, y: 0 }) {
    const { nx, ny, cell, data } = map;
    for (const [r1, r2] of this.neighbourPairs()) {
      const b1 = this.beamFor(r1, headingDeg, flipped);
      const b2 = this.beamFor(r2, headingDeg, flipped);
      const p = this.positions[r1.positionId];
      const pos = { x: p.x - origin.x, y: p.y - origin.y }; // measured from the map's corner
      const e1 = beamEnd(pos.x, pos.y, b1), e2 = beamEnd(pos.x, pos.y, b2);
      if (!this.sameWall(b1, b2, e1, e2)) continue; // not two dots of the same wall
      const gap = Math.hypot(e2.x - e1.x, e2.y - e1.y);
      // Walk along the line in quarter-square steps and make each square a wall.
      const steps = Math.max(1, Math.ceil(gap / (cell / 4)));
      for (let k = 0; k <= steps; k++) {
        const t = k / steps;
        const c = Math.floor((e1.x + (e2.x - e1.x) * t) / cell);
        const r = Math.floor((e1.y + (e2.y - e1.y) * t) / cell);
        if (c < 0 || c >= nx || r < 0 || r >= ny) continue;
        const i = r * nx + c;
        if (!isOccupied(data[i])) data[i] = OCC_ADD; // a wall
      }
    }
  }

  // Fill the gray gaps between neighbouring beams.
  // For every two stored beams 2 degrees apart (same position, same Turn 180° state),
  // the wedge between them is free up to one cell short of the NEARER of the two
  // readings, or, if both hit the same wall, right up to the wall line between them. Only cells that are still unknown (gray) are filled, so walls and
  // anything the real beams marked are never changed.
  fillGaps(map, headingDeg, flipped, origin = { x: 0, y: 0 }) {
    const { nx, ny, cell, data } = map;
    for (const [r1, r2] of this.neighbourPairs()) {
      const p = this.positions[r1.positionId];
      const pos = { x: p.x - origin.x, y: p.y - origin.y }; // measured from the map's corner
      const b1 = this.beamFor(r1, headingDeg, flipped);
      const b2 = this.beamFor(r2, headingDeg, flipped);
      const e1 = beamEnd(pos.x, pos.y, b1), e2 = beamEnd(pos.x, pos.y, b2);
      // If both dots are the same wall, fill right up to the wall line between them
      // (connectWalls then draws that line, so the wall itself stays black).
      const wall = this.sameWall(b1, b2, e1, e2);
      // Otherwise: if either beam hit something, stop one cell short of the nearer hit
      // (like updateMap), so a wall is never painted white. If both saw nothing within 4 m,
      // fill right to the edge of the round map (plus one cell, so the cells the edge cuts
      // through are white too).
      const reach = wall ? Math.max(b1.distanceM, b2.distanceM)
        : b1.hit || b2.hit ? Math.min(b1.distanceM, b2.distanceM) - cell
        : Math.min(b1.distanceM, b2.distanceM) + cell;
      // Which side of the wall line the scanner is on (only used when `wall` is true).
      const side = (x, y) => (e2.x - e1.x) * (y - e1.y) - (e2.y - e1.y) * (x - e1.x);
      const scannerSide = Math.sign(side(pos.x, pos.y));
      if (reach <= 0) continue;
      // The two edge directions of the wedge, in counterclockwise order.
      let u = [Math.cos(b1.angleRad), Math.sin(b1.angleRad)];
      let v = [Math.cos(b2.angleRad), Math.sin(b2.angleRad)];
      if (u[0] * v[1] - u[1] * v[0] < 0) [u, v] = [v, u];
      // Only look at the cells in the box around the wedge.
      const xs = [pos.x, pos.x + u[0] * reach, pos.x + v[0] * reach];
      const ys = [pos.y, pos.y + u[1] * reach, pos.y + v[1] * reach];
      const c0 = Math.max(0, Math.floor(Math.min(...xs) / cell)), c1 = Math.min(nx - 1, Math.floor(Math.max(...xs) / cell));
      const r0 = Math.max(0, Math.floor(Math.min(...ys) / cell)), rr1 = Math.min(ny - 1, Math.floor(Math.max(...ys) / cell));
      for (let r = r0; r <= rr1; r++) {
        for (let c = c0; c <= c1; c++) {
          const i = r * nx + c;
          if (!isUnknown(data[i])) continue;
          // Is the centre of this cell inside the wedge, and closer than `reach`?
          const dx = (c + 0.5) * cell - pos.x, dy = (r + 0.5) * cell - pos.y;
          if (dx * dx + dy * dy > reach * reach) continue;
          if (u[0] * dy - u[1] * dx < 0) continue; // on the wrong side of the first edge
          if (dx * v[1] - dy * v[0] < 0) continue; // on the wrong side of the second edge
          // Same wall: only the scanner's side of the wall line.
          if (wall && Math.sign(side(pos.x + dx, pos.y + dy)) !== scannerSide) continue;
          data[i] = FREE_ADD; // free
        }
      }
    }
  }

  // Where the stored hits from one position landed, oldest first, for the radar dots.
  // Each is { x, y, order }.
  hitPoints(positionId, headingDeg, flipped) {
    const pos = this.positions[positionId];
    const points = [];
    if (!pos) return points;
    for (const r of this.readings.values()) {
      if (r.positionId !== positionId) continue;
      const beam = this.beamFor(r, headingDeg, flipped);
      if (beam.hit) points.push({ ...beamEnd(pos.x, pos.y, beam), order: r.order });
    }
    return points.sort((a, b) => a.order - b.order);
  }
}
