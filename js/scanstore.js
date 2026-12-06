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
//
// Zoom: positions are always stored in the full 8 m map's metres (the middle is (4, 4)).
// A zoomed-in map only covers part of that, so rebuild takes `origin`: the full-map
// point where the zoomed map's bottom-left corner is. Because the map is rebuilt from
// the stored readings, zooming in or out never loses anything.
// This file uses NO browser APIs, so Node can test it.

import { updateMap, isUnknown, FREE_ADD } from "./mapping.js";
import { readingToBeam, beamEnd } from "./sensor.js";

export const ANGLE_STEP = 2; // the servo moves 2 degrees per reading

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
  add(positionId, reading, turned) {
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
    return map;
  }

  // Fill the gray gaps between neighbouring beams.
  // For every two stored beams 2 degrees apart (same position, same Turn 180° state),
  // the wedge between them is free up to one cell short of the NEARER of the two
  // readings. Only cells that are still unknown (gray) are filled, so walls and
  // anything the real beams marked are never changed.
  fillGaps(map, headingDeg, flipped, origin = { x: 0, y: 0 }) {
    const { nx, ny, cell, data } = map;
    // Group the stored readings by position and Turn 180° state, keyed by servo angle.
    const groups = new Map();
    for (const r of this.readings.values()) {
      const key = `${r.positionId}|${r.turned ? 1 : 0}`;
      if (!groups.has(key)) groups.set(key, new Map());
      groups.get(key).set(r.angleStep, r);
    }
    for (const byAngle of groups.values()) {
      for (const [step, r1] of byAngle) {
        const r2 = byAngle.get(step + ANGLE_STEP);
        if (!r2) continue; // no neighbour: nothing to fill
        const p = this.positions[r1.positionId];
        const pos = { x: p.x - origin.x, y: p.y - origin.y }; // measured from the map's corner
        const b1 = this.beamFor(r1, headingDeg, flipped);
        const b2 = this.beamFor(r2, headingDeg, flipped);
        // If either beam hit something, stop one cell short of the nearer hit (like updateMap),
        // so a wall is never painted white. If both saw nothing within 4 m, fill right to the
        // edge of the round map (plus one cell, so the cells the edge cuts through are white too).
        const reach = b1.hit || b2.hit ? Math.min(b1.distanceM, b2.distanceM) - cell
          : Math.min(b1.distanceM, b2.distanceM) + cell;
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
            data[i] = FREE_ADD; // free
          }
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
