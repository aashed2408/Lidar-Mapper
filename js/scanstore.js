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
// This file uses NO browser APIs, so Node can test it.

import { updateMap } from "./mapping.js";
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
  // Returns true if it was stored.
  // A reading with ok = 0 usually means "nothing within 4 m", so it makes that
  // direction free (white) all the way to the edge. But it never replaces a good
  // reading, because a failed reading shouldn't erase a real wall.
  add(positionId, reading, turned) {
    const angleStep = Math.round(reading.angleDeg / ANGLE_STEP) * ANGLE_STEP;
    const key = `${positionId}|${angleStep}|${turned ? 1 : 0}`;
    const old = this.readings.get(key);
    if (!reading.ok && old && old.ok) return false; // keep the good reading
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
  rebuild(map, headingDeg, flipped) {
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
      if (angles.length > 0) updateMap(map, pos.x, pos.y, angles, distances, hits);
    }
    return map;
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
