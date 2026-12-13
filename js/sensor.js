// Real sensor: turning the lines the ESP32 sends into readings for the map.
//
// The ESP32 sends one line per reading:   angle_degrees,distance_mm,ok,status
// (older firmware leaves out ",status") and "SWEEP_END" after each sweep.
// Anything else (like a wiring warning) is a message.
// This file uses NO browser APIs, so Node can test it.

import { newMap, isFree, isOccupied } from "./mapping.js";

export const SENSOR_MAX_M = 4.0;   // the VL53L1X reaches about 4 m
export const MAP_RADIUS_M = SENSOR_MAX_M; // the map is a circle: 4 m all around the middle
export const ROOM_M = 2 * MAP_RADIUS_M;   // the grid is the square around that circle (8 m)
export const ROOM_CELL = 0.05;     // 5 cm cells, so 160 x 160 cells
export const MAP_CELLS = Math.round(ROOM_M / ROOM_CELL); // 160 squares across, at every zoom

// Zoom levels: the radius of the round map in metres, from zoomed out to zoomed in.
// The map always has 160 squares across, so a smaller radius means smaller squares
// (more detail): 4 m -> 5 cm squares, 1 m -> 1.25 cm squares.
export const ZOOM_RADII = [4, 3, 2, 1.5, 1, 0.5];

// Is the point (x, y) metres inside the round map?
export function insideCircle(x, y) {
  return Math.hypot(x - MAP_RADIUS_M, y - MAP_RADIUS_M) <= MAP_RADIUS_M;
}

// A fresh, empty (all unknown) map of the room.
// radiusM: how far the round map reaches from its middle (default 4 m).
// The map is always 160 x 160 squares, so each square is (2 x radius) / 160 wide.
export function newRoomMap(radiusM = MAP_RADIUS_M) {
  return newMap(MAP_CELLS, MAP_CELLS, (2 * radiusM) / MAP_CELLS);
}

// The sensor's "range status" codes that mean "something is closer than the sensor's
// minimum range (about 4 cm)": 3 = too close, distance clipped; 13 = minimum range fail.
export const TOO_CLOSE_STATUSES = [3, 13];
// A too-close object is drawn at least this far from the scanner (1 cm).
export const TOO_CLOSE_MM = 10;

// What a status code means, in plain words (for the "Latest reading" box).
export function statusText(status) {
  if (status === undefined) return "-";
  const names = { 0: "valid", 1: "unsure (sigma fail)", 2: "nothing found (signal fail)",
    3: "too close", 4: "out of range", 5: "sensor fault", 7: "wrapped around (too far)",
    13: "too close", 255: "no reading in time" };
  return `${status}: ${names[status] || "failed"}`;
}

// Is this reading "something right in front of the sensor"?
export function isTooClose(reading) {
  return TOO_CLOSE_STATUSES.includes(reading.status);
}

// The reading the map should use.
// A too-close reading becomes a hit right in front of the scanner (at its distance,
// but at least 1 cm), so it is NOT painted as empty space. Everything else is unchanged.
export function usableReading(reading) {
  if (!isTooClose(reading)) return reading;
  const mm = Math.min(Math.max(reading.distanceMm, TOO_CLOSE_MM), 3999);
  return { ...reading, distanceMm: mm, ok: true };
}

// Read one line from the ESP32. Returns one of:
//   { type: "reading", angleDeg, distanceMm, ok, status }   for "90,1234,1,0"
//                                         (no status for old 3-part lines like "90,1234,1")
//   { type: "sweepEnd" }                            for "SWEEP_END"
//   { type: "ready" }                               for "READY" (the ESP32 just started)
//   { type: "status", scanning: true }              for "STATUS,SCANNING"
//   { type: "status", scanning: false }             for "STATUS,STOPPED"
//   { type: "message", text }                       for any other text
//   null                                            for an empty line
export function parseLine(line) {
  // Throw away garbage symbols first. When the port opens, the ESP32 restarts and its
  // start-up text arrives at a different speed, which looks like "����". Only normal
  // letters, digits and punctuation (and tabs) are kept.
  const text = String(line).replace(/[^\x20-\x7E\t]/g, "").trim();
  if (text === "") return null;
  const upper = text.toUpperCase();
  if (upper === "SWEEP_END") return { type: "sweepEnd" };
  if (upper === "READY") return { type: "ready" };
  if (upper === "STATUS,SCANNING") return { type: "status", scanning: true };
  if (upper === "STATUS,STOPPED") return { type: "status", scanning: false };

  const parts = text.split(",");
  if (parts.length === 3 || parts.length === 4) {
    const angleDeg = Number(parts[0]);
    const distanceMm = Number(parts[1]);
    const okText = parts[2].trim();
    // All must be proper numbers, ok must be 0 or 1, and the status (if there is one)
    // a whole number from 0 to 255.
    const status = parts.length === 4 ? Number(parts[3]) : undefined;
    const statusOk = parts.length === 3 || (Number.isInteger(status) && status >= 0 && status <= 255);
    if (parts.every((p) => p.trim() !== "") && Number.isFinite(angleDeg) &&
        Number.isFinite(distanceMm) && (okText === "0" || okText === "1") && statusOk) {
      const reading = { type: "reading", angleDeg, distanceMm, ok: okText === "1" };
      if (status !== undefined) reading.status = status;
      return reading;
    }
  }
  return { type: "message", text };
}

// Serial data arrives in random-sized chunks, not neat lines.
// A LineSplitter collects the chunks and hands back only complete lines.
export class LineSplitter {
  constructor() {
    this.leftover = ""; // the start of a line we haven't seen the end of yet
  }

  // Add a chunk of text. Returns a list of the complete lines in it.
  push(chunk) {
    const text = this.leftover + chunk;
    const lines = text.split(/\r?\n/);
    this.leftover = lines.pop(); // the last piece has no newline yet
    return lines.map((l) => l.replace(/\r$/, ""));
  }
}

// Turn one reading into a beam for updateMap.
//   headingDeg: which way the scanner points when the servo is at 90 degrees
//               (0 = right on the map, 90 = up, 180 = left, 270 = down)
//   flipped:    true if the servo turns the other way (the map came out mirrored)
// Returns { angleRad, distanceM, hit }.
export function readingToBeam(reading, headingDeg, flipped = false) {
  // Servo angles go counterclockwise from the heading. 90 = straight ahead.
  const turn = (reading.angleDeg - 90) * (flipped ? -1 : 1);
  const angleRad = ((headingDeg + turn) * Math.PI) / 180;
  const distanceM = reading.distanceMm / 1000;

  // A hit is a valid reading closer than 4 m. Anything else is a miss:
  // the beam found nothing, so the cells are free up to the max range.
  const hit = reading.ok && distanceM > 0 && distanceM < SENSOR_MAX_M;
  return { angleRad, distanceM: hit ? distanceM : SENSOR_MAX_M, hit };
}

// Where a hit landed on the map, in metres (for drawing the radar dots).
export function beamEnd(x, y, beam) {
  return { x: x + beam.distanceM * Math.cos(beam.angleRad), y: y + beam.distanceM * Math.sin(beam.angleRad) };
}

// Draw the map as pixels (top row first), `scale` pixels per cell.
// Gray = unknown, white = free, black = occupied. Used for "Download map as PNG".
// If `circle` is true, everything outside the round map is see-through.
// (The circle fills the map, so this works at every zoom.)
export function mapToRgba(map, scale, circle = false) {
  const w = map.nx * scale, h = map.ny * scale;
  const half = (map.nx * map.cell) / 2; // the circle's radius and its middle, in metres
  const rgba = new Uint8ClampedArray(w * h * 4);
  for (let py = 0; py < h; py++) {
    const r = map.ny - 1 - Math.floor(py / scale); // image top = highest row
    for (let px = 0; px < w; px++) {
      const v = map.data[r * map.nx + Math.floor(px / scale)];
      const grey = isFree(v) ? 255 : isOccupied(v) ? 0 : 128;
      const i = (py * w + px) * 4;
      rgba[i] = rgba[i + 1] = rgba[i + 2] = grey;
      // The centre of this pixel in metres, to check if it is inside the circle.
      const mx = ((px + 0.5) / scale) * map.cell, my = ((h - py - 0.5) / scale) * map.cell;
      const inside = !circle || Math.hypot(mx - half, my - half) <= half;
      rgba[i + 3] = inside ? 255 : 0;
    }
  }
  return { rgba, width: w, height: h };
}
