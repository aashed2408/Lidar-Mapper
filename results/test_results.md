# Test results

## Test 1: Example house, noise 2 cm, seed 42

| Measure | Value |
|---|---|
| Scans | 87 |
| Metres driven | 41.7 |
| Coverage | 100.0% |
| Accuracy | 99.3% |
| Walls found | 98.7% |
| Bumps | 0 |
| Status | Done: map complete |

- PASS: coverage at least 95%
- PASS: accuracy at least 96%
- PASS: 0 bumps
- PASS: finished with 'Done: map complete'

## Test 2: Noise test (seed 42)

| Noise (cm) | Scans | Metres | Coverage | Accuracy | Walls found | Bumps |
|---|---|---|---|---|---|---|
| 0 | 87 | 41.8 | 100.0% | 100.0% | 99.5% | 0 |
| 2 | 87 | 41.7 | 100.0% | 99.3% | 98.7% | 0 |
| 5 | 88 | 42.2 | 100.0% | 98.6% | 92.9% | 0 |
| 10 | 118 | 52.4 | 100.0% | 97.1% | 60.9% | 9 |

## Test 3: A* from (1.0, 3.0) to the Bedroom (9.0, 7.2)

- PASS: a path was found
Path: 9.74 m (straight line: 9.04 m). Closest to a real wall: 21 cm.

- PASS: path is 9.5-10.5 m
- PASS: path stays at least 18 cm from walls
- PASS: path never goes through unknown cells
- PASS: path never enters a solid cell

## Test 4: imageToGrid

Image 2000 x 1600 px, 50 m wide -> grid 400 x 320 cells, cell size 12.5 cm

- PASS: long side is at most 400 cells
- PASS: the 1-pixel line is still solid after shrinking
- PASS: the 1-cell border is solid
- PASS: open white areas stay open
- PASS: transparent pixels count as white

## Test 5: Example floor plan PNG -> imageToGrid matches the built-in example

Image 800 x 640 px -> grid 200 x 160 cells, 0 cells different

- PASS: same grid size and cell size
- PASS: every cell matches

## Test 6: Real sensor: reading the ESP32's lines

- PASS: '90,1234,1' is a valid reading
- PASS: '178,0,0' is a reading with ok = 0
- PASS: 'SWEEP_END' ends a sweep
- PASS: an empty line is ignored
- PASS: the wiring warning is a message
- PASS: broken lines are messages, not readings
- PASS: chunks are joined back into whole lines
- PASS: 90 degrees points the way the scanner faces
- PASS: 180 degrees is 90 degrees to the left
- PASS: flipped: 180 degrees is 90 degrees to the right
- PASS: turned 180: 90 degrees points down
- PASS: ok = 0 is a miss out to 4 m
- PASS: 4 m or more is a miss
- PASS: the round map's grid is 8 m x 8 m (160 x 160 cells, a 4 m circle inside)
- PASS: 91 readings and 1 sweep end were read
- PASS: the wall in front (y = 5.5 m) is occupied
- PASS: the wall on the left (x = 2.5 m) is occupied
- PASS: the wall on the right (x = 5.5 m) is occupied
- PASS: the floor in front of the scanner is free
- PASS: behind the scanner is still unknown
- PASS: round PNG: inside the 4 m circle is solid, the corners are see-through
- PASS: PNG colours: white free, black wall, gray unknown

## Test 7: Real sensor: READY and STATUS lines

- PASS: 'READY' means the ESP32 just started
- PASS: 'STATUS,SCANNING' is a status: scanning
- PASS: 'STATUS,STOPPED' is a status: stopped
- PASS: lower case and spaces work too
- PASS: STATUS lines are not readings
- PASS: other text is a message
- PASS: a start-up conversation is read line by line without errors

- PASS: garbage symbols in front of a reading are thrown away (it is still a reading)
- PASS: garbage symbols in front of READY are thrown away
- PASS: a line of only garbage is ignored

## Test 8: Real sensor: newest scan wins

- PASS: empty room: the wall at 3 m straight ahead is occupied
- PASS: box: the cells at 1 m from 80 to 100 degrees are occupied
- PASS: box: the old wall at 3 m behind the box is no longer occupied
- PASS: box: other directions still show the wall at 3 m
- PASS: box: 91 directions stored (new readings replaced old ones)
- PASS: ok = 0: it replaces the stored reading for that direction
- PASS: ok = 0: the old wall at 3 m is gone
- PASS: angles are rounded to the nearest 2 degrees (29.4 replaces 30)
- PASS: no obstacle: white all the way to the edge of the 4 m circle, no wall
- PASS: no obstacle, then a box: the box replaces the white
- PASS: box taken away (ok = 0): white all the way to the edge again
- PASS: object: there is a dent (object at 1 m, gray behind it)
- PASS: object taken away: the dent is white again after the next sweep
- PASS: object put back: it shows again after the next sweep
Gaps: 3257 gray speckles in open space from the beams alone, 0 after filling the gaps
- PASS: gaps: open space has gray speckles without filling
- PASS: gaps: open space is fully white after filling the gaps
- PASS: gaps: inside the 3 m walls is fully white
- PASS: gaps: nothing beyond the walls is made white
- PASS: gaps: the walls are still there
- PASS: gaps: only gray cells are filled (all 91 wall cells and every white cell unchanged)
- PASS: Turn 180°: both readings are kept
- PASS: Turn 180°: wall 2 m ahead (y = 6) AND 1 m behind (y = 3) are occupied
- PASS: two positions: one reading each is kept
- PASS: two positions: position A's wall stays, position B's is replaced
- PASS: Clear map: no readings, no positions, the map is all unknown
- PASS: Flip: every wall point moves to its mirror image (left <-> right)
- PASS: Flip: the mirrored wall points are occupied on the rebuilt map
- PASS: Flip: the near wall moves from the right (x = 5 m) to the left (x = 3 m)

## Test 9: Real sensor: zoom

- PASS: zoom levels go from 4 m (zoomed out) to 0.5 m (zoomed in)
- PASS: not zoomed: 160 x 160 squares of 5 cm (same as before)
- PASS: zoomed to 1 m: still 160 x 160 squares, now 1.25 cm each (4 times more detail)
  Walls 0.5 m away. Not zoomed: 70 black squares, 256 squares inside. Zoomed to 1 m: 295 black squares, 4060 squares inside.
- PASS: the wall straight ahead is occupied, zoomed out and zoomed in
- PASS: zoomed in, the same room is drawn with many more squares (more detail)
- PASS: zoomed in, the inside of the room is fully white (no gray)
- PASS: every wall point is in the same place on the zoomed and not-zoomed maps
- PASS: zooming in and back out loses nothing (the map is identical)
- PASS: zoomed to 1 m, a wall 3 m away is off the map, and the floor in front of it is white
- PASS: download when zoomed: the corners are see-through and the middle is not

## Test 10: Real sensor: wall dots joined into lines

  Zoom 4 m, wall 2 m away: 26 holes along the wall with dots only, 0 after joining.
- PASS: zoom 4 m: the wall is a joined-up line with no holes
  Zoom 1 m, wall 0.5 m away: 26 holes along the wall with dots only, 0 after joining.
- PASS: zoom 1 m: the wall is a joined-up line with no holes
- PASS: the joined wall stays on the wall (nothing black in the room in front of it)
- PASS: big jump (box at 1 m, wall at 3 m): the box and the wall are not joined
- PASS: big jump: the box's own front is still a joined-up line
- PASS: a single wall dot with open space either side stays a single dot
- PASS: wall taken away: its line is gone after the next sweep

## Test 11: Real sensor: an object too close to measure

- PASS: '90,1234,1,0' is a valid reading with status 0
- PASS: '90,15,0,13' is a too-close reading (status 13)
- PASS: status 3 (distance clipped) also counts as too close
- PASS: '90,0,0,2' (nothing found) is not too close
- PASS: old 3-part lines still work, with no status
- PASS: a bad status turns the line into a message
- PASS: status codes are explained in plain words
- PASS: a too-close reading becomes a hit 1 cm away (at least)
- PASS: too close: the space behind the object is NOT white (it is gray: unknown)
- PASS: too close: the object itself is black, right in front of the scanner
- PASS: too close: the open space to the side is still white
- PASS: without the status code (old firmware), the same spot is white, as before
- PASS: object taken away: white again after the next sweep

All checks passed.
