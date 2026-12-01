# Office room world: design

**Date:** 2026-12-01 · **Status:** approved · **Feeds:** Sarathi issue #16 (simulation environment)

## Why

The robot is moving to a new room. Before it gets there, we want a copy of
that room in the simulation, so mapping and navigation can be practised in
the same space the real R2 will work in. The layout comes from the user's
tape measurements and sketch, not from a lidar map: there is no map of the
new room yet, and the last office map was too smeared to build walls from.

## Goals

- A Gazebo world `office_room` with the room's walls, door, sofa, two tables
  and two chairs, at their real sizes and places.
- Started with `ros2 launch rosmaster_r2_sim sim.launch.py world:=office_room`.
- The simulated lidar sees the room the way the real one will: table and
  chair **legs**, not solid blocks (the lidar is ~13 cm off the floor, below
  the tabletops), and the sofa as a solid block.

## Non-goals

- Realistic looks (textures, 3D furniture models). Plain boxes are enough.
- Windows. Both start above lidar height and are treated as plain wall.
- Anything outside the room. The doorway is closed off just outside it.
- Changes to the launch file, robot model or bridges.

## Approaches

1. **Hand-written SDF from plain boxes** (chosen). Same style as
   `worlds/test_room.sdf`. Exact sizes, easy to edit when real measurements
   come in.
2. Generate walls from a lidar map. Ruled out: the new room has no map yet.
3. Detailed 3D furniture models. Ruled out: more work, and the lidar sees the
   same thing as with boxes.

## Layout

World frame: origin at the room centre. **x** runs along the 5 m length
(door wall at x = −2.5, right window wall at x = +2.5). **y** runs across the
3 m depth (top window wall at y = +1.5, bottom wall at y = −1.5). All sizes in
metres, read off the user's sketch (scale ≈ 84 px/m).

| Item | Size (x × y × height) | Centre (x, y) | Build |
|------|------------------------|---------------|-------|
| Room, inner faces | 5.0 × 3.0 | (0, 0) | 4 walls, 0.1 thick |
| Door | 0.9 gap in the left wall, y = 0.40 … 1.30 | (−2.5, 0.85) | gap + a blocker wall ~0.5 outside |
| Sofa | 1.5 × 0.7 × 0.8 | (0, 1.05) | one solid box |
| Left table | 1.4 × 0.7 × 0.75 | (−1.75, −0.45) | top + 4 legs |
| Right table | 1.4 × 0.7 × 0.75 | (1.75, −0.45) | top + 4 legs |
| Left chair | 0.35 × 0.35, seat 0.45 high | (−1.75, −1.20) | seat + 4 legs |
| Right chair | 0.35 × 0.35, seat 0.45 high | (1.75, −1.20) | seat + 4 legs |

Free space: ~2.1 m between the tables, ~0.8 m between the sofa and the
tables. The robot spawns at the launch default (0, 0, yaw 0), which is open floor.

## Builder's calls

- Wall height 1.0 m (taller than `test_room`'s 0.5 m, so the depth camera
  sees walls up close too).
- Legs 0.05 m square, set 0.05 m in from each tabletop corner. Tabletop 0.03 m thick.
  Chair legs 0.03 m square. A chair back is optional.
- Furniture is `static`, so the robot can't push it around.
- Lighting, ground plane and physics copied from `test_room.sdf`.

## Done when

- The world loads with the robot in it, headless and with the GUI.
- In RViz, `/scan` shows the four walls, the doorway gap, the sofa as a line,
  and the table and chair legs as small dots, all at the positions above
  (within ~5 cm).
- The robot can be driven around the open middle without hitting anything.
- README lists the new world.
