# Office Room World Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a Gazebo world `office_room`, a copy of the user's new 5 × 3 m room with a sofa, two tables and two chairs, and prove the simulated lidar sees it correctly.

**Architecture:** One hand-written SDF file in `worlds/`, in the style of `worlds/test_room.sdf`, made of static boxes. A pytest file checks the file's geometry offline. A live check script (in the style of `scripts/phase3_check.py`) ray-casts the expected scan from the same SDF and compares it with `/scan`.

**Tech Stack:** Gazebo Fortress (SDF 1.8+ as `test_room.sdf` uses), ROS 2 Humble, Python 3 (`xml.etree`, `numpy`, `pytest`, `rclpy`).

**Spec:** `docs/superpowers/specs/2026-12-01-office-room-world-design.md`

## Global Constraints

- World frame: origin at room centre; x along the 5 m length (door wall x = −2.5, right wall x = +2.5); y across the 3 m depth (window wall y = +1.5, bottom wall y = −1.5). Metres.
- Walls 0.1 thick, 1.0 high, inner faces exactly on the room edges.
- Door: 0.9 m gap in the left wall, y = 0.40 … 1.30, closed by a blocker wall about 0.5 m outside (x ≈ −3.0).
- Sofa 1.5 × 0.7 × 0.8 solid box at (0, 1.05).
- Tables 1.4 × 0.7, 0.75 high, at (±1.75, −0.45): top 0.03 thick + four 0.05 m square legs set 0.05 m in from the top's corners.
- Chairs 0.35 × 0.35, seat 0.45 high, at (±1.75, −1.20): seat + four 0.03 m square legs. A back is optional.
- Every model `<static>true</static>`. Ground, light and physics copied from `test_room.sdf`.
- No change to `launch/sim.launch.py`; the robot spawns at the launch default (0, 0, yaw 0).

## Review Focus

- Door gap actually open: wall pieces must not overlap y = 0.40 … 1.30 (test: `test_doorway_is_open`).
- Legs visible at lidar height (~0.13–0.16 m): every leg's z-range must include 0.13 … 0.20 (test: `test_legs_reach_lidar_height`).
- Furniture not touching or inside walls or each other, so the planner sees real gaps (test: `test_no_overlaps`).
- Spawn point clear: nothing within 0.4 m of (0, 0) (test: `test_spawn_clear`).
- Model pose vs link pose: put each model's centre in the model `<pose>` and leg offsets in link/collision `<pose>`; the parser in Task 1 must apply both, or the tests pass on a wrong world.

---

### Task 1: The world file and its geometry tests

**Files:**
- Create: `rosmaster_r2_sim/scripts/world_boxes.py`
- Create: `rosmaster_r2_sim/test/test_office_room.py`
- Create: `rosmaster_r2_sim/worlds/office_room.sdf`

**Interfaces:**
- Produces: `world_boxes.load_boxes(sdf_path: str) -> list[Box]`, where `Box` is a `NamedTuple(model: str, x0: float, x1: float, y0: float, y1: float, z0: float, z1: float)` in world coordinates, one per `<collision>` box. It handles model `<pose>` plus link and collision `<pose>` (x y z only; all yaw in this world is 0, so assert yaw == 0 and raise `ValueError` otherwise). Skips the ground plane (non-box geometry).
- Model names used by tests and Task 2: `wall_north`, `wall_south`, `wall_west_a`, `wall_west_b` (the door wall, split around the gap), `wall_east`, `door_blocker`, `sofa`, `table_left`, `table_right`, `chair_left`, `chair_right`.

- [ ] **Step 1: Write the failing tests** in `test/test_office_room.py` (import as in `test_ackermann.py`, path `../worlds/office_room.sdf`):
  - `test_models_present`: the 11 model names above all exist.
  - `test_sofa`: one box, x0 ≈ −0.75, x1 ≈ 0.75, y0 ≈ 0.70, y1 ≈ 1.40, z1 ≈ 0.8 (abs 1e-3).
  - `test_tables`: for each table, the box with the biggest z1 is the top (x span 1.4, y span 0.7, z1 ≈ 0.75, centre (±1.75, −0.45)); exactly four other boxes, each 0.05 × 0.05, centres at top corners inset by 0.05 + 0.025.
  - `test_chairs`: seat top z1 ≈ 0.45, centre (±1.75, −1.20), 0.35 × 0.35; four legs 0.03 × 0.03.
  - `test_room_inner_faces`: the walls' inner faces are at x = ±2.5 and y = ±1.5; every wall z1 ≈ 1.0.
  - `test_doorway_is_open`: no wall box covers any part of x = −2.5, y ∈ (0.40, 1.30); `door_blocker` covers y = 0.40 … 1.30 at x < −2.6.
  - `test_legs_reach_lidar_height`: every table and chair leg has z0 ≤ 0.13 and z1 ≥ 0.20.
  - `test_no_overlaps`: no two boxes from different models intersect in x-y, except wall corners touching each other and the blocker touching the west wall pieces.
  - `test_spawn_clear`: every box is more than 0.4 m (in x-y) from (0, 0).
  - `test_all_static`: every `<model>` has `<static>true</static>`.

- [ ] **Step 2: Run them and see them fail**
  Run: `cd ~/rosmaster-r2-sim && python3 -m pytest rosmaster_r2_sim/test/test_office_room.py -v`
  Expected: errors because `world_boxes` / `office_room.sdf` are missing.

- [ ] **Step 3: Write `scripts/world_boxes.py`** with `Box` and `load_boxes` as in Interfaces.

- [ ] **Step 4: Write `worlds/office_room.sdf`.** Start from a copy of `test_room.sdf` (keep its header, physics, plugins, light and ground), replace its room with the models above using the Global Constraints values. Add a top comment that draws the layout and gives the frame, like `test_room.sdf` does. Colours: walls light grey, sofa dark blue, tables and chairs brown.

- [ ] **Step 5: Run the tests and see them pass**
  Run: `python3 -m pytest rosmaster_r2_sim/test -v`
  Expected: all `test_office_room` tests and the existing `test_ackermann` tests PASS.

- [ ] **Step 6: Check the file loads in Gazebo**
  Run: `ign sdf -k rosmaster_r2_sim/worlds/office_room.sdf`
  Expected: `Valid.`

- [ ] **Step 7: Commit**
  ```bash
  git add rosmaster_r2_sim/scripts/world_boxes.py rosmaster_r2_sim/test/test_office_room.py rosmaster_r2_sim/worlds/office_room.sdf
  git commit -m "feat: office_room world, a copy of the new 5 x 3 m room"
  ```

### Task 2: Live lidar check, install and README

**Files:**
- Create: `rosmaster_r2_sim/scripts/office_room_check.py`
- Modify: `rosmaster_r2_sim/CMakeLists.txt` (add both new scripts to `install(PROGRAMS …)`)
- Modify: `README.md` (Quick start: the new world and its check)

**Interfaces:**
- Consumes: `world_boxes.load_boxes` from Task 1, loaded from `share/rosmaster_r2_sim/worlds/office_room.sdf` (via `ament_index_python`).

- [ ] **Step 1: Write `scripts/office_room_check.py`**, structured like `phase3_check.py` (same `check(name, ok, detail)` printing, exit code 1 on any failure). It:
  1. Waits for `/scan` and `/ground_truth/odom`; reads the TF `base_footprint → laser` for the lidar's offset and height `h`.
  2. Keeps the boxes whose z-range contains `h`, and for each beam ray-casts against them (reuse the slab method of `phase3_check.ray_box`; import it rather than copying).
  3. Checks: `scan: matches the room` — more than 90 % of non-self-hit beams have a finite return and median |measured − expected| < 0.03 m; `scan: sees legs` — at least one beam whose expected hit is a table or chair leg box, measured within 0.05 m, for each leg-bearing model inside the field of view; `scan: sees doorway` — when the doorway is in view, beams aimed at the gap return near the blocker distance, not the west wall.

- [ ] **Step 2: Install and build**
  Run: `cd ~/rosmaster-r2-sim && colcon build --symlink-install && source install/setup.bash`
  Expected: builds with no errors.

- [ ] **Step 3: Run the check facing the right half (default yaw 0)**
  Terminal 1: `export ROS_DOMAIN_ID=77 IGN_PARTITION=r2sim; ros2 launch rosmaster_r2_sim sim.launch.py headless:=true world:=office_room`
  Terminal 2: `export ROS_DOMAIN_ID=77; ros2 run rosmaster_r2_sim office_room_check.py`
  Expected: all checks pass (right table, right chair, sofa end, east wall in view).

- [ ] **Step 4: Run it facing the door half**
  Relaunch Terminal 1 with `yaw:=3.14159`, rerun Terminal 2.
  Expected: all checks pass, including `scan: sees doorway`.

- [ ] **Step 5: Update the README** Quick start with `world:=office_room` and the check command, and mention the world in the "Worlds" goal line.

- [ ] **Step 6: Commit**
  ```bash
  git add rosmaster_r2_sim/scripts/office_room_check.py rosmaster_r2_sim/CMakeLists.txt README.md
  git commit -m "feat: live lidar check for the office_room world"
  ```

- [ ] **Step 7: User check (with the user, on the robot's screen):** launch with the GUI or RViz, drive with teleop around the open middle, and confirm the walls, sofa and table legs look like the room.
