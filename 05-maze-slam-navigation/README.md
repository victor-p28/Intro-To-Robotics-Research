# 05 · Maze SLAM Navigation

**Goal:** build a map of a maze with SLAM, then autonomously navigate to
grading-time waypoints inside it — replacing dead-reckoning with a real map and a
proper planner.

## Approach

- **Mapping (SLAM).** Drive the robot to explore the maze while SLAM builds an
  occupancy grid. The saved maps are included:
  - `map.pgm` / `map.yaml` — the **simulated** maze (Gazebo).
  - `map_irl.pgm` / `map_irl.yaml` — the **physical** maze.
- **Navigation (Nav2).** With the map loaded and AMCL localizing the robot, Nav2 plans
  and follows collision-free paths to each target waypoint.
- **Validated in sim and on hardware** — the same stack was graded both in the Gazebo
  world and on the real TurtleBot3.

## Layout

| Path | What it is |
|------|-----------|
| `on_robot/navigate_maze.py` | Navigation node (`ros2 run on_robot nav`) |
| `simulation/` | Gazebo maze world, launch file, and meshes (course-provided) |
| `map*.pgm` / `map*.yaml` | Saved SLAM maps (sim + real) |
| `burger.yaml` | TurtleBot3 Burger parameters |

> The `7785_maze` Gazebo world and meshes under `simulation/` are course-provided
> simulation infrastructure.
