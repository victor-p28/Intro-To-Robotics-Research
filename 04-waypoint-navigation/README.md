# 04 · Waypoint Navigation

**Goal:** drive the robot through a sequence of `(x, y)` goal points while avoiding
obstacles it encounters along the way — moving from "follow what I see" to "reach where
I'm told."

## Approach

- **Localization by odometry.** The robot integrates wheel/`/odom` data to track its
  pose in the world frame and steers toward the next waypoint in `wayPoints.txt`.
- **Go-to-goal control.** Heading error drives the angular velocity, distance-to-goal
  drives the linear velocity; a waypoint is "reached" within a tolerance band, then the
  next one is loaded.
- **Reactive obstacle avoidance.** LIDAR ranges are checked each cycle; when an obstacle
  falls inside a safety threshold the robot overrides the go-to-goal command to steer
  around it before resuming toward the goal.

## Nodes (`ros2 run koopatroopas_navigate_to_goal <node>`)

| Node | Role |
|------|------|
| `go`    | Main go-to-goal + obstacle-avoidance controller |
| `range` | Publishes processed LIDAR range info for avoidance |
| `debugger` | Diagnostics helper |

## Files

- `wayPoints.txt` — the goal sequence.
- `print_fixed_odometry.py`, `Rotation_Script.py` — odometry/orientation helper scripts.
- `rosdiagram.pptx` — node/topic architecture diagram for the system.
