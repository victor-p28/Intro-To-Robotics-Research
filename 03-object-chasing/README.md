# 03 · Object Chasing

**Goal:** make the TurtleBot3 follow a colored object, keeping a fixed distance and
staying pointed at it — the first project that closes the perception → action loop.

## Approach

1. **Detect** the object in the camera image (HSV color thresholding, OpenCV) and
   convert its pixel position to an angle:
   `angle = ((x - W/2) / (W/2)) * (fov / 2)`.
2. **Range** it by mapping that angle to the matching LIDAR index
   (`(angle - angle_min) / angle_increment`) and taking the minimum distance in a
   small window around it — fusing camera bearing with LIDAR range.
3. **Control** with a **PD controller** (separate loops for linear distance and
   angular heading) producing the `Twist` command. The control loop runs at ~20 Hz,
   twice the ~10 Hz LIDAR rate, so control stays consistent even between sensor updates.

## Nodes (`ros2 run koopatroopas_chase_object <node>`)

| Node | Role |
|------|------|
| `detect`    | Publishes the detected object's image coordinates |
| `get_range` | Fuses detection angle with LIDAR to publish object range/bearing |
| `chase`     | PD controller → velocity commands |
| `debugger`  | Visualization/diagnostics helper |

## Control-theory notes

We used a **PD** variant (integral gain set to 0) — P and D were sufficient and avoided
integral windup amplifying sensor noise. Steady state is held by zeroing the error once
within a threshold band of the target distance/angle, so the robot stops correcting once
it's "close enough." The derivative term is tamed by the fixed-rate control loop, which
limits how often it updates and prevents sudden jumps in object position from producing
huge derivative spikes. An unstable controller here shows up as continuous
overshoot-and-correct oscillation that never settles.
