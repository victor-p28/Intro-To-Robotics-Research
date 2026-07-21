# 07 · Final Integration — Vision-Guided Maze Solving

**The capstone.** The robot autonomously solves a maze by combining everything from the
earlier stages: it navigates between junctions, and at each one it **classifies the
direction sign in view with the CNN from [stage 06](../06-sign-classification)** and
turns accordingly — until it reaches the goal.

## What it fuses

- **Navigation & mapping** from [stage 05](../05-maze-slam-navigation) — moving through
  the maze, LIDAR-aware.
- **Sign classification** from [stage 06](../06-sign-classification) — the trained
  `classification_model.keras`, loaded at run time to read each sign.
- **Feedback control** in the spirit of [stage 03](../03-object-chasing) — `move.py`
  is a self-contained PID node driving the robot to its next pose.

## Package (`navigate`)

| File | Role |
|------|------|
| `navigate/navigate_maze.py` | Main node (`ros2 run navigate nav`): perceive sign → decide → navigate |
| `navigate/move.py` | Standalone PID motion node (linear + angular) |

## Running

This node loads the trained model at start-up. Copy it in from stage 06 first:

```bash
cp ../06-sign-classification/classification_model.keras .
colcon build --packages-select navigate
source install/setup.bash
ros2 run navigate nav
```

> The model file is intentionally not duplicated here — it lives with the training code
> in stage 06. `requirements.txt` lists the Python dependencies (TensorFlow, OpenCV, …).
