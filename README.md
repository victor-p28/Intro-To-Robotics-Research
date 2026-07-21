# Intro to Robotics Research — TurtleBot3 Autonomy

A semester-long build-up in autonomous mobile robotics on the **TurtleBot3 Burger**
(ROS 2, Python, OpenCV, LIDAR, TensorFlow/Keras). Each project adds one capability;
the final project fuses them into a robot that **solves a maze by reading direction
signs with a neural network it was trained on.**

> Georgia Tech · Introduction to Robotics Research (CS/ECE 7785)
> Team "koopatroopas" — **Victor Sorgi Pedroso** & **Ella Lawrence**

This repository is a curated portfolio of that progression — the five substantive
milestones, cleaned up and documented. The two warm-up labs are summarized below for
context but omitted as standalone projects.

---

## The journey

| Stage | Project | Capability added | Key tech |
|:-----:|---------|------------------|----------|
| 01 · *warm-up* | Object detection | Locate a colored object in a single image | OpenCV |
| 02 · *warm-up* | Camera viewer | First ROS 2 node; subscribe to the camera stream | ROS 2, cv_bridge |
| **03** | [**Object chasing**](03-object-chasing) | Follow an object using **camera + LIDAR fusion** and a **PD controller** | ROS 2, control theory |
| **04** | [**Waypoint navigation**](04-waypoint-navigation) | Drive to a sequence of goals via **odometry** with reactive **obstacle avoidance** | Odometry, kinematics |
| **05** | [**Maze SLAM navigation**](05-maze-slam-navigation) | **Map** a maze with SLAM, then autonomously navigate it with **Nav2** | SLAM, Nav2, Gazebo |
| **06** | [**Sign classification**](06-sign-classification) | Train a **CNN** to classify direction signs from camera images | TensorFlow/Keras, CV |
| **07** | [**Final integration**](07-final-integration) | Solve a maze end-to-end: **navigate + read signs with the trained model** | *everything above* |

**The arc:** computer vision → ROS 2 → perception + feedback control → navigation →
SLAM → machine learning → a single integrated autonomous system.

## What each stage builds on

- **03** takes the object-detection code from the warm-ups and closes the loop with a
  PD controller — the robot now *acts* on what it sees.
- **04** swaps "chase what I see" for "go where I'm told," introducing odometry-based
  localization and reactive obstacle avoidance.
- **05** replaces dead-reckoning with a real map: SLAM to build it, Nav2 to plan and
  follow paths through it, validated in both Gazebo simulation and on hardware.
- **06** adds the missing perception skill — a trained CNN that reads direction signs.
- **07** fuses **05 + 06**: at each maze junction the robot classifies the sign in
  view and navigates accordingly. This is the capstone.

## Running it

Every stage 03–07 is a standard **ROS 2 (Humble) Python package** built with `colcon`.
From a ROS 2 workspace:

```bash
colcon build --packages-select <package>
source install/setup.bash
ros2 run <package> <node>
```

Individual `README`s document each package's nodes, topics, and how to launch it.
Stage 07 loads the CNN trained in stage 06 (see its README for the model file).

## Credits & scope

Group project by **Victor Sorgi Pedroso** and **Ella Lawrence**. The ROS 2 package scaffolding,
the Gazebo maze world/meshes (stage 05), and the image datasets (stage 06) were provided
as course infrastructure; all node logic, controllers, the training pipeline, and the
integration are our work.
