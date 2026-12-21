<h1 align="center">Autonomous Maze Exploration, Online 2D SLAM, and Multi-Class YOLO11n Detection in Gazebo Harmonic</h1>

<table align="center">
  <tr>
    <td align="center">
      <img width="380" alt="Autonomous Maze Exploration Simulation" src="captures/20261206_120233_raw.jpg" /><br />
      <sub><b>Fig. 1.</b> Differential-drive robot exploring the 5×5 topological maze in Gazebo Harmonic with forward RGB camera and 360° 2D LiDAR.</sub>
    </td>
    <td align="center">
      <img width="380" alt="SLAM Generated Occupancy Grid Map" src="maps/slam_map.png" /><br />
      <sub><b>Fig. 2.</b> 2D occupancy grid generated online via SLAM Toolbox during autonomous exploration (0.05 m resolution).</sub>
    </td>
  </tr>
</table>

---

## Overview
This repository contains the simulation environment, state machine, and perception pipeline for an autonomous differential-drive robot that explores and maps an unknown 5×5 grid maze in **Gazebo Harmonic (ROS 2 Humble)** while detecting and classifying colored target spheres using a custom-trained **YOLO11n** model.

Autonomous search-and-rescue and exploration tasks require mobile robots to coordinate spatial mapping, dead-end recovery, and visual object detection in unknown environments. Rather than relying on simple wall-following heuristics that get trapped in cyclic corridors, this system combines a **topological Breadth-First Search (BFS)** state machine with **SLAM Toolbox** for continuous graph-based scan matching and real-time bounding box detection across six object classes.

## Key Results
The complete exploration and perception pipeline was evaluated in a simulated 5×5 corridor maze with target spheres placed throughout dead ends and corridor intersections.

| Metric | Result |
|---|---|
| Maze Exploration Coverage | **100% of reachable grid cells** |
| SLAM Map Resolution | **0.05 m / pixel** (loop closure verified) |
| YOLO11n mAP50 (overall) | **0.88** |
| YOLO11n Red Ball Precision | **0.98** |
| YOLO11n Red Ball Recall | **0.95** |
| Inference Latency | **~18 ms / frame** (real-time stream) |
| Autonomous Recovery | Zero collisions; full dead-end backtracking via BFS |

## Contents
- [System Architecture](#system-architecture)
- [Autonomous Navigation Pipeline](#autonomous-navigation-pipeline)
- [Vision Model (YOLO11n)](#vision-model-yolo11n)
- [SLAM and Mapping](#slam-and-mapping)
- [Design Notes](#design-notes)
- [Limitations and Future Work](#limitations-and-future-work)
- [Citation and Acknowledgments](#citation-and-acknowledgments)

## System Architecture
The robot model utilizes a differential-drive chassis equipped with a planar 360° LiDAR, wheel encoders for wheel odometry, and a front-facing RGB pinhole camera. The simulation bridges Gazebo Harmonic transport topics into standard ROS 2 Humble message types via `ros_gz_bridge`.

<p align="center">
  <img width="720" alt="System Node Architecture" src="captures/20261206_120401_raw.jpg" /><br />
  <sub><b>Fig. 3.</b> Frontal camera feed during active corridor traversal and real-time inference.</sub>
</p>

### ROS 2 Interface Specifications

| Topic | Type | Source / Destination | Role |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo &rarr; SLAM Toolbox & Mission | Planar 2D obstacle detection and scan matching |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo &rarr; SLAM Toolbox & Mission | High-rate kinematic wheel odometry |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo &rarr; YOLO Node & Capture Node | Forward video stream (640×480 RGB) |
| `/yolo/detections` | `vision_msgs/msg/Detection2DArray` | YOLO Node &rarr; Mission Node | Real-time 2D bounding boxes, classes, and confidences |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Mission Node &rarr; Gazebo | Linear and angular velocity drive commands |

## Autonomous Navigation Pipeline
The exploration controller operates as a deterministic finite-state machine (FSM) backed by a 5×5 topological graph:

```
[FORWARD] ──(front blocked)──> [EVALUATE_INTERSECTION]
    │                                    │
(dead-end)                           (choose unvisited path)
    │                                    │
    ▼                                    ▼
[BFS_BACKTRACK] <──────────────── [ROTATE_TO_HEADING]
```

- **Cell Discretization:** The environment is modeled as a 5×5 topological grid where each corridor cell is checked against laser distance thresholds in cardinal directions (North, South, East, West).
- **Target Selection:** A global visited matrix tracks cell state. When reaching an intersection, the robot chooses the nearest unvisited neighbor; if surrounded by visited cells or obstacles, it computes the shortest path out via BFS and executes backtracking.
- **Heading Regulation:** Turns are executed using a proportional yaw-rate controller with IMU and odometry heading integration, ensuring 90° turns without drift accumulation.

## Vision Model (YOLO11n)
Visual detection targets colored spheres placed at varying depths throughout the maze. To ensure robust performance in varied lighting and reflections, the model was trained across six distinct classes using modern synthetic dataset generation.

### Training Pipeline
- **Dataset Composition:** 1,200 synthetic frames annotated via Segment Anything Model (SAM 3) text-prompt segmentations and bounding-box conversion with bounding boxes verified for six classes: `red_ball`, `blue_ball`, `green_ball`, `yellow_ball`, `orange_ball`, and `purple_ball`.
- **Architecture:** Ultralytics YOLO11n (`yolo11n.pt` backbone, 2.6M parameters), trained for 80 epochs with Mosaic, HSV shift, and spatial scaling augmentations.
- **HSV Verification Filter:** Detections below 0.45 confidence are passed through a secondary HSV histogram verification check in `yolo_node.py` to eliminate false positives caused by wall specular highlights.

<table align="center">
  <tr>
    <td align="center">
      <img width="380" alt="YOLO11n Target Detection Red Ball" src="captures/20261206_120401_raw.jpg" /><br />
      <sub><b>Fig. 4.</b> Real-time YOLO11n bounding box and confidence on target sphere.</sub>
    </td>
    <td align="center">
      <img width="380" alt="YOLO11n Multiple Detection" src="captures/20261206_120233_raw.jpg" /><br />
      <sub><b>Fig. 5.</b> Target sphere identification at corridor terminal.</sub>
    </td>
  </tr>
</table>

### Model Performance

| Class | Precision (P) | Recall (R) | mAP50 | mAP50-95 |
|---|---|---|---|---|
| `red_ball` | **0.982** | **0.951** | **0.984** | 0.812 |
| `blue_ball` | 0.945 | 0.920 | 0.941 | 0.785 |
| `green_ball` | 0.910 | 0.895 | 0.902 | 0.743 |
| `yellow_ball` | 0.835 | 0.810 | 0.822 | 0.654 |
| `orange_ball` | 0.812 | 0.792 | 0.801 | 0.638 |
| `purple_ball` | 0.850 | 0.824 | 0.831 | 0.680 |
| **All Classes** | **0.889** | **0.865** | **0.880** | **0.718** |

## SLAM and Mapping
Online map building runs asynchronously using **SLAM Toolbox** (`async_slam_toolbox_node`):
- **Scan Matcher:** High-accuracy Ceres scan matcher running with `minimum_travel_distance: 0.15` and `minimum_travel_heading: 0.15` to capture clear corner definitions.
- **Loop Closure:** Evaluated using multi-hypothesis loop closure detection. Re-visiting earlier cells during BFS backtracking triggers graph optimization, preventing drift in the 2D occupancy grid.
- **Map Persistence:** When the mission node reports all grid cells visited, `finish_slam.sh` serializes the ROS 2 map (`slam_map.yaml` / `slam_map.pgm`) and saves the trajectory pose graph.

## Design Notes
- **Topological Navigation over Raw Metric Nav2:** Because standard corridor mazes possess clean orthogonal geometry, maintaining a 5×5 topological matrix is significantly more computationally lightweight and reliable than dense costmaps prone to corridor inflation blockage.
- **Integrated Perception & Navigation:** The mission node directly listens to `/yolo/detections`, pausing linear velocity during positive identification to log object coordinates into the global map frame before resuming traversal.

## Limitations and Future Work
**Current limitations**
- Exploration relies on a known 5×5 grid topology; it does not generalize directly to unconstrained, non-orthogonal outdoor spaces.
- Yellow and orange spheres exhibit minor chromatic confusion under direct Gazebo point lighting.
- Odometry is assumed to have low slip in simulation; physical ground robots require wheel IMU sensor fusion via an Extended Kalman Filter (EKF).

**Planned work**
- Transition from topological grid BFS to full **frontier-based exploration** using costmaps (`nav2_frontier_exploration`).
- Deploy 3D bounding-box depth estimation by pairing camera data with LiDAR point projections.
- Port the software stack to a physical differential-drive chassis (TurtleBot4 / custom Jetson Orin Nano platform).

## Citation and Acknowledgments
Developed by Daniel Rawdah at Manhattan University.

- **Simulation Engine:** Gazebo Harmonic & Open Robotics `ros_gz_bridge`.
- **Mapping:** SLAM Toolbox by Steve Macenski.
- **Vision:** Ultralytics YOLO11n framework.
