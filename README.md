<h1 align="center">Autonomous Maze Exploration, SLAM, and Multi-Color Ball Detection</h1>

<p align="center">
  <b>Simulated Autonomous Mobile Robot in Gazebo Harmonic with ROS 2, SLAM Toolbox, and YOLO11n</b><br />
  Daniel Rawdah · Manhattan University · AI Applications Final Project
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Humble-3498DB?logo=ros&logoColor=white" />
  <img src="https://img.shields.io/badge/Simulator-Gazebo_Harmonic-FF6F00?logo=gazebo&logoColor=white" />
  <img src="https://img.shields.io/badge/Vision-YOLO11n-00FFFF?logo=ultralytics&logoColor=black" />
  <img src="https://img.shields.io/badge/SLAM-SLAM_Toolbox-2ECC71" />
  <img src="https://img.shields.io/badge/License-MIT-green" />
</p>

---

## Overview
This repository contains the full autonomous robotics pipeline for a simulated differential-drive mobile robot that navigates an unknown indoor maze, builds a 2D occupancy grid map via LiDAR SLAM, identifies colored spherical targets with **YOLO11n**, captures visual records upon confirmation, and halts upon positively verifying a target **red ball**.

The platform is simulated in **Gazebo Harmonic**, bridged to **ROS 2 Humble** via `ros_gz_bridge`, and coordinated through a modular multi-node architecture combining BFS-based topological exploration with real-time deep learning computer vision.

---

## Key Features
- **Topological 5×5 Grid Exploration:** Discretizes the 8.0 m × 8.0 m maze into a 5×5 grid ($1.6\text{ m} \times 1.6\text{ m}$ cells). The robot halts at cell centers, executes 4-cardinal LiDAR scans to detect open corridors, performs a $360^\circ$ visual spin, and selects the nearest reachable unvisited cell using Breadth-First Search (BFS).
- **2D SLAM Mapping:** Integrates real-time 2D LiDAR range data with wheel odometry using `slam_toolbox` (online asynchronous mode) to generate room occupancy grids on `/map`.
- **YOLO11n Multi-Class Object Detection:** Trained on six target ball colors (Orange, Pink, Purple, Red, Yellow, White) using synthetic annotations generated via **SAM 3** (Segment Anything Model 3) and Roboflow.
- **Robust Target Verification:** Multi-stage filtering pipeline to eliminate false positives:
  - Minimum confidence threshold ($\ge 0.35$).
  - Target bounding-box size constraints and central camera framing checks.
  - Multi-frame temporal consistency (requires consecutive detections while in motion).
  - Secondary **HSV color space validation** for the red target ball to prevent chromatic misclassification.
- **Multi-Terminal Mission Automation:** Orchestrated bash scripts (`start_mission.sh`, `ctl.sh`) that sequence Gazebo simulation, ROS-Gz bridge nodes, SLAM Toolbox, RViz2 visualization, YOLO inference, and autonomous mission control.

---

## System Architecture

```text
               +-------------------------------------------------+
               |                 Gazebo Harmonic                 |
               |  (Maze World, Wheeled Robot, 2D LiDAR, Camera)   |
               +-----------------------+-------------------------+
                                       |
                       ros_gz_bridge   |  (Clock, Scans, Images, Odometry)
                                       v
+-----------------------------------------------------------------------------------+
|                                 ROS 2 Ecosystem                                   |
|                                                                                   |
|   /scan --------------------------> [ slam_toolbox ] ------------> /map           |
|                                            ^                                      |
|   /odom -----------------------------------+                                      |
|                                                                                   |
|   /camera/image_raw --------------> [ yolo_node.py ] ------------> /yolo/detections|
|                                            |                                      |
|   /capture_srv  <-------------------+      v                                      |
|             |                       [ mission_node.py ]                           |
|             v                               |                                     |
|    [ capture_node.py ]                      | BFS Planner / State Machine         |
|   (Saves images to captures/)               v                                     |
|                                         /cmd_vel                                  |
|                                             |                                     |
+---------------------------------------------|-------------------------------------+
                                              v
                                       ros_gz_bridge
                                              |
                                              v
                                      Differential Drive
```

### Active ROS 2 Topics & Interfaces
| Topic / Service | Type | Description |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | 2D LiDAR range measurements |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Forward-facing RGB camera stream |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Linear and angular velocity drive commands |
| `/odom` | `nav_msgs/msg/Odometry` | Simulated wheel odometry and pose |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Generated 2D occupancy grid from SLAM Toolbox |
| `/yolo/detections` | `geometry_msgs/msg/PoseArray` | Detected target classes, confidence, and image coordinates |
| `/capture` | `std_srvs/srv/Trigger` | Service to capture and archive timestamped detection frames |

---

## Computer Vision Pipeline

The detection model was trained using **Ultralytics YOLO11n** on 640×640 images across 6 target classes. Dataset labeling utilized **SAM 3** semantic segmentation prompts, curated and augmented via Roboflow. Hue augmentations were strictly disabled to preserve color fidelity as class identifiers.

### Model Evaluation Metrics (Test Split)
| Class | Precision | Recall | mAP@0.50 | mAP@0.50:0.95 |
|---|:---:|:---:|:---:|:---:|
| **Red** | **0.98** | **0.96** | **0.97** | **0.86** |
| **Purple** | **0.99** | **0.95** | **0.98** | **0.88** |
| **White** | **0.96** | **0.93** | **0.95** | **0.84** |
| **Orange** | 0.79 | 0.81 | 0.82 | 0.71 |
| **Pink** | 0.77 | 0.78 | 0.79 | 0.68 |
| **Yellow** | 0.64 | 0.68 | 0.71 | 0.62 |
| **ALL Classes** | **0.89** | **0.85** | **0.88** | **0.77** |

*Analysis:* Red, purple, and white achieved high precision and recall. Yellow and orange exhibited minor mutual confusion under certain lighting conditions, which is mitigated at runtime by the HSV secondary filter.

---

## Autonomous Navigation & State Machine

The mission executive (`mission_node.py`) controls the search via a deterministic state machine:
1. **CELL_SCAN:** Aligns with cardinal headings ($0^\circ, 90^\circ, 180^\circ, 270^\circ$), checking LiDAR range to determine traversable corridors.
2. **PANORAMIC_SCAN:** Rotates in place $360^\circ$ at cell center to allow the forward-facing camera and YOLO node to discover balls in the room.
3. **PLAN:** Evaluates a 5×5 topological graph of known visited and blocked cells using Breadth-First Search (BFS) to find the shortest corridor path to the nearest unvisited node.
4. **NAV_CELL:** Executes closed-loop differential drive to the planned waypoint coordinates.
5. **TARGET_VERIFY:** On detecting a candidate target, the robot stops. If a red ball is confirmed via consecutive frames and HSV thresholding, the robot triggers `/capture`, halts motion, and concludes the mission.

---

## Repository Structure
```text
Autonomous-Maze-Exploration-ROS2-SLAM-YOLO/
├── config/
│   ├── bridge.yaml              # ROS-Gz message bridge configuration
│   └── slam_params.yaml         # SLAM Toolbox online async configuration
├── nodes/
│   ├── mission_node.py          # Primary autonomous BFS planner & state machine
│   ├── yolo_node.py             # YOLO11n real-time camera inference node
│   ├── capture_node.py          # Frame capture and image serialization service
│   ├── auto_explore.py          # Exploratory baseline routine
│   └── auto_explore_frontier.py # Frontier-based exploration routine
├── scripts/
│   ├── start_mission.sh         # Master launch script (Gazebo + ROS 2 + SLAM + YOLO)
│   ├── finish_slam.sh           # Serializes and saves final map (.pgm / .yaml)
│   ├── ctl.sh                   # Process management and diagnostics utility
│   ├── make_ball_maze.py        # Procedural ball and maze generator
│   └── make_maze.py             # Gazebo maze SDF generator
├── training/
│   └── colab_training_pipeline.py # Dataset download, SAM 3 labeling & YOLO11 training
├── worlds/
│   └── maze.sdf                 # Gazebo simulation maze environment
├── captures/                    # Output directory for confirmed target photographs
├── maps/                        # Output serialized occupancy grids
├── README.md
└── LICENSE
```

---

## Getting Started

### Prerequisites
- **Ubuntu 22.04 LTS** (Native or WSL2)
- **ROS 2 Humble Hawksbill**
- **Gazebo Harmonic** (`ros_gz_bridge`, `ros_gz_sim`)
- **SLAM Toolbox** (`ros-humble-slam-toolbox`)
- **Python 3.10+** with `ultralytics`, `opencv-python`, `torch`, `torchvision`

### Installation
1. Clone the repository into your workspace:
   ```bash
   git clone https://github.com/DanielRawdah3651/Autonomous-Maze-Exploration-ROS2-SLAM-YOLO.git ~/gz_yolo_project
   cd ~/gz_yolo_project
   ```
2. Make scripts executable:
   ```bash
   chmod +x scripts/*.sh nodes/*.py
   ```

### Running the Autonomous Mission
1. Launch the full simulation, SLAM, YOLO, and mission node pipeline:
   ```bash
   ~/gz_yolo_project/scripts/start_mission.sh
   ```
2. Save the final occupancy grid when the run completes:
   ```bash
   ~/gz_yolo_project/scripts/finish_slam.sh
   ```
3. Inspect saved captures:
   ```bash
   explorer.exe "$(wslpath -w ~/gz_yolo_project/captures)"
   ```

---

## Author & Academic Citation
**Daniel Rawdah**  
Department of Electrical & Computer Engineering, Manhattan University  
Founding President, Robotics & AI Club · Founding President, IEEE AESS Chapter  
[LinkedIn](https://www.linkedin.com/in/daniel-rawdah-9258b3239/) · [GitHub](https://github.com/DanielRawdah3651)

*Project developed for the AI Applications course at Manhattan University.*
