<h1 align="center">Autonomous Maze Exploration, Online 2D SLAM, and Multi-Class YOLO11n Detection in Gazebo Harmonic</h1>

<p align="center">
  <img width="720" alt="Autonomous Exploration and Online SLAM Mapping Demo" src="autonomous_maze_portfolio_assets/images/demo_mapping_progress.gif" /><br />
  <sub><b>Fig. 1.</b> Autonomous exploration sequence in Gazebo Harmonic: differential-drive robot executing 5×5 topological BFS exploration while SLAM Toolbox generates the 2D occupancy grid in real time.</sub>
</p>

<table align="center">
  <tr>
    <td align="center">
      <img width="380" alt="Gazebo Maze Environment" src="autonomous_maze_portfolio_assets/images/fig1_gazebo_maze_environment.png" /><br />
      <sub><b>Fig. 2.</b> Gazebo Harmonic corridor maze showing target colored spheres.</sub>
    </td>
    <td align="center">
      <img width="380" alt="SLAM Generated Occupancy Grid Map" src="autonomous_maze_portfolio_assets/images/fig3_slam_occupancy_grid_map.png" /><br />
      <sub><b>Fig. 3.</b> Final 2D occupancy grid generated online via SLAM Toolbox.</sub>
    </td>
  </tr>
</table>

---

## Overview
This repository contains the simulation environment, deterministic search state machine, and perception pipeline for an autonomous differential-drive robot navigating a 5×5 corridor maze in **Gazebo Harmonic (ROS 2 Humble)**. The grid size and cell spacing are known to the robot, but which corridors connect is unknown and must be discovered. The robot simultaneously generates a 2D occupancy grid using **SLAM Toolbox** and detects, photographs, and classifies multi-colored target spheres using a custom-trained **YOLO11n** model.

Autonomous search-and-rescue tasks require mobile robots to coordinate spatial mapping, dead-end recovery, and visual target identification without human intervention. Rather than relying on naive wall-following heuristics that become trapped in cyclic corridors, this system models the maze as a 5×5 topological grid (1.6 m cells). The robot stops at cell centers, executes 360° rotational perception scans, and uses **Breadth-First Search (BFS)** to autonomously backtrack and path-plan toward the nearest unvisited corridor. The mission automatically terminates when the primary target—a red sphere—is positively identified and verified.

## Key Results
The YOLO11n metrics below are detector validation results. End-to-end exploration metrics (mission success rate, time to target, exploration coverage) were not measured.

| Metric | Result |
|---|---|
| Maze Exploration Strategy | **5×5 Topological Grid (1.6 m cell resolution)** |
| Path Planning & Backtracking | **Breadth-First Search (BFS)** |
| YOLO11n mAP@0.50 (overall, validation) | **0.88** |
| YOLO11n mAP@0.50:0.95 (overall, validation) | **0.77** |
| YOLO11n Overall Precision (validation) | **0.89** |
| YOLO11n Overall Recall (validation) | **0.85** |
| Per-class recall, red (normalized confusion matrix) | **0.98** (0.99 for Purple, 0.96 for White) |
| Mission Target Trigger | Verified red sphere detection with HSV confirmation |

## Contents
- [System Architecture](#system-architecture)
- [Autonomous Navigation Pipeline](#autonomous-navigation-pipeline)
- [Vision Model (YOLO11n)](#vision-model-yolo11n)
- [Results and Evaluation](#results-and-evaluation)
- [Design Notes](#design-notes)
- [Limitations and Future Work](#limitations-and-future-work)
- [Citation and Acknowledgments](#citation-and-acknowledgments)

## System Architecture
The robot model utilizes a differential-drive chassis equipped with a planar 2D LiDAR sensor, wheel encoders for wheel odometry, and a front-facing RGB pinhole camera. The simulation bridges Gazebo Harmonic transport topics into standard ROS 2 Humble message types via `ros_gz_bridge`.

### ROS 2 Interface Specifications

| Topic | Type | Source / Destination | Role |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo &rarr; SLAM Toolbox & Mission | Planar 2D obstacle detection and scan matching |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo &rarr; SLAM Toolbox & Mission | High-rate kinematic wheel odometry |
| `/camera` | `sensor_msgs/msg/Image` | Gazebo &rarr; YOLO Node & Capture Node | Forward video stream (640×480 RGB) |
| `/yolo/detections` | `vision_msgs/msg/Detection2DArray` | YOLO Node &rarr; Mission Node | Real-time 2D bounding boxes, classes, and confidences |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Mission Node &rarr; Gazebo | Linear and angular velocity drive commands |
| `/capture` | `std_srvs/srv/Trigger` | Mission Node &rarr; Capture Node | Service call to log and snapshot verified target detections |

## Autonomous Navigation Pipeline
The exploration controller operates as a deterministic finite-state machine (FSM) backed by a 5×5 topological graph:

- **Cell Discretization:** The maze is partitioned into a 5×5 grid with 1.6 m cell centers. Upon arriving at a cell center, the robot halts and checks the four cardinal directions (North, South, East, West) using LiDAR range thresholds to identify navigable passages.
- **In-Cell Scanning:** The robot executes a full 360° in-place rotation to scan for colored spheres using the camera and YOLO11n inference node.
- **BFS Backtracking:** A global visited matrix tracks cell state. When all immediate adjacent cells are visited or blocked by walls, the mission node computes the shortest path through visited nodes to the nearest unvisited reachable cell via Breadth-First Search.
- **Mission Completion:** If a red sphere is detected and passes color verification, the robot triggers an image snapshot, halts all locomotion, and successfully terminates the search.

## Vision Model (YOLO11n)
The detection system classifies spheres across six color categories: **orange, pink, purple, red, yellow, and white**.

### Training Pipeline
- **Annotation:** Synthetic training frames were automatically annotated using Meta's **Segment Anything Model (SAM 3)** with prompt-guided segmentations converted into bounding boxes, verified and managed on Roboflow.
- **Architecture:** Ultralytics **YOLO11n** (2.6M parameters), trained for 100 epochs on 640×640 images with rotation, flipping, and mosaic augmentations. Hue shifts were excluded during augmentation to preserve chromatic identity.
- **Edge Deployment:** The trained model was converted to OpenVINO intermediate representation for low-latency CPU inference within ROS 2.
- **False Positive Filtering:** Moving detections require two consecutive matching frames. In addition, red ball detections pass through an HSV color verification filter; failing detections are suppressed for 30 seconds to prevent wall reflection triggers.

<table align="center">
  <tr>
    <td align="center">
      <img width="380" alt="Raw Camera View of Red Ball" src="autonomous_maze_portfolio_assets/images/fig2a_raw_camera_red_ball.png" /><br />
      <sub><b>Fig. 4.</b> Raw onboard camera view of target red sphere.</sub>
    </td>
    <td align="center">
      <img width="380" alt="YOLO11n Real-time Bounding Box Detection" src="autonomous_maze_portfolio_assets/images/fig2b_yolo_detected_red_ball.png" /><br />
      <sub><b>Fig. 5.</b> Real-time YOLO11n detection (confidence: 0.79).</sub>
    </td>
  </tr>
</table>

## Results and Evaluation

### Training Curves and Confusion Matrix
Training and validation loss steadily converged across 100 epochs, reaching a final validation precision of 0.89 and recall of 0.85.

<table align="center">
  <tr>
    <td align="center">
      <img width="440" alt="YOLO11n Training Curves" src="autonomous_maze_portfolio_assets/images/fig4_yolo11n_training_curves.png" /><br />
      <sub><b>Fig. 6.</b> Training and validation metrics over 100 epochs.</sub>
    </td>
    <td align="center">
      <img width="360" alt="Normalized Confusion Matrix" src="autonomous_maze_portfolio_assets/images/fig5_confusion_matrix.png" /><br />
      <sub><b>Fig. 7.</b> Normalized multi-class confusion matrix.</sub>
    </td>
  </tr>
</table>

### Per-Class Detection Performance
The diagonal of a row-normalized confusion matrix gives each class's recall: the fraction of true instances of that class that the model labeled correctly.

| Class | Per-Class Recall (Normalized Diagonal) | Observed Behavior |
|---|---|---|
| **Purple** | **0.99** | High chromatic contrast; near-zero false alarms |
| **Red** | **0.98** | Primary mission target; highly distinct in corridor lighting |
| **White** | **0.96** | Clean separation against neutral background walls |
| **Orange** | **0.79** | Minor confusion with warm ambient illumination |
| **Pink** | **0.77** | Moderate chromatic overlap with red under shadows |
| **Yellow** | **0.64** | Lowest recall; 34% misclassified as orange under point lighting |

## Design Notes
- **Topological Navigation over Dense Metric Nav2:** For orthogonal corridor mazes, maintaining a 5×5 topological matrix is computationally lighter and less prone to corridor inflation blockage than complex 2D costmaps.
- **Target Verification Failsafe:** The HSV verification filter on red ball detections prevents premature mission stops caused by warm specular highlights on the Gazebo maze walls.

## Limitations and Future Work
**Current limitations**
- The exploration algorithm assumes a known 5×5 orthogonal grid layout with uniform 1.6 m cell spacing; it does not generalize directly to irregular or non-orthogonal spaces.
- No end-to-end system metrics (mission success rate, time to target, exploration coverage) have been measured; the reported numbers evaluate the detector only.
- Yellow and orange spheres exhibit mutual classification confusion under simulated point lighting.
- Loop closure was disabled in SLAM Toolbox for this maze due to corridor scan-matching distortion in long featureless corridors.

**Planned work**
- Transition from static grid BFS to dynamic **frontier exploration** (`nav2_frontier_exploration`) to handle arbitrary maze geometries.
- Measure end-to-end performance over repeated runs (success rate, time to target, coverage).
- Project 2D bounding boxes into the LiDAR point cloud for 3D coordinate estimation and automatic map annotation.
- Expand training dataset diversity with varying illuminance levels to resolve yellow-orange confusion.

## Citation and Acknowledgments
Developed by Daniel Rawdah at Manhattan University for the AI Applications class (EECE 471).

- **Simulation Engine:** Gazebo Harmonic & Open Robotics `ros_gz_bridge`.
- **SLAM:** SLAM Toolbox by Steve Macenski.
- **Vision:** Ultralytics YOLO11n framework & Meta SAM 3 for annotation.
