# ros2-gs-slam-demo

**Real-time 3D Gaussian Splatting reconstruction via ROS2 — from RGB-D input to photorealistic 3D maps.**

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Jazzy-blue?style=flat-square&logo=ros" alt="ROS2 Jazzy"/>
  <img src="https://img.shields.io/badge/CUDA-12.8-76B900?style=flat-square&logo=nvidia" alt="CUDA 12.8"/>
  <img src="https://img.shields.io/badge/Ubuntu-24.04-E95420?style=flat-square&logo=ubuntu" alt="Ubuntu 24.04"/>
  <img src="https://img.shields.io/badge/ORB--SLAM3-RGB--D-green?style=flat-square" alt="ORB-SLAM3"/>
  <img src="https://img.shields.io/badge/3DGS-Gaussian_Splatting-purple?style=flat-square" alt="3DGS"/>
</p>

<p align="center">
  <!-- Video link will be added after recording -->
    <i>Demo video showcasing real-time 3DGS reconstruction in RViz2 — coming soon</i>
  
</p>

---

## What This Does

This project wraps a **3D Gaussian Splatting SLAM pipeline** into a modular ROS2 perception system. Feed it RGB-D images, and it produces:

- **Camera pose estimates** via ORB-SLAM3 visual tracking
- **Dense 3D reconstruction** as a colored Gaussian pointcloud
- **Novel-view rendering** — photorealistic RGB images synthesized at any viewpoint

Everything runs as standard ROS2 nodes, communicating via topics and TF, visualized in RViz2.

This demo accompanies our IROS 2026 paper: **[Geometry-Aware Online Mapping for 3DGS-SLAM](https://github.com/zerokhong1/geometry-aware-gs-slam)**

---

## Architecture

```
                          ROS2 Topic Graph
                          ════════════════

  ┌────────────────┐  /camera/rgb   ┌────────────────┐  /slam/pose   ┌────────────────┐
  │                │───────────────▶│                │──────────────▶│                │
  │  data_pub      │  /camera/depth │  slam_tracker  │  /slam/path  │  gs_renderer   │
  │  (Python)      │───────────────▶│  (C++ / SLAM)  │──────────────▶│  (Python+CUDA) │
  │                │                │                │     /tf      │                │
  │  TUM / Replica │  /camera/info  │  ORB-SLAM3     │─────────────▶│  diff-gaussian  │
  │  dataset       │───────────────▶│  RGB-D mode    │              │  rasterization │
  └────────────────┘                └────────────────┘              └───────┬────────┘
                                                                           │
                                          ┌────────────────────────────────┘
                                          │  /gs/pointcloud
                                          │  /gs/rendered
                                          ▼
                              ┌──────────────────────────┐
                              │      RViz2 Display       │
                              │                          │
                              │  ┌──────┐ ┌───────────┐  │
                              │  │ 3D   │ │ Rendered  │  │
                              │  │ Point│ │ Novel     │  │
                              │  │ Cloud│ │ View      │  │
                              │  │  +   │ │           │  │
                              │  │ Path │ │ vs Input  │  │
                              │  └──────┘ └───────────┘  │
                              └──────────────────────────┘
```

---

## Packages

| Package | Lang | Role | Key Files |
|---------|------|------|-----------|
| **gs_slam_data** | Python | Publishes RGB-D datasets as ROS2 topics. Supports TUM RGB-D and Replica formats. Also contains pose replay fallback node. | `data_publisher_node.py`, `pose_replay_node.py` |
| **gs_slam_tracker** | C++ | Wraps ORB-SLAM3 in headless RGB-D mode. Subscribes synchronized RGB+Depth, publishes `PoseStamped` + TF. | `orb_slam3_node.cpp` |
| **gs_slam_render** | Python+CUDA | Loads pre-trained 3DGS `.ply` model. Renders novel views at each SLAM pose. Publishes colored `PointCloud2` + rendered `Image`. | `gs_renderer_node.py` |
| **gs_slam_bringup** | Launch | Launch files, RViz2 config, ORB-SLAM3 camera settings. | `gs_slam_demo.launch.py` |

---

## ROS2 Topics

| Topic | Type | Hz | Description |
|-------|------|----|-------------|
| `/camera/rgb` | `sensor_msgs/Image` | 30 | Input RGB frame (BGR8) |
| `/camera/depth` | `sensor_msgs/Image` | 30 | Input depth map (16UC1 or 32FC1) |
| `/camera/info` | `sensor_msgs/CameraInfo` | 30 | Camera intrinsics |
| `/slam/pose` | `geometry_msgs/PoseStamped` | 30 | Camera pose in world frame |
| `/slam/path` | `nav_msgs/Path` | 30 | Full camera trajectory |
| `/gs/pointcloud` | `sensor_msgs/PointCloud2` | 1 | 3DGS Gaussian centers (XYZRGB) |
| `/gs/rendered` | `sensor_msgs/Image` | 30 | Novel-view rendering at current pose |
| `/tf` | `tf2_msgs` | 30 | `world` → `camera_optical_frame` |

---

## Prerequisites

**Hardware**: NVIDIA GPU with CUDA 12.x (tested: RTX 5090 32GB)

**Software**:
- Ubuntu 24.04
- ROS2 Jazzy
- conda environment with PyTorch 2.x + `diff-gaussian-rasterization`
- Pre-trained 3DGS model (`.ply`) from Photo-SLAM

---

## Setup

### 1. Install ROS2 Jazzy

```bash
sudo apt install ros-jazzy-desktop \
    ros-jazzy-cv-bridge ros-jazzy-image-transport \
    ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs \
    python3-colcon-common-extensions
```

### 2. Build ORB-SLAM3 (headless — no Pangolin)

```bash
cd ~/ros2_gs_slam_ws/thirdparty
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git && cd ORB_SLAM3

# Disable Pangolin viewer (we use RViz2)
sed -i 's/find_package(Pangolin REQUIRED)/#find_package(Pangolin REQUIRED)/' CMakeLists.txt
sed -i 's/${Pangolin_LIBRARIES}//' CMakeLists.txt

chmod +x build.sh && ./build.sh
```

### 3. Build ROS2 workspace

```bash
cd ~/ros2_gs_slam_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### 4. Install Python dependencies

```bash
conda activate photo-slam-4
pip install plyfile scipy
```

---

## Usage

### Live SLAM tracking (ORB-SLAM3)

```bash
# TUM freiburg1/desk
ros2 launch gs_slam_bringup gs_slam_demo.launch.py \
    dataset_path:=~/data/rgbd_dataset_freiburg1_desk \
    dataset_type:=tum \
    model_path:=~/models/fr1_desk/point_cloud.ply \
    slam_mode:=live

# Replica room0
ros2 launch gs_slam_bringup gs_slam_demo.launch.py \
    dataset_path:=~/data/Replica/room0 \
    dataset_type:=replica \
    model_path:=~/models/room0/point_cloud.ply \
    slam_mode:=live
```

### Pre-computed pose replay

```bash
ros2 launch gs_slam_bringup gs_slam_demo.launch.py \
    dataset_path:=~/data/rgbd_dataset_freiburg1_desk \
    dataset_type:=tum \
    model_path:=~/models/fr1_desk/point_cloud.ply \
    slam_mode:=replay \
    trajectory_path:=~/models/fr1_desk/KeyFrameTrajectory.txt
```

---

## Implementation Notes

### ORB-SLAM3 headless integration

ORB-SLAM3 normally depends on Pangolin for its built-in viewer. Since we visualize everything through RViz2, we build ORB-SLAM3 without Pangolin — eliminating OpenGL context conflicts and reducing build complexity. The C++ ROS2 node uses `message_filters::ApproximateTime` to synchronize RGB and depth streams before passing them to `ORB_SLAM3::System::TrackRGBD()`.

### 3DGS rendering pipeline

The renderer loads Gaussian parameters (position, covariance, opacity, spherical harmonics) from a `.ply` file trained offline by Photo-SLAM. At each camera pose received from SLAM, it constructs a view matrix and projection matrix, then calls `diff-gaussian-rasterization` to produce a novel-view RGB image. Gaussian centers are also published as a colored `PointCloud2` for 3D visualization.

### Pose conventions

ORB-SLAM3 outputs `Tcw` (world-to-camera). ROS2 convention expects `Twc` (camera-in-world) for TF. The node inverts the pose before publishing. The renderer receives `Twc` and inverts back to `Tcw` for the view matrix — matching the OpenGL rendering convention.

---

## Connection to Research

This demo is the engineering companion to our IROS 2026 submission. The paper introduces geometry-aware modifications to Photo-SLAM's densification:

- **Iso-Opacity Cloning (OC)**: Corrects opacity after Gaussian cloning → +0.42 dB PSNR
- **Camera-aware Scale (CS)**: Pixel-cone-based scale initialization → better coverage at all depths
- **Enhanced Densification (ED)**: Exploratory depth-guided spawning → honest mixed results

Full results and analysis: **[geometry-aware-gs-slam](https://github.com/zerokhong1/geometry-aware-gs-slam)**

---

## Author

**Cong Thai**
Computer Vision & SLAM Researcher
[LinkedIn](https://www.linkedin.com/in/congthaineur/) · [GitHub](https://github.com/zerokhong1)

---

## License

MIT License. ORB-SLAM3 components follow GPLv3. 3D Gaussian Splatting follows its original license.
