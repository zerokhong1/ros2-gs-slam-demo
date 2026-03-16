#!/bin/bash
# =============================================================================
# 3DGS-SLAM ROS2 Perception Demo — Workspace Setup
# Deploy on crl@tea (Ubuntu 24.04, RTX 5090, CUDA 12.8)
# =============================================================================

set -e

WORKSPACE_DIR="$HOME/ros2_gs_slam_ws"
PHOTO_SLAM_DIR="$HOME/Congthai-5"

echo "=== Creating ROS2 workspace ==="
mkdir -p $WORKSPACE_DIR/src
cd $WORKSPACE_DIR

# --- Step 1: Install ROS2 Jazzy (if not installed) ---
echo "=== Checking ROS2 Jazzy ==="
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo "Installing ROS2 Jazzy..."
    sudo apt update && sudo apt install -y software-properties-common
    sudo add-apt-repository universe
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
        http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
        sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt update
    sudo apt install -y ros-jazzy-desktop ros-jazzy-cv-bridge ros-jazzy-image-transport \
        ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs ros-jazzy-rviz2 \
        python3-colcon-common-extensions python3-rosdep
    sudo rosdep init 2>/dev/null || true
    rosdep update
fi
source /opt/ros/jazzy/setup.bash

# --- Step 2: Install Python deps in photo-slam-4 conda env ---
echo "=== Installing Python deps ==="
conda activate photo-slam-4
pip install --break-system-packages rclpy sensor_msgs geometry_msgs std_msgs 2>/dev/null || \
    pip install rclpy sensor_msgs geometry_msgs std_msgs 2>/dev/null || \
    echo "Will use ROS2 system Python for rclpy"

# --- Step 3: Build ORB-SLAM3 headless ---
echo "=== Building ORB-SLAM3 headless (no Pangolin) ==="
ORB_SLAM3_DIR="$WORKSPACE_DIR/thirdparty/ORB_SLAM3"
if [ ! -d "$ORB_SLAM3_DIR" ]; then
    git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git $ORB_SLAM3_DIR
    cd $ORB_SLAM3_DIR

    # Patch CMakeLists.txt: remove Pangolin dependency
    sed -i 's/find_package(Pangolin REQUIRED)/#find_package(Pangolin REQUIRED)/' CMakeLists.txt
    sed -i 's/${Pangolin_LIBRARIES}//' CMakeLists.txt

    # Build DBoW2
    cd Thirdparty/DBoW2 && mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)

    # Build g2o
    cd ../../g2o && mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)

    # Build Sophus (header-only, just need the path)
    
    # Build ORB-SLAM3 as shared library
    cd $ORB_SLAM3_DIR && mkdir -p build && cd build
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=$WORKSPACE_DIR/install/orb_slam3 \
        -DBUILD_EXAMPLES=OFF \
        && make -j$(nproc)
    # make install  # if install target exists
fi

echo "=== Workspace setup complete ==="
echo "Next: cd $WORKSPACE_DIR && colcon build"
