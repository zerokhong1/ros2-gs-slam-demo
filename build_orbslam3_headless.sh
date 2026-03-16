#!/bin/bash
# =============================================================================
# ORB-SLAM3 Headless Build — Troubleshooting & Step-by-step
# =============================================================================
# DEADLINE GATE: T3 17/03 21:00
# If this doesn't build by then → switch to pose_replay_node.py
# =============================================================================

set -e

ORB_DIR="$HOME/ros2_gs_slam_ws/thirdparty/ORB_SLAM3"

# --- Common Issues & Fixes ---

# Issue 1: Pangolin not found
# Fix: We disabled it, but some files still #include Pangolin headers
# Solution: Create a dummy header
fix_pangolin() {
    echo "Fixing Pangolin includes..."
    mkdir -p $ORB_DIR/include/pangolin
    cat > $ORB_DIR/include/pangolin/pangolin.h << 'EOF'
// Dummy header — Pangolin disabled for headless build
#pragma once
EOF
    
    # Comment out Pangolin usage in System.cc and Viewer files
    find $ORB_DIR/src -name "*.cc" -exec sed -i \
        's|#include.*pangolin.*|// DISABLED: &|gI' {} +
    
    # Remove Viewer.cc from build if it exists
    if grep -q "Viewer.cc" $ORB_DIR/CMakeLists.txt; then
        sed -i '/Viewer\.cc/d' $ORB_DIR/CMakeLists.txt
        sed -i '/MapDrawer\.cc/d' $ORB_DIR/CMakeLists.txt
        sed -i '/FrameDrawer\.cc/d' $ORB_DIR/CMakeLists.txt
    fi
}

# Issue 2: OpenCV version mismatch (ROS2 Jazzy ships 4.6, system might have 4.10)
# Fix: Force use of ROS2's OpenCV
fix_opencv() {
    echo "Fixing OpenCV paths..."
    local ros_opencv_dir="/opt/ros/jazzy/lib/cmake/opencv4"
    if [ -d "$ros_opencv_dir" ]; then
        echo "Using ROS2 Jazzy OpenCV at $ros_opencv_dir"
        export OpenCV_DIR="$ros_opencv_dir"
    fi
}

# Issue 3: C++17 vs C++14 mismatch
# ORB-SLAM3 uses C++14 by default, ROS2 Jazzy requires C++17
fix_cpp_standard() {
    echo "Setting C++17..."
    sed -i 's/set(CMAKE_CXX_STANDARD 14)/set(CMAKE_CXX_STANDARD 17)/' \
        $ORB_DIR/CMakeLists.txt 2>/dev/null || true
    sed -i 's/set(CMAKE_CXX_STANDARD 11)/set(CMAKE_CXX_STANDARD 17)/' \
        $ORB_DIR/CMakeLists.txt 2>/dev/null || true
}

# Issue 4: Sophus newer version has breaking changes
# Photo-SLAM's ORB-SLAM3 includes a pinned Sophus — use that
fix_sophus() {
    echo "Checking Sophus..."
    local photo_sophus="$HOME/Congthai-5/Photo-SLAM/ORB-SLAM3/Thirdparty/Sophus"
    if [ -d "$photo_sophus" ]; then
        echo "Symlinking Sophus from Photo-SLAM..."
        rm -rf $ORB_DIR/Thirdparty/Sophus
        ln -s $photo_sophus $ORB_DIR/Thirdparty/Sophus
    fi
}

# Issue 5: Eigen version
fix_eigen() {
    echo "Checking Eigen..."
    pkg-config --modversion eigen3 2>/dev/null || \
        sudo apt install -y libeigen3-dev
}

# --- Full Build Sequence ---
full_build() {
    echo "=== Starting ORB-SLAM3 headless build ==="
    
    fix_pangolin
    fix_opencv
    fix_cpp_standard
    fix_sophus
    fix_eigen
    
    cd $ORB_DIR
    
    # Build DBoW2
    echo "=== Building DBoW2 ==="
    cd Thirdparty/DBoW2
    mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17
    make -j$(nproc)
    
    # Build g2o
    echo "=== Building g2o ==="
    cd ../../g2o
    mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17
    make -j$(nproc)
    
    # Extract vocabulary (if compressed)
    cd $ORB_DIR/Vocabulary
    if [ ! -f ORBvoc.txt ] && [ -f ORBvoc.txt.tar.gz ]; then
        echo "Extracting vocabulary..."
        tar xf ORBvoc.txt.tar.gz
    fi
    
    # Build ORB-SLAM3 main library
    echo "=== Building ORB-SLAM3 ==="
    cd $ORB_DIR
    mkdir -p build && cd build
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_STANDARD=17 \
        -DBUILD_EXAMPLES=OFF \
        ${OpenCV_DIR:+-DOpenCV_DIR=$OpenCV_DIR}
    make -j$(nproc)
    
    echo "=== ORB-SLAM3 build SUCCESS ==="
    echo "Library at: $ORB_DIR/lib/libORB_SLAM3.so"
    ls -la $ORB_DIR/lib/
}

# --- Alternative: Use Photo-SLAM's pre-built ORB-SLAM3 ---
use_photo_slam_orbslam() {
    echo "=== Trying to reuse Photo-SLAM's ORB-SLAM3 build ==="
    local photo_orb="$HOME/Congthai-5/Photo-SLAM/ORB-SLAM3"
    
    if [ -f "$photo_orb/lib/libORB_SLAM3.so" ]; then
        echo "Found pre-built ORB-SLAM3 at $photo_orb"
        echo "Symlinking..."
        rm -rf $ORB_DIR
        ln -s $photo_orb $ORB_DIR
        echo "Done. Update CMakeLists.txt ORB_SLAM3_ROOT path."
        return 0
    else
        echo "Photo-SLAM ORB-SLAM3 not found or not built."
        echo "Falling back to fresh build..."
        return 1
    fi
}

# --- Main ---
echo "=========================================="
echo "ORB-SLAM3 Headless Build for ROS2 Demo"
echo "=========================================="
echo ""
echo "Options:"
echo "  1) Try reuse Photo-SLAM's pre-built ORB-SLAM3"
echo "  2) Fresh headless build"
echo "  3) Apply all fixes only (no build)"
echo ""
read -p "Choose [1/2/3]: " choice

case $choice in
    1) use_photo_slam_orbslam || full_build ;;
    2) full_build ;;
    3) fix_pangolin && fix_opencv && fix_cpp_standard && fix_sophus && fix_eigen ;;
    *) echo "Invalid choice" ;;
esac
