#!/bin/bash
# =============================================================================
# deploy_to_tea.sh — Deploy demo to crl@tea
# Run from local machine: bash deploy_to_tea.sh
# =============================================================================

REMOTE="crl@tea"
REMOTE_DIR="ros2_gs_slam_ws"

echo "=== Deploying to $REMOTE:~/$REMOTE_DIR ==="

# Create remote workspace
ssh $REMOTE "mkdir -p ~/$REMOTE_DIR/src ~/$REMOTE_DIR/thirdparty"

# Copy source packages
scp -r src/gs_slam_data   $REMOTE:~/$REMOTE_DIR/src/
scp -r src/gs_slam_tracker $REMOTE:~/$REMOTE_DIR/src/
scp -r src/gs_slam_render  $REMOTE:~/$REMOTE_DIR/src/
scp -r src/gs_slam_bringup $REMOTE:~/$REMOTE_DIR/src/
scp README.md              $REMOTE:~/$REMOTE_DIR/
scp setup_workspace.sh     $REMOTE:~/$REMOTE_DIR/

echo "=== Files deployed. SSH in and run: ==="
echo "  ssh $REMOTE"
echo "  cd ~/$REMOTE_DIR"
echo "  bash setup_workspace.sh"
echo "  source /opt/ros/jazzy/setup.bash"
echo "  colcon build"
echo "  source install/setup.bash"
echo ""
echo "=== Then launch: ==="
echo "  ros2 launch gs_slam_bringup gs_slam_demo.launch.py \\"
echo "      dataset_path:=~/data/TUM/rgbd_dataset_freiburg1_desk \\"
echo "      dataset_type:=tum \\"
echo "      model_path:=~/Congthai-5/output/fr1_desk/point_cloud/iteration_30000/point_cloud.ply \\"
echo "      slam_mode:=replay \\"
echo "      trajectory_path:=~/Congthai-5/output/fr1_desk/KeyFrameTrajectory.txt"
