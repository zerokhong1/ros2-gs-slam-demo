#!/usr/bin/env python3
"""
gs_renderer_node.py — 3D Gaussian Splatting renderer for ROS2.

Loads a pre-trained 3DGS model (.ply) from Photo-SLAM output.
On receiving camera poses from SLAM, renders:
  1. Novel-view RGB image at that pose
  2. Colored pointcloud of all Gaussian centers

Published topics:
  /gs/rendered     (sensor_msgs/Image)       — rendered RGB at current pose
  /gs/pointcloud   (sensor_msgs/PointCloud2) — Gaussian centers as colored cloud
  /gs/depth        (sensor_msgs/Image)       — rendered depth map

Subscribes:
  /slam/pose       (geometry_msgs/PoseStamped)
  /camera/info     (sensor_msgs/CameraInfo)

Requirements:
  - Run inside photo-slam-4 conda env (has diff-gaussian-rasterization)
  - Pre-trained model: point_cloud/iteration_XXXXX/point_cloud.ply

Author: Cong Thai
"""

import os
import sys
import struct
import numpy as np
import torch
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, PointCloud2, PointField, CameraInfo
from std_msgs.msg import Header
from cv_bridge import CvBridge
from scipy.spatial.transform import Rotation


class GaussianModel:
    """Lightweight 3DGS model loader — loads .ply and stores Gaussian params."""
    
    def __init__(self, ply_path, device='cuda:0'):
        self.device = device
        self._load_ply(ply_path)
    
    def _load_ply(self, path):
        """Load 3DGS parameters from .ply file (Photo-SLAM format)."""
        from plyfile import PlyData
        
        plydata = PlyData.read(path)
        vertex = plydata['vertex']
        
        # Positions (N, 3)
        xyz = np.stack([
            vertex['x'], vertex['y'], vertex['z']
        ], axis=-1).astype(np.float32)
        
        # Opacity (N, 1)
        opacity = vertex['opacity'].astype(np.float32).reshape(-1, 1)
        
        # Scales (N, 3) — log scale
        scales = np.stack([
            vertex['scale_0'], vertex['scale_1'], vertex['scale_2']
        ], axis=-1).astype(np.float32)
        
        # Rotations (N, 4) — quaternion
        rots = np.stack([
            vertex['rot_0'], vertex['rot_1'], vertex['rot_2'], vertex['rot_3']
        ], axis=-1).astype(np.float32)
        
        # Spherical harmonics DC component (N, 3) for color
        sh_dc = np.stack([
            vertex['f_dc_0'], vertex['f_dc_1'], vertex['f_dc_2']
        ], axis=-1).astype(np.float32)
        
        # Higher-order SH (if available)
        sh_rest_names = [p.name for p in vertex.properties 
                         if p.name.startswith('f_rest_')]
        if sh_rest_names:
            sh_rest = np.stack(
                [vertex[name] for name in sorted(sh_rest_names)],
                axis=-1
            ).astype(np.float32)
        else:
            sh_rest = np.zeros((len(xyz), 0), dtype=np.float32)
        
        # Convert to tensors on GPU
        self.xyz = torch.from_numpy(xyz).to(self.device)
        self.opacity = torch.from_numpy(opacity).to(self.device)
        self.scales = torch.from_numpy(scales).to(self.device)
        self.rotations = torch.from_numpy(rots).to(self.device)
        self.sh_dc = torch.from_numpy(sh_dc).to(self.device)
        self.sh_rest = torch.from_numpy(sh_rest).to(self.device)
        
        self.n_gaussians = len(xyz)
    
    def get_colors_rgb(self):
        """Get RGB colors from SH DC component (for pointcloud visualization)."""
        # SH DC → RGB: color = SH_DC * C0 + 0.5
        C0 = 0.28209479177387814  # 1 / (2 * sqrt(pi))
        colors = self.sh_dc * C0 + 0.5
        colors = torch.clamp(colors, 0.0, 1.0)
        return (colors * 255).to(torch.uint8).cpu().numpy()
    
    def render(self, viewpoint_camera, bg_color=None):
        """
        Render the scene from a given camera viewpoint.
        
        Uses diff-gaussian-rasterization (already compiled in photo-slam-4 env).
        
        Args:
            viewpoint_camera: dict with keys:
                - world_view_transform: (4, 4) tensor — world-to-camera
                - projection_matrix: (4, 4) tensor — full projection
                - camera_center: (3,) tensor
                - image_width, image_height: int
                - FoVx, FoVy: float (radians)
            bg_color: (3,) tensor, default white
        
        Returns:
            rendered_image: (3, H, W) tensor
            depth_map: (1, H, W) tensor (if supported)
        """
        if bg_color is None:
            bg_color = torch.tensor([1.0, 1.0, 1.0], device=self.device)
        
        try:
            from diff_gaussian_rasterization import (
                GaussianRasterizationSettings,
                GaussianRasterizer,
            )
        except ImportError:
            raise ImportError(
                "diff-gaussian-rasterization not found. "
                "Ensure you're running in photo-slam-4 conda env."
            )
        
        # Prepare SH features (DC + rest)
        # Shape: (N, (max_sh_degree+1)^2, 3)
        n_sh_rest = self.sh_rest.shape[1] // 3 if self.sh_rest.shape[1] > 0 else 0
        total_sh = 1 + n_sh_rest
        
        shs = torch.zeros(self.n_gaussians, total_sh, 3, device=self.device)
        shs[:, 0, :] = self.sh_dc
        if n_sh_rest > 0:
            shs[:, 1:, :] = self.sh_rest.reshape(-1, n_sh_rest, 3)
        
        # Rasterization settings
        cam = viewpoint_camera
        raster_settings = GaussianRasterizationSettings(
            image_height=cam['image_height'],
            image_width=cam['image_width'],
            tanfovx=np.tan(cam['FoVx'] / 2.0),
            tanfovy=np.tan(cam['FoVy'] / 2.0),
            bg=bg_color,
            scale_modifier=1.0,
            viewmatrix=cam['world_view_transform'],
            projmatrix=cam['projection_matrix'],
            sh_degree=int(np.sqrt(total_sh)) - 1,
            campos=cam['camera_center'],
            prefiltered=False,
            debug=False,
        )
        
        rasterizer = GaussianRasterizer(raster_settings=raster_settings)
        
        rendered_image, _ = rasterizer(
            means3D=self.xyz,
            means2D=torch.zeros_like(self.xyz[:, :2]),  # screenspace points
            shs=shs,
            colors_precomp=None,
            opacities=torch.sigmoid(self.opacity),
            scales=torch.exp(self.scales),
            rotations=torch.nn.functional.normalize(self.rotations, dim=-1),
            cov3D_precomp=None,
        )
        
        return rendered_image


class GsRendererNode(Node):
    """ROS2 node for 3DGS rendering from SLAM poses."""
    
    def __init__(self):
        super().__init__('gs_renderer')
        
        # Parameters
        self.declare_parameter('model_path', '')
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('fx', 517.3)
        self.declare_parameter('fy', 516.5)
        self.declare_parameter('cx', 318.6)
        self.declare_parameter('cy', 255.3)
        
        model_path = self.get_parameter('model_path').value
        self.img_w = self.get_parameter('image_width').value
        self.img_h = self.get_parameter('image_height').value
        self.fx = self.get_parameter('fx').value
        self.fy = self.get_parameter('fy').value
        self.cx = self.get_parameter('cx').value
        self.cy = self.get_parameter('cy').value
        
        if not model_path or not os.path.exists(model_path):
            self.get_logger().error(f'Model not found: {model_path}')
            sys.exit(1)
        
        # Load 3DGS model
        self.get_logger().info(f'Loading 3DGS model from {model_path}...')
        self.model = GaussianModel(model_path)
        self.get_logger().info(
            f'Model loaded: {self.model.n_gaussians} Gaussians'
        )
        
        # Compute FoV from intrinsics
        self.FoVx = 2 * np.arctan(self.img_w / (2 * self.fx))
        self.FoVy = 2 * np.arctan(self.img_h / (2 * self.fy))
        
        # Publishers
        self.rendered_pub = self.create_publisher(Image, '/gs/rendered', 10)
        self.pointcloud_pub = self.create_publisher(PointCloud2, '/gs/pointcloud', 10)
        
        # Subscriber
        self.pose_sub = self.create_subscription(
            PoseStamped, '/slam/pose', self._pose_callback, 10)
        self.info_sub = self.create_subscription(
            CameraInfo, '/camera/info', self._info_callback, 10)
        
        self.bridge = CvBridge()
        self.frame_count = 0
        
        # Publish initial pointcloud (all Gaussian centers)
        self._publish_pointcloud_once()
        
        self.get_logger().info('GsRendererNode ready.')
    
    def _info_callback(self, msg):
        """Update intrinsics from CameraInfo if available."""
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]
        self.img_w = msg.width
        self.img_h = msg.height
        self.FoVx = 2 * np.arctan(self.img_w / (2 * self.fx))
        self.FoVy = 2 * np.arctan(self.img_h / (2 * self.fy))
    
    def _pose_callback(self, msg):
        """Render novel view at the received camera pose."""
        # Extract pose → 4×4 world-to-camera matrix
        pos = msg.pose.position
        ori = msg.pose.orientation
        
        # Pose message is camera-in-world (Twc)
        # We need world-to-camera (Tcw) = Twc.inverse()
        r = Rotation.from_quat([ori.x, ori.y, ori.z, ori.w])
        R_wc = r.as_matrix()  # (3, 3)
        t_wc = np.array([pos.x, pos.y, pos.z])  # (3,)
        
        # Invert: Tcw
        R_cw = R_wc.T
        t_cw = -R_cw @ t_wc
        
        # Build 4×4 view matrix
        view_matrix = np.eye(4, dtype=np.float32)
        view_matrix[:3, :3] = R_cw
        view_matrix[:3, 3] = t_cw
        
        # Build projection matrix
        proj_matrix = self._get_projection_matrix()
        full_proj = proj_matrix @ view_matrix
        
        # Camera center in world frame
        camera_center = t_wc.astype(np.float32)
        
        # Prepare viewpoint dict
        viewpoint = {
            'world_view_transform': torch.from_numpy(
                view_matrix.T  # OpenGL convention: transpose
            ).to('cuda:0'),
            'projection_matrix': torch.from_numpy(
                full_proj.T
            ).to('cuda:0'),
            'camera_center': torch.from_numpy(camera_center).to('cuda:0'),
            'image_width': self.img_w,
            'image_height': self.img_h,
            'FoVx': self.FoVx,
            'FoVy': self.FoVy,
        }
        
        # Render
        with torch.no_grad():
            rendered = self.model.render(viewpoint)  # (3, H, W)
        
        # Convert to ROS2 Image
        rendered_np = (rendered.clamp(0, 1) * 255).to(torch.uint8)
        rendered_np = rendered_np.permute(1, 2, 0).cpu().numpy()  # (H, W, 3) RGB
        rendered_bgr = rendered_np[:, :, ::-1]  # RGB → BGR for OpenCV
        
        img_msg = self.bridge.cv2_to_imgmsg(rendered_bgr, encoding='bgr8')
        img_msg.header = msg.header
        img_msg.header.frame_id = 'camera_optical_frame'
        self.rendered_pub.publish(img_msg)
        
        # Republish pointcloud periodically (for RViz continuity)
        if self.frame_count % 30 == 0:
            self._publish_pointcloud_once(msg.header.stamp)
        
        self.frame_count += 1
        if self.frame_count % 30 == 0:
            self.get_logger().info(f'Rendered frame {self.frame_count}')
    
    def _get_projection_matrix(self):
        """Build OpenGL-style perspective projection matrix."""
        znear, zfar = 0.01, 100.0
        
        top = znear * np.tan(self.FoVy / 2.0)
        bottom = -top
        right = znear * np.tan(self.FoVx / 2.0)
        left = -right
        
        P = np.zeros((4, 4), dtype=np.float32)
        P[0, 0] = 2.0 * znear / (right - left)
        P[1, 1] = 2.0 * znear / (top - bottom)
        P[0, 2] = (right + left) / (right - left)
        P[1, 2] = (top + bottom) / (top - bottom)
        P[2, 2] = -(zfar + znear) / (zfar - znear)
        P[2, 3] = -(2.0 * zfar * znear) / (zfar - znear)
        P[3, 2] = -1.0
        
        return P
    
    def _publish_pointcloud_once(self, stamp=None):
        """Publish all Gaussian centers as a colored PointCloud2."""
        xyz = self.model.xyz.cpu().numpy()  # (N, 3)
        rgb = self.model.get_colors_rgb()   # (N, 3) uint8
        
        N = len(xyz)
        
        # Build PointCloud2 with XYZRGB
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1),
        ]
        
        point_step = 16  # 3 floats + 1 uint32
        data = bytearray(N * point_step)
        
        for i in range(N):
            offset = i * point_step
            struct.pack_into('fff', data, offset, 
                             xyz[i, 0], xyz[i, 1], xyz[i, 2])
            # Pack RGB as uint32: 0x00RRGGBB
            rgb_packed = (int(rgb[i, 0]) << 16) | (int(rgb[i, 1]) << 8) | int(rgb[i, 2])
            struct.pack_into('I', data, offset + 12, rgb_packed)
        
        header = Header()
        if stamp:
            header.stamp = stamp
        else:
            header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'world'
        
        cloud_msg = PointCloud2(
            header=header,
            height=1,
            width=N,
            fields=fields,
            is_bigendian=False,
            point_step=point_step,
            row_step=N * point_step,
            data=bytes(data),
            is_dense=True,
        )
        
        self.pointcloud_pub.publish(cloud_msg)
        self.get_logger().info(f'Published pointcloud: {N} Gaussians')


def main(args=None):
    rclpy.init(args=args)
    node = GsRendererNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
