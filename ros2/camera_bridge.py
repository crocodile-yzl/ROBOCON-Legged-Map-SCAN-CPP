#!/usr/bin/env python3
"""Republish the simulator depth camera into ROS 2 / RViz.

The simulator (``./run_sim.sh --ros-camera``) runs in the project Python
environment, while ROS 2 is built for the system Python of the selected
distribution (for example Python 3.10 on Ubuntu 22.04/Humble or Python 3.12
on Ubuntu 24.04/Jazzy). They cannot share a process, so this node reads frames
from the simulator over a loopback TCP link and publishes:

    /camera/color/image_raw        sensor_msgs/Image        rgb8
    /camera/color/camera_info      sensor_msgs/CameraInfo
    /camera/depth/image_raw        sensor_msgs/Image        32FC1 (metres)
    /camera/depth/colorized        sensor_msgs/Image        rgb8 (0-3 m turbo)
    /camera/depth/points           sensor_msgs/PointCloud2  xyz+rgb, camera frame
    /camera/yolo/image             sensor_msgs/Image        RGB with all OBBs
    /camera/yolo/markers           visualization_msgs/MarkerArray (optical XYZ)
    /camera/yolo/detections        std_msgs/String           same-frame JSON

Run it through ``scripts/run_camera_rviz.sh`` (it sources the ROS setup and
starts RViz with ``ros2/rviz/camera.rviz``).
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.config import CAMERA_FOV_Y, CAMERA_RANGE, CAMERA_OFFSET, CAMERA_PITCH

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from PIL import Image as PILImage, ImageDraw

MAGIC = b"MJCAM002"
HEADER = struct.Struct("<8sIdHHIII")
LEGACY_MAGIC = b"MJCAM001"
LEGACY_HEADER = struct.Struct("<8sIdHHII")
COLORS = {'food':(255,185,55),'tool':(70,195,255),
          'medicine':(255,100,145),'instrument':(115,235,140)}

DEPTH_MAX = CAMERA_RANGE

_TURBO = np.array([
    [0.19, 0.07, 0.23], [0.28, 0.30, 0.68], [0.11, 0.55, 0.80],
    [0.15, 0.73, 0.60], [0.55, 0.83, 0.30], [0.95, 0.72, 0.13],
    [0.97, 0.44, 0.10], [0.75, 0.13, 0.07], [0.48, 0.02, 0.02],
], dtype=np.float64)


def colorize_depth(depth: np.ndarray, valid_min: float = 0.05) -> np.ndarray:
    """Map a metric depth image to an 8-bit RGB preview."""
    finite = np.where(np.isfinite(depth) & (depth > valid_min), depth, np.nan)
    normalized = np.clip(np.nan_to_num(finite, nan=DEPTH_MAX) / DEPTH_MAX, 0.0, 1.0)
    stops = np.linspace(0.0, 1.0, len(_TURBO))
    out = np.empty(depth.shape + (3,), dtype=np.uint8)
    for channel in range(3):
        out[..., channel] = (
            np.interp(normalized, stops, _TURBO[:, channel]) * 255.0
        ).astype(np.uint8)
    mask = ~np.isfinite(finite)
    out[mask] = (12, 14, 20)
    return out


def annotated_rgb(rgb, detections):
    """Draw the simulator's detections; this bridge never runs inference."""
    canvas=PILImage.fromarray(rgb)
    draw=ImageDraw.Draw(canvas)
    for detection in detections:
        corners=np.asarray(detection['corners'],dtype=float)
        if corners.shape!=(4,2) or not np.isfinite(corners).all():
            continue
        category=detection['category']
        color=COLORS.get(category,(255,255,255))
        points=[tuple(point) for point in corners]
        draw.line(points+[points[0]],fill=color,width=3)
        x,y=np.maximum(corners.min(axis=0),0)
        label=f"{category} {detection['confidence']:.2f}"
        draw.text((x,max(0,y-13)),label,fill=color,stroke_width=1,stroke_fill=(0,0,0))
    return np.asarray(canvas)


class CameraBridge(Node):
    def __init__(self, host: str, port: int, frame_id: str) -> None:
        super().__init__("robocon_camera_bridge")
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.frame_id = frame_id
        self.width = None
        self.height = None
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        self.frames = 0
        self.rate = 0.0
        self._rate_t = time.monotonic()

        self.color_pub = self.create_publisher(Image, "/camera/color/image_raw", qos)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/color/camera_info", qos)
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", qos)
        self.preview_pub = self.create_publisher(Image, "/camera/depth/colorized", qos)
        self.points_pub = self.create_publisher(PointCloud2, "/camera/depth/points", qos)
        self.yolo_pub = self.create_publisher(Image, "/camera/yolo/image", qos)
        self.markers_pub = self.create_publisher(MarkerArray, "/camera/yolo/markers", qos)
        self.detections_pub = self.create_publisher(String, "/camera/yolo/detections", qos)
        # Fixed installation only; never publish a simulated world pose.
        static_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_tf=StaticTransformBroadcaster(self,qos=static_qos)
        calibration=TransformStamped()
        calibration.header.stamp=self.get_clock().now().to_msg()
        calibration.header.frame_id='camera_link'
        calibration.child_frame_id=frame_id
        rotation=calibration.transform.rotation
        rotation.x,rotation.y,rotation.z,rotation.w=-.5,.5,-.5,.5
        installation=TransformStamped()
        installation.header.stamp=calibration.header.stamp
        installation.header.frame_id='base_link'
        installation.child_frame_id='camera_link'
        translation=installation.transform.translation
        translation.x,translation.y,translation.z=CAMERA_OFFSET
        installation.transform.rotation.y=math.sin(CAMERA_PITCH/2)
        installation.transform.rotation.w=math.cos(CAMERA_PITCH/2)
        self.static_tf.sendTransform([installation,calibration])

        self._socket = None
        self._host = host
        self._port = int(port)
        self._connect()

    # ------------------------------------------------------------------ link
    def _connect(self) -> None:
        while rclpy.ok():
            try:
                sock = socket.create_connection((self._host, self._port), timeout=1.0)
                sock.settimeout(2.0)
                self._socket = sock
                self.get_logger().info(f"connected to simulator camera at {self._host}:{self._port}")
                return
            except OSError:
                self.get_logger().warn(
                    f"waiting for simulator camera on {self._host}:{self._port} "
                    "(start ./run_sim.sh --ros-camera)",
                    throttle_duration_sec=5.0,
                )
                time.sleep(0.5)

    def _read_frame(self):
        magic = self._recv_exact(8)
        if magic is None:
            return None
        if magic not in (MAGIC,LEGACY_MAGIC):
            raise RuntimeError("camera stream protocol mismatch")
        header=HEADER if magic==MAGIC else LEGACY_HEADER
        rest=self._recv_exact(header.size-8)
        if rest is None:
            return None
        fields=header.unpack(magic+rest)
        _,seq,stamp,width,height,colour_len,depth_len=fields[:7]
        metadata_len=fields[7] if magic==MAGIC else 0
        if not (0<width<=4096 and 0<height<=4096 and colour_len==width*height*3
                and depth_len==width*height*4 and metadata_len<=1_000_000):
            raise RuntimeError('invalid camera frame dimensions or payload lengths')
        colour = self._recv_exact(colour_len)
        depth = self._recv_exact(depth_len)
        metadata=self._recv_exact(metadata_len)
        if colour is None or depth is None or metadata is None:
            return None
        rgb = np.frombuffer(colour, dtype=np.uint8).reshape(height, width, 3)
        depth_m = np.frombuffer(depth, dtype=np.float32).reshape(height, width)
        metadata=(json.loads(metadata) if metadata_len else
                  dict(frame=seq,source_stamp=stamp,source='legacy_rgbd',detections=[]))
        if metadata.get('frame')!=seq or metadata.get('source_stamp')!=stamp:
            raise RuntimeError('camera detection metadata/frame mismatch')
        return stamp, rgb, depth_m, metadata

    def _recv_exact(self, size: int):
        buffer = bytearray(size)
        view = memoryview(buffer)
        filled = 0
        while filled < size:
            try:
                chunk = self._socket.recv(size - filled)
            except socket.timeout:
                return None
            except OSError:
                return None
            if not chunk:
                return None
            view[filled:filled + len(chunk)] = chunk
            filled += len(chunk)
        return bytes(buffer)

    # -------------------------------------------------------------- publishing
    def _prepare_intrinsics(self, width: int, height: int) -> None:
        if self.width == width and self.height == height:
            return
        self.width, self.height = width, height
        self.cx = (width - 1) * 0.5
        self.cy = (height - 1) * 0.5
        # Match the square-pixel MuJoCo RGB-D renderer; depth is axial Z.
        self.fx = self.fy = height / (2 * math.tan(CAMERA_FOV_Y * 0.5))

    def _stamp(self, stamp: float):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.frame_id
        return header

    def publish(self, stamp: float, rgb: np.ndarray, depth: np.ndarray, metadata: dict) -> None:
        height, width = depth.shape
        self._prepare_intrinsics(width, height)
        header = self._stamp(stamp)

        image = Image()
        image.header = header
        image.height, image.width = height, width
        image.encoding = "rgb8"
        image.is_bigendian = 0
        image.step = width * 3
        image.data = rgb.tobytes()
        self.color_pub.publish(image)
        overlay = Image()
        overlay.header=header
        overlay.height,overlay.width=height,width
        overlay.encoding='rgb8'
        overlay.is_bigendian=0
        overlay.step=width*3
        overlay.data=annotated_rgb(rgb,metadata['detections']).tobytes()
        self.yolo_pub.publish(overlay)
        self._publish_detections(header,metadata)

        info = CameraInfo()
        info.header = header
        info.width, info.height = width, height
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0, 0.0, self.fy, self.cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)

        depth_msg = Image()
        depth_msg.header = header
        depth_msg.height, depth_msg.width = height, width
        depth_msg.encoding = "32FC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = width * 4
        depth_msg.data = np.ascontiguousarray(depth, dtype=np.float32).tobytes()
        self.depth_pub.publish(depth_msg)

        preview = Image()
        preview.header = header
        preview.height, preview.width = height, width
        preview.encoding = "rgb8"
        preview.is_bigendian = 0
        preview.step = width * 3
        preview.data = colorize_depth(depth).tobytes()
        self.preview_pub.publish(preview)

        self._publish_cloud(header, rgb, depth)

        self.frames += 1
        now = time.monotonic()
        if now - self._rate_t >= 1.0:
            self.rate = self.frames / (now - self._rate_t)
            self.frames = 0
            self._rate_t = now
            self.get_logger().info(
                f"camera {width}x{height} @ {self.rate:.1f} Hz · depth points",
                throttle_duration_sec=1.0,
            )

    def clear_markers(self, header=None):
        if not rclpy.ok():
            return
        try:
            marker=Marker()
            marker.header=header if header is not None else self._stamp(0.)
            marker.action=Marker.DELETEALL
            self.markers_pub.publish(MarkerArray(markers=[marker]))
        except RCLError:
            # SIGINT can invalidate the context after the initial ok() check.
            # Genuine publication failures with a live context still surface.
            if rclpy.ok():
                raise

    def _publish_detections(self,header,metadata):
        # Clear every frame, and give new markers a wall-clock lifetime so a
        # dead bridge cannot leave stale detections visible in RViz.
        clear=Marker();clear.header=header;clear.action=Marker.DELETEALL
        markers=[clear]
        for detection in metadata['detections']:
            xyz=detection.get('optical_xyz')
            if xyz is None or np.asarray(xyz).shape!=(3,) or not np.isfinite(xyz).all() or xyz[2]<=0:
                continue
            color=COLORS.get(detection['category'],(255,255,255))
            for kind in (Marker.SPHERE,Marker.TEXT_VIEW_FACING):
                marker=Marker()
                marker.header=header;marker.ns='yolo_optical';marker.id=len(markers)
                marker.action=Marker.ADD;marker.type=kind
                marker.pose.position.x=float(xyz[0]);marker.pose.position.y=float(xyz[1])
                marker.pose.position.z=float(xyz[2]);marker.pose.orientation.w=1.
                marker.color.r,marker.color.g,marker.color.b=[c/255. for c in color]
                marker.color.a=1.
                marker.lifetime=Duration(sec=2)
                if kind==Marker.SPHERE:
                    marker.scale.x=marker.scale.y=marker.scale.z=.055
                else:
                    marker.pose.position.y-=.07
                    marker.scale.z=.065
                    marker.text=f"{detection['category']} {detection['confidence']:.2f}"
                markers.append(marker)
        self.markers_pub.publish(MarkerArray(markers=markers))
        payload=dict(metadata,frame_id=self.frame_id,
                     ros_stamp=dict(sec=header.stamp.sec,nanosec=header.stamp.nanosec))
        self.detections_pub.publish(String(data=json.dumps(payload,allow_nan=False)))

    def _publish_cloud(self, header, rgb: np.ndarray, depth: np.ndarray) -> None:
        height, width = depth.shape
        gallery, grid = np.mgrid[0:height, 0:width]
        z = depth.astype(np.float64)
        finite = np.isfinite(z) & (z > 0.05)
        if not finite.any():
            return
        x = (grid - self.cx) / self.fx * z
        y = (gallery - self.cy) / self.fy * z
        points = np.stack([x[finite], y[finite], z[finite]], axis=1)
        colours = rgb[finite].astype(np.uint32)
        # xyz + packed rgb, 16 bytes per point.
        packed = np.empty(len(points), dtype=[("x", "<f4"), ("y", "<f4"),
                                              ("z", "<f4"), ("rgb", "<f4")])
        packed["x"], packed["y"], packed["z"] = points[:, 0], points[:, 1], points[:, 2]
        packed["rgb"] = (
            colours[:, 0] << 16 | colours[:, 1] << 8 | colours[:, 2]
        ).view(np.float32)

        cloud = PointCloud2()
        cloud.header = header
        cloud.height, cloud.width = 1, len(points)
        cloud.is_bigendian = False
        cloud.is_dense = True
        cloud.point_step = 16
        cloud.row_step = 16 * len(points)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.data = packed.tobytes()
        self.points_pub.publish(cloud)


def _close_bridge(node):
    """Release all resources even if an earlier cleanup operation fails."""
    try:
        if node is not None:
            try:
                node.clear_markers()
            finally:
                try:
                    if node._socket is not None:
                        try:
                            node._socket.close()
                        except OSError:
                            pass
                finally:
                    node.destroy_node()
    finally:
        # try_shutdown handles a context already shut down by the signal handler.
        rclpy.try_shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--frame", default="camera_optical_frame")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = None
    try:
        node = CameraBridge(args.host, args.port, args.frame)
        while rclpy.ok():
            frame = node._read_frame()
            if frame is None:
                if node._socket is None:
                    break
                node.get_logger().warn(
                    "camera stream lost, reconnecting", throttle_duration_sec=2.0
                )
                node.clear_markers()
                try:
                    node._socket.close()
                except OSError:
                    pass
                node._socket = None
                node._connect()
                continue
            node.publish(*frame)
            rclpy.spin_once(node, timeout_sec=0.0)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        _close_bridge(node)
    return 0


if __name__ == "__main__":
    sys.exit(main())
