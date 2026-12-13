"""Camera frame exporter for the RViz bridge.

The simulator runs in the project's Conda environment (Python 3.12, MuJoCo),
while ROS 2 Humble is built against the system Python 3.10.  A single CPython
process therefore cannot own both.  ``CameraStreamer`` is the sim-side half
of a tiny TCP link: it pushes the synthetic depth camera's colour image and
axial depth image to ``ros2/camera_bridge.py``, which republishes them as ordinary
``sensor_msgs`` in RViz.

Wire format (little endian, one frame per message)::

    <8s magic "MJCAM002" | uint32 seq | float64 stamp | uint16 width
     uint16 height | uint32 colour_len | uint32 depth_len | uint32 metadata_len>
    colour : width*height*3 uint8  (RGB, row major)
    depth  : width*height*4 float32 (axial metres, NaN outside camera range)
    metadata : UTF-8 JSON (all model OBBs and optional optical XYZ, same frame)

The ROS bridge also accepts MJCAM001 (no metadata); old bridges must be updated.
"""
from __future__ import annotations

import socket
import json
import struct
import threading
import time

import numpy as np

MAGIC = b"MJCAM002"
HEADER = struct.Struct("<8sIdHHIII")


class CameraStreamer:
    """Publish the latest camera frame to every connected bridge."""

    def __init__(self, host: str = "127.0.0.1", port: int = 8765) -> None:
        self.host = host
        self.port = int(port)
        self._server: socket.socket | None = None
        self._clients: list[socket.socket] = []
        self._lock = threading.Lock()
        self._frame = None
        self._seq = 0
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.frames_sent = 0

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((self.host, self.port))
        server.listen(4)
        server.settimeout(0.5)
        self._server = server
        thread = threading.Thread(target=self._accept_loop, name="ros-camera", daemon=True)
        thread.start()
        self._threads.append(thread)

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            for client in self._clients:
                try:
                    client.close()
                except OSError:
                    pass
            self._clients.clear()
        if self._server is not None:
            try:
                self._server.close()
            except OSError:
                pass
            self._server = None

    # ------------------------------------------------------------------ frames
    def push(self, rgb: np.ndarray, depth: np.ndarray, stamp: float,
             obbs=(), camera_detections=()) -> None:
        """Hand one frame to the sender thread; never blocks the control loop."""
        if rgb is None or depth is None:
            return
        rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
        depth = np.ascontiguousarray(depth, dtype=np.float32)
        if rgb.ndim != 3 or rgb.shape[2] != 3 or depth.shape != rgb.shape[:2]:
            return
        invalid = depth <= 0.0
        if invalid.any():
            depth = depth.copy()
            depth[invalid] = np.nan
        # Freeze pixels and their detector outputs together on the capture
        # thread. The sender never reads mutable perception state.
        positions={id(det.obb):det.position for det in camera_detections}
        detections=[]
        for box in obbs:
            xyz=positions.get(id(box))
            detections.append(dict(category=box.category,confidence=float(box.confidence),
                                   corners=box.corners().tolist(),
                                   center=[float(box.cx),float(box.cy)],
                                   optical_xyz=(np.asarray(xyz).tolist() if xyz is not None
                                                and np.isfinite(xyz).all() else None)))
        with self._lock:
            # Only the newest frame matters; an old one is dropped instead of
            # queuing, so a slow bridge can never lag the physics.
            self._seq += 1
            metadata=json.dumps(dict(frame=self._seq,source_stamp=float(stamp),
                                     source='sim_rgbd_yolo_obb',detections=detections),
                                allow_nan=False,separators=(',',':')).encode('utf-8')
            self._frame = (
                self._seq, rgb.tobytes(), depth.tobytes(),
                rgb.shape[1], rgb.shape[0], float(stamp), metadata,
            )

    # ------------------------------------------------------------------ threads
    def _accept_loop(self) -> None:
        while not self._stop.is_set() and self._server is not None:
            try:
                client, _ = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            client.settimeout(0.4)
            with self._lock:
                self._clients.append(client)
            thread = threading.Thread(
                target=self._client_loop, args=(client,), name="ros-camera-client", daemon=True
            )
            thread.start()
            self._threads.append(thread)

    def _client_loop(self, client: socket.socket) -> None:
        last_seq = -1
        while not self._stop.is_set():
            with self._lock:
                frame = self._frame
            if frame is None:
                time.sleep(0.01)
                continue
            seq, colour, depth_bytes, width, height, stamp, metadata = frame
            if seq == last_seq:
                time.sleep(0.01)
                continue
            header = HEADER.pack(MAGIC, seq, stamp, width, height, len(colour), len(depth_bytes),len(metadata))
            try:
                client.sendall(header + colour + depth_bytes + metadata)
            except (OSError, socket.timeout):
                break
            last_seq = seq
            with self._lock:
                self.frames_sent += 1
        with self._lock:
            if client in self._clients:
                self._clients.remove(client)
        try:
            client.close()
        except OSError:
            pass

    # ------------------------------------------------------------------ status
    def status(self) -> dict:
        with self._lock:
            return {
                "endpoint": f"tcp://{self.host}:{self.port}",
                "clients": len(self._clients),
                "frames": self.frames_sent,
            }
