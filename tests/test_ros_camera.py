"""Camera transport and ROS rendering contract (system ROS Python to run all)."""
import importlib.util
import os
import shutil
import socket
import struct
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch, Mock

import numpy as np
from sim.ros_camera import CameraStreamer
from sim.yolo_detector import OBB

try:
    import rclpy
except ImportError:
    rclpy=None


@unittest.skipUnless(rclpy is not None,'requires a sourced ROS 2 Python environment')
class RosCameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path=Path(__file__).resolve().parents[1]/'ros2/camera_bridge.py'
        spec=importlib.util.spec_from_file_location('camera_bridge',path)
        cls.bridge=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.bridge)
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_real_socket_snapshot_all_obbs_optional_xyz_and_legacy(self):
        stream=CameraStreamer(port=0)
        stream.start()
        sock=socket.create_connection(('127.0.0.1',stream._server.getsockname()[1]))
        sock.settimeout(2.)
        try:
            boxes=[OBB(12.,10.,8.,6.,.3,.91,0),OBB(27.,15.,7.,9.,-.2,.82,1)]
            xyz=np.array([.1,.2,1.])
            detections=[SimpleNamespace(obb=boxes[0],position=xyz)]
            rgb=np.full((24,40,3),17,np.uint8)
            depth=np.ones((24,40),np.float32)
            stream.push(rgb,depth,3.25,boxes,detections)
            rgb[:]=99;depth[:]=9;xyz[:]=42;boxes[0].cx=999
            reader=object.__new__(self.bridge.CameraBridge)
            reader._socket=sock
            stamp,got_rgb,got_depth,metadata=reader._read_frame()
            self.assertEqual(stamp,3.25)
            self.assertTrue((got_rgb==17).all())
            self.assertTrue((got_depth==1).all())
            self.assertEqual(metadata['frame'],1)
            self.assertEqual(len(metadata['detections']),2)
            self.assertEqual(metadata['detections'][0]['center'],[12.,10.])
            self.assertEqual(metadata['detections'][0]['optical_xyz'],[.1,.2,1.])
            self.assertIsNone(metadata['detections'][1]['optical_xyz'])
            overlay=self.bridge.annotated_rgb(got_rgb,metadata['detections'])
            self.assertGreater(np.count_nonzero(overlay!=got_rgb),30)
        finally:
            sock.close();stream.stop()
        # An old sender remains usable, with explicitly absent detections.
        left,right=socket.socketpair()
        try:
            reader._socket=right
            rgb=np.zeros((2,2,3),np.uint8);depth=np.ones((2,2),np.float32)
            left.sendall(struct.pack('<8sIdHHII',b'MJCAM001',4,2.,2,2,12,16)+rgb.tobytes()+depth.tobytes())
            frame=reader._read_frame()
            self.assertEqual(frame[3]['source'],'legacy_rgbd')
            self.assertEqual(frame[3]['detections'],[])
        finally:
            left.close();right.close()

    def test_ros_markers_no_depth_clear_and_cloud_packed_rgb(self):
        with patch.object(self.bridge.CameraBridge,'_connect'):
            node=self.bridge.CameraBridge('127.0.0.1',0,'camera_optical_frame')
        try:
            received={}
            for name in ('color_pub','info_pub','depth_pub','preview_pub','points_pub',
                         'yolo_pub','markers_pub','detections_pub'):
                setattr(node,name,SimpleNamespace(publish=lambda msg,n=name:received.__setitem__(n,msg)))
            boxes=[dict(category='food',confidence=.9,corners=[[1,1],[7,1],[7,7],[1,7]],
                        center=[4,4],optical_xyz=[.2,.3,1.]),
                   dict(category='tool',confidence=.8,corners=[[9,1],[15,1],[15,7],[9,7]],
                        center=[12,4],optical_xyz=None)]
            metadata=dict(frame=9,source_stamp=1.5,source='sim_rgbd_yolo_obb',detections=boxes)
            rgb=np.full((20,20,3),(17,84,201),np.uint8)
            node.publish(1.5,rgb,np.ones((20,20),np.float32),metadata)
            markers=received['markers_pub'].markers
            self.assertEqual(len(markers),3) # DELETEALL, optical point, text
            self.assertEqual(markers[0].action,3)
            self.assertEqual(markers[1].pose.position.y,.3)
            self.assertGreater(markers[1].lifetime.sec,0)
            self.assertEqual(received['yolo_pub'].header,received['color_pub'].header)
            self.assertEqual(received['points_pub'].header,received['color_pub'].header)
            self.assertIn('"source_stamp": 1.5',received['detections_pub'].data)
            packed=struct.unpack_from('<I',received['points_pub'].data,12)[0]
            self.assertEqual(packed,0x1154C9)
            node.publish(1.7,rgb,np.ones((20,20),np.float32),dict(metadata,frame=10,detections=[]))
            self.assertEqual(len(received['markers_pub'].markers),1)
            node.clear_markers()
            self.assertEqual(received['markers_pub'].markers[0].action,3)
        finally:
            node.destroy_node()

    def test_static_optical_convention_is_available_to_late_subscriber(self):
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        from tf2_msgs.msg import TFMessage
        with patch.object(self.bridge.CameraBridge,'_connect'):
            node=self.bridge.CameraBridge('127.0.0.1',0,'test_camera_optical_frame')
        listener=rclpy.create_node('camera_static_tf_contract')
        received=[]
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        listener.create_subscription(TFMessage,'/tf_static',received.append,qos)
        try:
            deadline=time.monotonic()+3.
            transforms=[]
            while time.monotonic()<deadline and not transforms:
                rclpy.spin_once(listener,timeout_sec=.1)
                transforms=[t for msg in received for t in msg.transforms
                            if t.child_frame_id=='test_camera_optical_frame']
            self.assertTrue(transforms,'static TF must reach subscribers created after send')
            tf=transforms[0]
            self.assertEqual(tf.header.frame_id,'camera_link')
            self.assertEqual([tf.transform.translation.x,tf.transform.translation.y,
                              tf.transform.translation.z],[0.,0.,0.])
            q=tf.transform.rotation
            vector=np.array([q.x,q.y,q.z])
            def rotate(point):
                return point+2*q.w*np.cross(vector,point)+2*np.cross(vector,np.cross(vector,point))
            np.testing.assert_allclose(rotate(np.array([0.,0.,1.])),[1.,0.,0.])
            np.testing.assert_allclose(rotate(np.array([1.,0.,0.])),[0.,-1.,0.])
            np.testing.assert_allclose(rotate(np.array([0.,1.,0.])),[0.,0.,-1.])
            installation=[t for msg in received for t in msg.transforms
                          if t.child_frame_id=='camera_link' and t.header.frame_id=='base_link']
            self.assertTrue(installation,'installation TF must arrive with optical convention')
            mount=installation[0].transform
            from sim.config import CAMERA_OFFSET,CAMERA_PITCH,CAMERA_FOV_Y
            np.testing.assert_allclose([mount.translation.x,mount.translation.y,mount.translation.z],CAMERA_OFFSET)
            self.assertAlmostEqual(mount.rotation.y,np.sin(CAMERA_PITCH/2))
            self.assertAlmostEqual(mount.rotation.w,np.cos(CAMERA_PITCH/2))
            node._prepare_intrinsics(640,360)
            self.assertAlmostEqual(node.fx,360/(2*np.tan(CAMERA_FOV_Y/2)))
            self.assertEqual(node.fx,node.fy)
        finally:
            listener.destroy_node();node.destroy_node()

    def test_bridge_sigint_during_connection_wait_exits_cleanly(self):
        self._assert_bridge_sigint(18766,'waiting for simulator camera')

    def test_bridge_sigint_after_connection_exits_cleanly(self):
        stream=CameraStreamer(port=0)
        stream.start()
        try:
            for attempt in range(5):
                with self.subTest(attempt=attempt):
                    self._assert_bridge_sigint(stream._server.getsockname()[1],'connected to simulator camera')
        finally:
            stream.stop()

    def test_shutdown_between_validity_check_and_marker_publish(self):
        from rclpy._rclpy_pybind11 import RCLError
        from std_msgs.msg import Header
        node=object.__new__(self.bridge.CameraBridge)
        node.markers_pub=SimpleNamespace(publish=Mock(side_effect=RCLError('publisher context is invalid')))
        # First check succeeds, but publication races with SIGINT shutdown.
        with patch.object(self.bridge.rclpy,'ok',side_effect=[True,False]):
            node.clear_markers(Header())
        node.markers_pub.publish.assert_called_once()
        with patch.object(self.bridge.rclpy,'ok',return_value=True):
            with self.assertRaises(RCLError):
                node.clear_markers(Header())

    def test_shutdown_race_still_releases_socket_node_and_context(self):
        from rclpy._rclpy_pybind11 import RCLError
        from std_msgs.msg import Header
        node=object.__new__(self.bridge.CameraBridge)
        node._stamp=Mock(return_value=Header())
        node.markers_pub=SimpleNamespace(publish=Mock(side_effect=RCLError('publisher context is invalid')))
        node._socket=Mock()
        node.destroy_node=Mock()
        with patch.object(self.bridge.rclpy,'ok',side_effect=[True,False]), \
             patch.object(self.bridge.rclpy,'try_shutdown') as shutdown:
            self.bridge._close_bridge(node)
        node.markers_pub.publish.assert_called_once()
        node._socket.close.assert_called_once()
        node.destroy_node.assert_called_once()
        shutdown.assert_called_once()
        # A different cleanup failure must not prevent later resources closing.
        node.clear_markers=Mock(side_effect=RuntimeError('unexpected clear failure'))
        node._socket.reset_mock();node.destroy_node.reset_mock()
        with patch.object(self.bridge.rclpy,'try_shutdown') as shutdown:
            with self.assertRaisesRegex(RuntimeError,'unexpected clear failure'):
                self.bridge._close_bridge(node)
        node._socket.close.assert_called_once()
        node.destroy_node.assert_called_once()
        shutdown.assert_called_once()

    def _assert_bridge_sigint(self,port,expected):
        path=Path(__file__).resolve().parents[1]/'ros2/camera_bridge.py'
        ros_python=os.environ.get('ROBOCON_ROS_PYTHON') or shutil.which('python3') or sys.executable
        process=subprocess.Popen([ros_python,str(path),'--port',str(port)],
                                 stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        try:
            # Wait for initialization instead of interrupting Python imports.
            import select
            ready,_,_=select.select([process.stdout],[],[],8.)
            self.assertTrue(ready,'bridge did not initialize')
            first=process.stdout.readline()
            self.assertIn(expected,first)
            process.send_signal(signal.SIGINT)
            output,_=process.communicate(timeout=5.)
            self.assertEqual(process.returncode,0,first+output)
            self.assertNotIn('Traceback',output)
        finally:
            if process.poll() is None:
                process.kill();process.communicate()


if __name__=='__main__':
    unittest.main()
