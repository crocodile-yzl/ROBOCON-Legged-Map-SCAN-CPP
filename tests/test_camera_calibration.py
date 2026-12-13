"""One calibration must drive rendering, the visible pod, and ROS intrinsics/TF."""
import math
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from sim import config
from sim import perception


class CameraCalibrationTests(unittest.TestCase):
    def test_front_mount_is_single_pure_config_source(self):
        self.assertGreater(config.CAMERA_OFFSET[0],.191)
        self.assertLess(config.CAMERA_PITCH,math.radians(21))
        self.assertEqual(perception.CAMERA_OFFSET,config.CAMERA_OFFSET)
        self.assertEqual(perception.CAMERA_PITCH,config.CAMERA_PITCH)
        fx,fy,cx,cy=perception.camera_intrinsics()
        self.assertEqual(fx,fy)
        self.assertAlmostEqual(2*math.atan(config.CAMERA_WIDTH/(2*fx)),config.CAMERA_FOV_X)

    def test_pod_is_behind_optical_center_and_has_matching_pitch(self):
        import mujoco
        model=mujoco.MjModel.from_xml_path(str(config.SCENE))
        pod=model.geom('perception_camera_geom').id
        pos=model.geom_pos[pod]
        q=model.geom_quat[pod]
        forward=perception._quat_rotate(q,[1.,0.,0.])
        expected=np.array([math.cos(config.CAMERA_PITCH),0.,-math.sin(config.CAMERA_PITCH)])
        np.testing.assert_allclose(forward,expected,atol=1e-9)
        camera=np.array(config.CAMERA_OFFSET)
        delta=camera-pos
        self.assertGreater(delta@forward,model.geom_size[pod,0])
        np.testing.assert_allclose(delta-(delta@forward)*forward,0.,atol=1e-9)
        self.assertEqual(model.geom_bodyid[pod],model.body('base_link').id)

if __name__=='__main__':unittest.main()
