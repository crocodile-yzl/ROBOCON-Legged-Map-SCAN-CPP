"""Geometry and failure contracts independent of simulator metadata."""
import math
import unittest

import numpy as np

from sim.yolo_detector import OBB, decode, letterbox, rotated_iou
from sim.perception import depth_box_position, camera_intrinsics


def finite_face(depth_value):
    """A complete physical square, rather than an unbounded label-depth plane."""
    v,u=np.mgrid[:360,:640];fx,fy,cx,cy=camera_intrinsics()
    depth=np.full((360,640),3.)
    face=(abs((u-cx)/fx*depth_value)<.1)&(abs((v-cy)/fy*depth_value)<.1)
    depth[face]=depth_value
    return depth


class OBBTests(unittest.TestCase):
    def test_letterbox_rgb_and_scale(self):
        image = np.zeros((360, 640, 3), np.uint8)
        image[:, :, 0] = 255
        tensor, gain, pad = letterbox(image)
        self.assertEqual(tensor.shape, (1, 3, 640, 640))
        self.assertEqual((gain, pad), (1.0, (0, 140)))
        self.assertEqual(tensor[0, 0, 200, 200], 1)
        self.assertEqual(tensor[0, 2, 200, 200], 0)
        self.assertAlmostEqual(float(tensor[0, 0, 0, 0]), 114 / 255)

    def test_decode_angle_per_class_nms_and_inverse_padding(self):
        raw = np.zeros((1, 9, 4), np.float32)
        raw[0, :4] = np.array([[320, 321, 320, 100], [320, 320, 320, 100],
                                     [100, 100, 100, 20], [50, 50, 50, 20]])
        raw[0, 4, :2] = [.9, .8]
        raw[0, 5, 2] = .85
        raw[0, 6, 3] = .1
        raw[0, 8] = math.pi / 4
        boxes = decode(raw, (360, 640), 640, .25, .45)
        self.assertEqual([b.category for b in boxes], ['tool', 'food'])
        self.assertAlmostEqual(boxes[0].cy, 180)
        self.assertAlmostEqual(boxes[0].angle, math.pi / 4, places=6)
        self.assertAlmostEqual(rotated_iou(boxes[0], boxes[0]), 1)
        a = OBB(0, 0, 100, 10, 0, .9, 0)
        b = OBB(0, 0, 100, 10, math.pi / 2, .8, 0)
        self.assertLess(rotated_iou(a, b), .1)

    def test_vertical_label_offsets_into_cube(self):
        depth = finite_face(.9)
        box = OBB(319.5, 179.5, 50, 50, .3, .9, 0)
        pos, count = depth_box_position(box, depth, np.array([0., 0., .1]),
                                       np.array([1., 0., 0.]), np.array([0., -1., 0.]),
                                       np.array([0., 0., 1.]))
        np.testing.assert_allclose(pos, [1., 0., .1], atol=.002)
        self.assertGreater(count, 100)

    def test_invalid_shape_is_error(self):
        with self.assertRaises(ValueError):
            decode(np.zeros((1, 8, 8400)), (360, 640), 640, .25, .45)

    def test_axial_depth_and_world_transform(self):
        # A horizontal box top at z=.2. Camera at z=1 looks straight down.
        rgb_shape = (360, 640)
        depth = finite_face(.8)
        box = OBB(320, 180, 100, 100, 0, .9, 0)
        pos, count = depth_box_position(box, depth, np.array([2., 3., 1.]),
                                       np.array([0., 0., -1.]), np.array([1., 0., 0.]),
                                       np.array([0., 1., 0.]))
        np.testing.assert_allclose(pos, [2., 3., .1], atol=.003)
        self.assertGreater(count, 100)
        depth[:] = np.nan
        self.assertIsNone(depth_box_position(box, depth, np.zeros(3),
                          np.ones(3), np.ones(3), np.ones(3)))

if __name__ == '__main__':
    unittest.main()
