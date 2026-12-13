"""Explicit world-truth arm control must not replace estimated navigation."""
import unittest
from types import SimpleNamespace as NS

import mujoco
import numpy as np

from sim.arms import ArmController, arm_body_fk, quat_rotate, solve_arm_ik
from sim.config import SCENE
from sim.mission import PickTask, TaskState
import test_landmark_localization as landmark_tests


class ArmTruthTests(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.arms = ArmController(self.model, self.data)
        self.base = np.array([9.8, -1.2, .28])
        self.quat = np.array([1., 0., 0., 0.])
        self.center = np.array([10.26, -1.28, .101])

    def task(self):
        task = PickTask.__new__(PickTask)
        task.cargo = NS(index=4)
        task.side = -1
        task.t = TaskState('pick', state='reach')
        task.m = NS(debug_arm_truth=True, arms=self.arms,
                    cargo=NS(position=lambda _: self.center.copy()),
                    m_robot=NS(pose=lambda: (self.base.copy(), self.quat.copy(), None)))
        return task

    def test_truth_target_ignores_estimated_xyz_and_tracks_box_motion(self):
        task = self.task()
        estimated = np.array([100., -100., 5.])
        self.assertTrue(task._command_pick(estimated))
        arm = self.arms.arms[-1]
        self.assertEqual(arm.target_frame, 'world')
        np.testing.assert_allclose(arm.target_cup, self.center + [0., 0., .1])
        arm.path_index = 1
        self.center += [.003, -.002, .002]
        self.assertTrue(task._command_pick(estimated))
        np.testing.assert_allclose(arm.target_cup, self.center + [0., 0., .1])
        self.assertEqual(arm.path_index, 1)

    def test_actual_base_height_changes_ik_but_not_world_box_top(self):
        task = self.task()
        self.assertTrue(task._command_pick(np.zeros(3)))
        arm = self.arms.arms[-1]
        arm.path_index = 1
        solutions = []
        for height in (.25, .28, .30):
            self.base[2] = height
            self.assertTrue(task._command_pick(np.zeros(3)))
            self.arms.step(.02, self.base, self.quat)
            solutions.append(arm.target_joints.copy())
            world = self.base + quat_rotate(self.quat, arm_body_fk(arm.target_joints, -1))
            np.testing.assert_allclose(world, self.center + [0., 0., .1], atol=1e-10)
        self.assertGreater(np.linalg.norm(solutions[0] - solutions[-1]), .05)

    def test_world_hover_uses_actual_base_orientation_and_arrival_uses_world_site(self):
        self.quat = np.array([np.cos(.03), 0., np.sin(.03), 0.])
        task = self.task()
        self.assertTrue(task._command_pick(np.zeros(3)))
        arm = self.arms.arms[-1]
        root = int(self.model.joint('root').qposadr[0])
        self.data.qpos[root:root + 3] = self.base
        self.data.qpos[root + 3:root + 7] = self.quat
        for i, target in enumerate(arm.path):
            joints = solve_arm_ik(self.base, self.quat, target, -1, arm.limits)
            self.data.qpos[list(arm.qpos_adrs)] = joints
            mujoco.mj_forward(self.model, self.data)
            np.testing.assert_allclose(self.arms.cup_world(-1), target, atol=1e-10)
            if i == 0:
                self.assertFalse(self.arms.is_reached(-1, .006))
                self.arms.step(.02, self.base, self.quat)
                self.assertEqual(arm.path_index, 1)
        self.assertTrue(self.arms.is_reached(-1, .006))

    def test_unreachable_truth_path_rejects_instead_of_clipping(self):
        task = self.task()
        task._fail = lambda reason: setattr(task.t, 'state', 'failed')
        self.center[0] += 1.
        self.assertFalse(task._command_pick(np.zeros(3)))
        self.assertEqual(task.t.state, 'failed')
        self.assertIsNone(self.arms.arms[-1].target_cup)

    def test_normal_mode_does_not_read_true_base_or_box(self):
        task = self.task()
        task.m.debug_arm_truth = False
        def reject(*args):
            self.fail('normal grasp read simulation truth')
        task.m.cargo.position = reject
        task.m.m_robot.pose = reject
        center = np.array([.48, -.08, -.159])
        self.assertTrue(task._command_pick(center))
        self.assertEqual(self.arms.arms[-1].target_frame, 'body')
        np.testing.assert_allclose(self.arms.arms[-1].target_cup, center + [0., 0., .1])

    def test_truth_mode_locks_calibration_and_survives_estimate_loss_after_handoff(self):
        task = landmark_tests.LandmarkTests().terminal_task('settle', 2.1)
        task.m.debug_arm_truth = True
        task.m.cargo.position = lambda _: self.center.copy()
        task.m.m_robot = NS(pose=lambda: (self.base, self.quat, None))
        task.m.arms = self.arms
        p = task.m.perception
        original = p.context_pose.copy()
        p.landmark_evidence = landmark_tests.measurement(8, 2.1, p.context_pose - [.2, -.1, 0.])
        task.settle_context = p.alignment.context
        task.settle_poses = [(1.69, p.context_pose.copy())]
        np.testing.assert_array_equal(task.tick(.02), 0.)
        self.assertEqual(task.t.state, 'reach')
        self.assertTrue(task.truth_grasp_started)
        self.assertTrue(p.alignment_locked)
        self.assertFalse(p.alignment_allow_commit)
        self.assertEqual(self.arms.arms[-1].target_frame, 'world')
        np.testing.assert_array_equal(p.context_pose, original)
        task.tick(.02)
        self.assertEqual(task.t.state, 'reach')
        p.alignment.revision += 1
        p.estimator_valid = False
        p.context_pose = None
        p.raw_stamp = -10.
        task.tick(.02)
        self.assertEqual(task.t.state, 'reach')
        np.testing.assert_allclose(self.arms.arms[-1].target_cup, self.center + [0., 0., .1])

    def ready_task(self, state='align', x=.48, y=-.18):
        task = landmark_tests.LandmarkTests().terminal_task(state, 1.3)
        task.m.debug_arm_truth = True
        task.m.cargo.position = lambda _: self.center.copy()
        task.m.m_robot = NS(pose=lambda: (self.base, self.quat, None))
        task.m.arms = self.arms
        p = task.m.perception
        p.context_pose = np.array([*(p.landmarks[4][:2] - [x, y]), 0.])
        p.estimated_pose = p.context_pose.copy()
        p.landmark_evidence = landmark_tests.measurement(8, 1.3, p.context_pose - [.2, -.1, 0.])
        return task

    def test_original_range_starts_truth_grasp_without_stable_samples_or_interior_parking(self):
        for state in ('calibrate', 'align', 'settle'):
            for x, y in ((.48, -.18), (.50, -.18), (.46, -.18)):
                task = self.ready_task(state, x, y)
                task.parking_acquired = False
                np.testing.assert_array_equal(task.tick(.02), 0.)
                self.assertEqual(task.t.state, 'reach')
                self.assertTrue(task.truth_grasp_started)
                self.assertEqual(task.settle_poses, [])
                self.assertEqual(self.arms.arms[-1].target_frame, 'world')

    def test_handoff_still_requires_initial_calibration_and_original_range(self):
        for reason in ('calibration', 'range'):
            task = self.ready_task(x=.51 if reason == 'range' else .48)
            if reason == 'calibration':
                task.m.perception.alignment.valid = False
            task.tick(.02)
            self.assertNotEqual(task.t.state, 'reach')
            self.assertFalse(getattr(task, 'truth_grasp_started', False))

    def test_handoff_checks_true_path_without_fixed_height_ik_gate(self):
        task = self.ready_task()
        task.m.arms.body_path_feasible = lambda *args: self.fail('truth handoff used nominal body height')
        task.tick(.02)
        self.assertEqual(task.t.state, 'reach')


if __name__ == '__main__':
    unittest.main()
