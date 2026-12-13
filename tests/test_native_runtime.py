"""Native arbitration preserves stop, clipping and actuator/sensor ordering."""
from types import SimpleNamespace as NS
import unittest

import numpy as np

from sim._native import native
from sim.config import CMD_LIMITS
from sim.mission import DeliverTask, PickTask, ReturnToPickupTask


class NativeRuntimeTests(unittest.TestCase):
    def simulator(self, mode="logistics", started=True):
        events = []
        command = np.array([3., -2., 4.], dtype=np.float32)
        def step(*_):
            events.append("mission")
            return command.copy()
        def infer(value, post_step=None):
            events.append(("physics", value.copy()))
            if post_step is not None:
                post_step()
        sim = NS(mode=mode, started=started, tour=None,
                 mission=NS(task=None, debug_arm_truth=False, step=step, pose=np.zeros(3)),
                 robot=NS(pose=lambda: (np.zeros(3), np.array([1., 0., 0., 0.]), 0.), infer_step=infer),
                 arms=NS(step=lambda *_: events.append("arms")),
                 _capture_slam_sensors=lambda: events.append("sensor"),
                 _manual_command=lambda: command.copy())
        return sim, events, command

    def test_native_commands_clip_after_telemetry_and_keep_actuation_order(self):
        sim, events, requested = self.simulator()
        emitted = native.control_step(sim, True, np.zeros(3), .02)
        np.testing.assert_array_equal(sim._last_command, requested)
        np.testing.assert_allclose(emitted, np.clip(requested, -np.asarray(CMD_LIMITS), CMD_LIMITS))
        self.assertEqual(events[0:2], ["mission", "arms"])
        self.assertEqual(events[2][0], "physics")
        self.assertEqual(events[3], "sensor")

    def test_invalid_estimate_and_unstarted_mission_emit_stop(self):
        for valid, started in ((False, True), (True, False)):
            sim, events, _ = self.simulator(started=started)
            np.testing.assert_array_equal(native.control_step(sim, valid, np.zeros(3), .02), np.zeros(3))
            self.assertEqual(events[0], "arms")
            self.assertEqual(events[1][0], "physics")
            self.assertEqual(events[2], "sensor")

    def test_manual_input_remains_available_without_a_navigation_estimate(self):
        sim, events, requested = self.simulator(mode="manual")
        emitted = native.control_step(sim, False, None, .02)
        np.testing.assert_allclose(emitted, np.clip(requested, -np.asarray(CMD_LIMITS), CMD_LIMITS))
        self.assertEqual(events[0], "arms")

    def test_invalid_navigation_calls_native_task_stop_guards(self):
        for cls, state, method in ((PickTask, 'reach', '_fail'),
                                   (DeliverTask, 'lower', '_abort'),
                                   (ReturnToPickupTask, 'return', '_fail')):
            with self.subTest(task=cls.__name__):
                sim, events, _ = self.simulator()
                task = cls.__new__(cls)
                task.t = NS(state=state)
                stopped = []
                setattr(task, method, lambda reason: stopped.append(reason))
                sim.mission.task = task
                emitted = native.control_step(sim, False, None, .02)
                np.testing.assert_array_equal(emitted, np.zeros(3))
                self.assertEqual(len(stopped), 1)
                self.assertIn('导航位姿失效', stopped[0])
                self.assertNotIn('mission', events)

    def test_parked_truth_arm_uses_last_estimated_mission_pose(self):
        sim, events, _ = self.simulator()
        task = PickTask.__new__(PickTask)
        task.t = NS(state='reach')
        task.truth_grasp_started = True
        sim.mission.task = task
        sim.mission.debug_arm_truth = True
        estimated = sim.mission.pose = np.array([9., 1., .2])
        poses = []
        def step(pose, robot, dt):
            poses.append(pose)
            return np.zeros(3, dtype=np.float32)
        sim.mission.step = step
        native.control_step(sim, False, None, .02)
        self.assertEqual(len(poses), 1)
        self.assertIs(poses[0], estimated)
        self.assertEqual(events[0], 'arms')


if __name__ == "__main__":
    unittest.main()
