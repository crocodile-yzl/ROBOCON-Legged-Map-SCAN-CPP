"""Return keeps navigation XY while a new pickup earns fresh authorization."""
from dataclasses import replace
from types import SimpleNamespace as NS
import math
import unittest
from unittest.mock import patch

import numpy as np

from sim.config import VISION_MAX_AGE
from sim.mission import ReturnToPickupTask, PickTask, TaskState
from sim.perception import DepthBoxDetector, optical_cloud, PerceptionWorld
from test_known_boxes_debug import detection, world
from test_landmark_localization import measurement
import test_landmark_localization as landmark_tests


class PickupAnchorResetTests(unittest.TestCase):
    def navigation_world(self):
        w, boxes, _ = world()
        raw = np.array([9.6, -1.2, .1])
        w.prepare_estimate(raw, 1., 1., 'localizer')
        anchored = raw + [.2, -.1, 0.]
        identity = ('place_patch_rgbd', 'medicine', 23)
        self.assertTrue(w.alignment.adopt_navigation_xy(
            raw, 1., 1., w.alignment.context, anchored, identity))
        w.last_scan_time = 1.
        w.pose_source = 'localizer'
        w.estimator_valid = True
        w.estimated_pose = w.context_pose = anchored.copy()
        return w, boxes[0], raw, anchored, identity

    def test_freeze_keeps_fresh_same_context_navigation_xy_and_provenance(self):
        w, box, raw, anchored, identity = self.navigation_world()
        revision = w.alignment.revision
        self.assertTrue(w.freeze_landmark(box))
        self.assertTrue(w.alignment.valid)
        corrected, height = w.alignment.corrected(raw, 1., 1., w.alignment.context)
        np.testing.assert_allclose(corrected, anchored, atol=1e-12)
        self.assertEqual(height, .26)
        self.assertEqual(w.alignment.reason, 'place_patch_rgbd')
        self.assertEqual(w.alignment.navigation_anchor_identity, identity)
        self.assertEqual(w.alignment.revision, revision + 1)

    def test_navigation_retention_clears_old_box_permission_and_frame_history(self):
        w, box, _, _, _ = self.navigation_world()
        old = replace(measurement(17, 1.), context=w.alignment.context)
        w.alignment.accepted = old
        w.alignment.pending = old
        w.alignment.large_pending = True
        w.alignment.last_frame = old.frame_id
        w.alignment.last_stamp = old.stamp
        w.landmark_evidence = old
        self.assertTrue(w.freeze_landmark(box))
        self.assertTrue(w.alignment.valid)
        self.assertIsNone(w.alignment.accepted)
        self.assertIsNone(w.alignment.pending)
        self.assertFalse(w.alignment.large_pending)
        self.assertEqual(w.alignment.last_frame, -1)
        self.assertEqual(w.alignment.last_stamp, -1.)
        self.assertIsNone(w.landmark_evidence)
        self.assertFalse(w.alignment.authorized(box.index, 1., old))

    def test_stale_raw_or_invalid_alignment_is_not_revived(self):
        for invalid in ('stale', 'invalid', 'source', 'generation', 'epoch'):
            with self.subTest(invalid=invalid):
                w, box, _, _, _ = self.navigation_world()
                if invalid == 'stale':
                    w.last_scan_time = 1. + VISION_MAX_AGE + .001
                elif invalid == 'invalid':
                    w.alignment.valid = False
                else:
                    source = 'glim' if invalid == 'source' else 'localizer'
                    generation = 1 if invalid == 'generation' else 0
                    if invalid == 'epoch':
                        w.epoch += 1
                    w.prepare_estimate(w.raw_pose, 1., 1., source, generation)
                self.assertTrue(w.freeze_landmark(box))
                self.assertFalse(w.alignment.valid)
                np.testing.assert_array_equal(w.alignment.offset, np.zeros(3))
                self.assertIsNone(w.alignment.accepted)

    def test_first_unanchored_freeze_remains_unanchored(self):
        w, boxes, _ = world()
        self.assertTrue(w.freeze_landmark(boxes[0]))
        self.assertFalse(w.alignment.valid)
        self.assertFalse(w.alignment.authorized(boxes[0].index, 1.))

    def test_freeze_uses_live_sensor_clock_when_raw_pose_is_newer_than_camera(self):
        w,box,raw,anchored,_=self.navigation_world()
        w.last_scan_time=.98
        self.assertTrue(w.freeze_landmark(box,now=1.02))
        self.assertTrue(w.alignment.valid)
        corrected,_=w.alignment.corrected(raw,1.,1.02,w.alignment.context)
        np.testing.assert_allclose(corrected,anchored,atol=1e-12)
        self.assertIsNone(w.alignment.accepted)

    def test_live_freeze_clock_does_not_accept_future_or_stale_raw_pose(self):
        for now in (.99,1.+VISION_MAX_AGE+.001):
            with self.subTest(now=now):
                w,box,_,_,_=self.navigation_world()
                self.assertTrue(w.freeze_landmark(box,now=now))
                self.assertFalse(w.alignment.valid)
                np.testing.assert_array_equal(w.alignment.offset,np.zeros(3))

    def test_original_orient_passes_live_clock_and_keeps_new_camera_boundary(self):
        w,box,_,_,_=self.navigation_world();w.last_scan_time=.98
        task=landmark_tests.LandmarkTests().terminal_task('orient',1.02)
        task.m.perception=w;task.cargo=box
        task.heading_elapsed=0.;task.heading_context=None
        np.testing.assert_array_equal(task.tick(.02),0)
        self.assertEqual(task.t.state,'acquire')
        self.assertTrue(w.alignment.valid)
        self.assertEqual(task.orientation_stamp,1.02)
        self.assertEqual(task.orientation_frame,w.detector.frame_id)
        np.testing.assert_array_equal(task.tick(.02),0)
        self.assertEqual(task.t.state,'acquire')
        self.assertIsNone(w.alignment.accepted)

    def test_new_pick_still_requires_two_distinct_new_depth_frames(self):
        w, box, raw, _, _ = self.navigation_world()
        self.assertTrue(w.freeze_landmark(box))
        w.calibration_after_frame = 2
        w.calibration_after_stamp = 1.
        w.alignment_allow_commit = True
        for frame, stamp in ((2, 1.), (3, 1.2), (3, 1.2)):
            w.ingest([detection(frame, stamp)], raw, stamp, 'localizer')
            self.assertFalse(w.alignment.authorized(box.index, stamp))
        w.ingest([detection(4, 1.4)], raw, 1.4, 'localizer')
        self.assertTrue(w.alignment.authorized(box.index, 1.4))


class ReturnCommandSweepTests(unittest.TestCase):
    def task(self, free_pose=lambda *_: True, cargo=()):
        task = ReturnToPickupTask.__new__(ReturnToPickupTask)
        task.m = NS(planner=NS(free_pose=free_pose))
        task.cargo_obstacles = cargo
        return task

    def test_checks_interior_static_obstacle_even_with_free_endpoints(self):
        task = self.task(lambda x, y, yaw: not .069 <= x <= .071)
        self.assertFalse(task._command_safe([0., 0., 0.], [.5, 0., 0.]))

    def test_checks_interior_cargo_and_current_pose_including_zero_command(self):
        task = self.task(cargo=((.07, 0., .003),))
        self.assertFalse(task._command_safe([0., 0., 0.], [.5, 0., 0.]))
        task = self.task(cargo=((0., 0., .40),))
        self.assertFalse(task._command_safe([0., 0., 0.], [0., 0., 0.]))

    def test_sweep_uses_current_yaw_and_integrates_simultaneous_rotation(self):
        visited = []
        task = self.task(lambda x, y, yaw: visited.append((x, y, yaw)) or True)
        pose = [2., -1., math.pi / 2]
        self.assertTrue(task._command_safe(pose, [.3, -.2, .5]))
        self.assertEqual(len(visited), 16)
        np.testing.assert_allclose(visited[0], pose, atol=1e-12)
        angle = pose[2] + .5 * .3
        expected = [
            pose[0] + (.3 * (math.sin(angle) - math.sin(pose[2]))
                       - .2 * (math.cos(angle) - math.cos(pose[2]))) / .5,
            pose[1] + (.3 * (math.cos(pose[2]) - math.cos(angle))
                       - .2 * (math.sin(angle) - math.sin(pose[2]))) / .5,
            angle,
        ]
        np.testing.assert_allclose(visited[-1], expected, atol=1e-12)
        np.testing.assert_allclose(np.diff(np.asarray(visited)[:, 2]), .01, atol=1e-12)

    def test_nonfinite_emitted_command_is_rejected(self):
        task = self.task()
        for command in ([np.nan, 0., 0.], [0., np.inf, 0.], [0., 0., -np.inf]):
            self.assertFalse(task._command_safe([0., 0., 0.], command))

    def test_direct_stage_checks_dense_interior_and_keeps_execution_samples(self):
        visited=[]
        task=self.task(lambda x,y,yaw: visited.append((x,y,yaw)) or True)
        task.heading_reference=.3
        points=task._direct_stage((0.,0.),(.101,0.))
        self.assertEqual(len(points),7)
        self.assertLessEqual(max(math.dist(a,b) for a,b in zip(points,points[1:])),.02)
        self.assertEqual(points[0],(0.,0.));self.assertEqual(points[-1],(.101,0.))
        self.assertEqual(len(visited),len(points))
        task.m.planner.free_pose=lambda x,y,yaw:not .049<x<.052
        self.assertIsNone(task._direct_stage((0.,0.),(.101,0.)))
        task.m.planner.free_pose=lambda *_:True
        task.cargo_obstacles=((.0505,0.,.002),)
        self.assertIsNone(task._direct_stage((0.,0.),(.101,0.)))

    def test_direct_stage_accepts_xy_or_pose_endpoints_and_rejects_invalid_inputs(self):
        task=self.task();task.heading_reference=.3
        expected=task._direct_stage((0.,0.),(.101,0.))
        with self.subTest(valid_pose_endpoints=True):
            self.assertEqual(task._direct_stage((0.,0.,.8),(.101,0.,-.4)),expected)
        for start,goal in ((None,(0.,0.)),(0.,(0.,0.)),((0.,),(0.,0.)),
                           ((0.,0.,0.,0.),(0.,0.)),([[0.,0.]],(0.,0.)),
                           ((np.nan,0.),(0.,0.)),((0.,0.),(np.inf,0.)),
                           ((0.,0.,np.nan),(0.,0.)),(('invalid',0.),(0.,0.))):
            with self.subTest(start=start,goal=goal):
                self.assertIsNone(task._direct_stage(start,goal))
        for heading in (np.nan,np.inf,[.3],None):
            with self.subTest(heading=heading):
                task.heading_reference=heading
                self.assertIsNone(task._direct_stage((0.,0.),(.101,0.)))


class ObservationEntryTests(unittest.TestCase):
    def test_staged_pick_retains_preflight_failure_and_original_orient_entry(self):
        mission=NS(cargo=NS(cargo=[NS(index=0)]),planner=NS())
        for staged,failed,expected in ((True,False,'orient'),(True,True,'failed'),(False,False,'idle')):
            def preflight(task):
                if failed:task.t.state='failed'
            with patch.object(PickTask,'_compute_approach',preflight):
                task=PickTask(mission,0,observation_staged=staged)
            self.assertEqual(task.t.state,expected)
            self.assertFalse(hasattr(task,'grasp_snapshot'))
            self.assertFalse(task.truth_grasp_started)


class SupportedDebugIdentityTests(unittest.TestCase):
    def detector(self):
        import mujoco
        detector=DepthBoxDetector.__new__(DepthBoxDetector)
        detector.mujoco=mujoco
        detector._debug_geom_indices={10:4,11:0}
        detector.last_depth=np.full((64,64),1.)
        detector.last_segmentation=np.empty((64,64,2),dtype=int)
        detector.last_segmentation[:]=[10,int(mujoco.mjtObj.mjOBJ_GEOM)]
        return detector

    def test_minimum_support_strict_agreement_and_wrong_type_background(self):
        pixels=np.column_stack((30+np.arange(20)%5,30+np.arange(20)//5))
        for count,bad,kind,expected in ((11,0,-1,None),(12,0,-1,4),(20,1,-1,4),
                                         (20,2,-1,None),(20,2,5,None)):
            with self.subTest(count=count,bad=bad,kind=kind):
                detector=self.detector()
                selected=pixels[:count]
                for u,v in selected[:bad]:
                    detector.last_segmentation[v,u]=[11 if kind==5 else -1,kind]
                det=detection();det.position=np.median(optical_cloud(detector.last_depth)[selected[:,1],selected[:,0]],axis=0)
                det.support_pixels=selected
                before=det.position.copy()
                detector._annotate_debug_identities([det])
                self.assertEqual(det.debug_known_index,expected)
                np.testing.assert_array_equal(det.position,before)

    def test_missing_outside_or_distant_face_samples_reject_and_clear_old_id(self):
        for pixels in (None,np.array([[0,0],[99,0]]),np.array([[.5,0]]),np.zeros((20,2))):
            detector=self.detector();det=detection();det.support_pixels=pixels
            detector._annotate_debug_identities([det])
            self.assertIsNone(det.debug_known_index)

    def test_debug_missing_wrong_retired_and_ambiguous_ids_cannot_authorize(self):
        for case in ('missing','wrong','retired','ambiguous','residual'):
            w,boxes,_=world();raw=measurement().raw_pose
            for frame in (1,2):
                det=detection(frame,frame*.2)
                if case=='missing':det.debug_known_index=None
                if case=='wrong':det.debug_known_index=0
                if case=='retired':boxes[0].deposited_zone='medicine'
                if case=='residual':det.position=det.position+np.array([4.,0.,0.])
                w.ingest([det,replace(det)] if case=='ambiguous' else [det],raw,frame*.2,'localizer')
            self.assertFalse(w.alignment.valid,case)
            self.assertIsNone(w.landmark_evidence,case)

    def test_normal_yolo_ignores_oracle_metadata(self):
        for oracle in (None,0,4):
            w,_,_=world(PerceptionWorld)
            for frame in (1,2):
                det=detection(frame,frame*.2)
                det=replace(det,category='medicine',confidence=.9,source='yolo_obb',
                            category_source='model',geometry_supported=False,debug_known_index=oracle)
                w.ingest([det],measurement().raw_pose,frame*.2,'localizer')
            self.assertTrue(w.alignment.valid)


if __name__ == '__main__':
    unittest.main()
