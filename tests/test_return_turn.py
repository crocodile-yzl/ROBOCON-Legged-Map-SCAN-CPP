"""Mocked return heading stages; no physical simulation or rotation preflight."""
import math
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

from sim.mission import ReturnToPickupTask
from sim.scan_planner import PathPlan


class ReturnTurnTests(unittest.TestCase):
    def mission(self,y=1.4):
        target=NS(index=5,initial=(10.3,-.5,.101),side=0,deposited_zone=None)
        planner=NS(body=NS(radius=.2,offset=.25),stats={'local_blocked':0},
                   free_pose=lambda *_:True)
        planner.map=NS(x0=0.,x1=20.,y0=-3.,y1=3.,bar_aabbs=[
            (np.array([11.45,-2.]),np.array([11.55,-.4])),
            (np.array([11.45,.4]),np.array([11.55,2.]))])
        planner.plan=lambda start,goal,*a,**k:PathPlan([tuple(start[:2]),tuple(goal)],math.dist(start[:2],goal),True)
        p=NS(pose_source='localizer',raw_generation=0,epoch=1,alignment=NS(revision=2),
             estimator_valid=True,raw_stamp=1.,landmarks={5:np.array(target.initial)},positions={})
        return NS(pose=np.array([13.,y,0.]),perception=p,sensor_time=1.,planner=planner,
                  cargo=NS(cargo=[target],carried=[]),arms=NS(arms={-1:NS(mode='stow')}),
                  _current_target=lambda:target),target

    def test_upper_lower_initial_turns_are_pure_yaw_without_translation_stall(self):
        for y,heading in ((1.4,-math.pi/2),(-1.4,math.pi/2),(0.,math.pi)):
            with self.subTest(y=y):
                mission,target=self.mission(y);task=ReturnToPickupTask(mission,target)
                self.assertEqual(task.t.state,'orient_inward')
                self.assertAlmostEqual(task.heading_reference,heading)
                self.assertEqual(task.t.timeout,35.)
                for _ in range(10):
                    command=task.tick(.1)
                    np.testing.assert_array_equal(command[:2],[0.,0.])
                    self.assertLessEqual(abs(command[2]),.551)
                    self.assertEqual(np.sign(command[2]),np.sign((heading+math.pi)%(2*math.pi)-math.pi))
                self.assertFalse(task.follower.stuck)
                self.assertEqual(task.follower._window_time,0.)

    def test_second_turn_occurs_at_central_stage_before_westbound_translation(self):
        mission,target=self.mission();task=ReturnToPickupTask(mission,target)
        mission.pose[2]=task.inward_heading
        np.testing.assert_array_equal(task.tick(.02),0)
        self.assertEqual(task.t.state,'approach')
        mission.pose[:2]=task.follower.plan.points[task.central_turn_index]
        task.follower.index=task.central_turn_index
        np.testing.assert_array_equal(task.tick(.02),0)
        self.assertEqual(task.t.state,'orient_west')
        self.assertEqual(task.heading_reference,math.pi)
        np.testing.assert_array_equal(task.tick(.02)[:2],[0.,0.])
        self.assertFalse(task.west_aligned)
        mission.pose[2]=math.pi
        np.testing.assert_array_equal(task.tick(.02),0)
        self.assertTrue(task.west_aligned)
        self.assertGreater(task.tick(.02)[0],0.)

    def test_planner_uses_execution_heading_for_each_stage_and_crossing_gap(self):
        mission,target=self.mission();headings=[]
        original=mission.planner.plan
        def plan(start,*a,**k):
            headings.append(start[2]);self.assertFalse(k['clear_goal'])
            return original(start,*a,**k)
        mission.planner.plan=plan
        with patch.object(ReturnToPickupTask,'_direct_stage',return_value=None):
            task=ReturnToPickupTask(mission,target)
        self.assertNotEqual(task.t.state,'failed')
        np.testing.assert_allclose(headings,[-math.pi/2,-math.pi/2,math.pi,math.pi,math.pi])
        # Gap .8 admits westward width .4; inward width .9 would reject it.
        self.assertEqual(task.crossing_heading,math.pi)

    def test_turn_reuses_command_veto_and_invalid_context_timeout_fail_zero(self):
        mission,target=self.mission();task=ReturnToPickupTask(mission,target)
        with patch.object(task,'_command_safe',return_value=False) as safety:
            np.testing.assert_array_equal(task.tick(1.),0)
            np.testing.assert_array_equal(task.tick(1.),0)
        self.assertEqual(task.t.state,'failed');self.assertEqual(safety.call_count,2)
        for cause in ('context','stow','timeout'):
            with self.subTest(cause=cause):
                mission,target=self.mission();task=ReturnToPickupTask(mission,target)
                if cause=='context':mission.perception.alignment.revision+=1
                elif cause=='stow':mission.arms.arms[-1].mode='pick'
                else:task.t.elapsed=35.
                np.testing.assert_array_equal(task.tick(.02),0)
                self.assertEqual(task.t.state,'failed')


if __name__=='__main__':
    unittest.main()
