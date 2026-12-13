"""Interior first entry; original workspace/proof/IK remain the exit gates."""
import unittest
from types import SimpleNamespace as NS
import numpy as np
from sim.mission import pick_coordinate_command
from sim.landmark_localization import rotation
from test_landmark_localization import KNOWN,measurement
import test_landmark_localization as previous


class InteriorParkingTests(unittest.TestCase):
    def pose(self,x=.48,y=-.08,yaw=0.):
        return np.array([*(KNOWN[:2]-(rotation(yaw)@np.array([x,y,0.]))[:2]),yaw])

    def task(self,x=.48,y=-.08,acquired=False):
        t=previous.LandmarkTests().terminal_task('align',1.3)
        t.parking_acquired=acquired;t.m.perception.context_pose=self.pose(x,y)
        return t

    def test_broad_workspace_starts_reach_immediately_without_interior_or_settle(self):
        for x,y in ((.501,-.199),(.48,-.18),(.46,-.08),(.50,-.08),(.47,-.09),(.49,-.07)):
            t=self.task(x,y);command=t.tick(.02)
            self.assertEqual(t.t.state,'reach');self.assertTrue(t.parking_acquired)
            np.testing.assert_array_equal(command,0.)
            self.assertEqual(t.settle_poses,[])
            self.assertTrue(t.m.perception.alignment_locked)

    def test_helper_retains_optional_interior_command_for_legacy_callers(self):
        for x,y,axis,sign in ((.50,-.08,0,1),(.46,-.08,0,-1),(.48,-.18,1,-1),(.48,-.055,1,1)):
            c,ready=pick_coordinate_command(KNOWN,self.pose(x,y),.26,-1,acquire_interior=True)
            self.assertFalse(ready);self.assertGreater(sign*c[axis],.1)
            np.testing.assert_array_equal(np.delete(c,axis),0.)

    def test_acquired_workspace_freezes_body_target_against_estimate_drift(self):
        t=self.task();t.tick(.02);center=t.box_center.copy();calls=[]
        t.m.arms.pick_body=lambda side,point:calls.append(point.copy())
        t.m.perception.context_pose=self.pose(.50,-.15)
        np.testing.assert_array_equal(t.tick(.02),0.)
        self.assertEqual(t.t.state,'reach');self.assertEqual(t.settle_poses,[])
        np.testing.assert_array_equal(calls[-1],center)

    def test_workspace_exit_reacquires_interior_and_retains_budget(self):
        t=self.task(acquired=True);t.t.state='settle';t.settle_context=t.m.perception.alignment.context
        t.settle_poses=[(1.2,t.m.perception.context_pose.copy())];t.terminal_budgets={'settle':.5}
        t.m.perception.context_pose=self.pose(.48,-.201)
        c=t.tick(.02);self.assertLess(c[1],-.1)
        self.assertFalse(t.parking_acquired);self.assertEqual(t.t.state,'align');self.assertEqual(t.settle_poses,[])
        self.assertAlmostEqual(t.terminal_budgets['settle'],.52)

    def test_invalid_proof_and_estimate_clear_acquisition_without_motion(self):
        for reason in ('proof','estimate'):
            t=self.task(acquired=True)
            if reason=='proof':t.m.sensor_time=2.1;t.m.perception.raw_stamp=2.1
            else:t.m.perception.estimator_valid=False
            np.testing.assert_array_equal(t.tick(.02),0.)
            self.assertFalse(t.parking_acquired)
            self.assertEqual(t.t.state,'calibrate' if reason=='proof' else 'orient')

    def test_original_contact_hover_ik_remains_required(self):
        t=self.task();t.m.arms.body_path_feasible=lambda *args:False
        np.testing.assert_array_equal(t.tick(.02),0.)
        self.assertEqual(t.t.state,'failed');self.assertFalse(t.parking_acquired)

    def test_replan_requires_new_interior_acquisition(self):
        t=self.task(acquired=True)
        t._candidate_approaches=lambda:[(-1,(1.,2.),0.)];t._obstacles=lambda:[]
        t.m.category=lambda c:'food';t.m.planner=NS(plan=lambda *a,**k:NS(ok=True,points=[(0.,0.),(1.,2.)],length=1.))
        t.follower=NS(set=lambda p:None);t.m.pose=np.zeros(3);t.primary_side=-1
        self.assertIsNotNone(t._plan_best(t.m.pose));self.assertFalse(t.parking_acquired)

    def test_yaw_gate_and_original_workspace_strict_bounds_are_preserved(self):
        for yaw in (.12,.15,-.15):
            c,ready=pick_coordinate_command(KNOWN,self.pose(yaw=yaw),.26,-1,acquire_interior=True)
            self.assertFalse(ready);self.assertNotEqual(c[2],0.)
        for x in (.455,.505):
            c,ready=pick_coordinate_command(np.array([x,-.08,.101]),np.zeros(3),.26,-1)
            self.assertFalse(ready)


if __name__=='__main__':unittest.main()
