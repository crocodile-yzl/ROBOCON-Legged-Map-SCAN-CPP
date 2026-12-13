"""Actual Simulator._tick regressions for source provenance and reset ordering.

The actual model and physics load; camera frames and the estimator are held
fixed to isolate the context transition from image/model variability.
"""
import unittest
from types import SimpleNamespace
import numpy as np

from sim.app import Simulator, SimState
from sim.config import HOME,ZONE_OBSERVE_STAND_OFFSET,ARM_PLACE_SIDE_OFFSET
from test_visual_sources import synthetic_depth


class AppVisualContextTests(unittest.TestCase):
    def test_queued_small_relocalization_and_nonfinite_glim_recovery(self):
        sim=Simulator(SimState(),SimpleNamespace(nav_source='auto',panels=False))
        sim.load()
        try:
            zx,zy=HOME['food'];pose=np.array([zx-ZONE_OBSERVE_STAND_OFFSET,zy-ARM_PLACE_SIDE_OFFSET,0.])
            sim.localizer.pose=pose.copy();sim.localizer.status='TRACKING'
            sim.localizer.predict=lambda *args:None
            sim.localizer.update=lambda *args:None
            scans=[]
            sim.perception.detector.scan=lambda *args:(scans.append(float(sim.data.time)) or [])
            sim.perception.detector.last_depth=synthetic_depth(pose)
            sim.perception.ingest([],pose,float(sim.data.time),pose_source='localizer')
            self.assertTrue(sim.perception.remember_zone('food',float(sim.data.time)))
            old_epoch=sim.perception.epoch
            sim.started=True;sim.scan_clock=0.;sim.last_scan=0.;sim.perception_clock=0.
            reset_calls=[]
            def reset(scan):
                sim.localizer.pose=pose+np.array([.01,0.,0.])
                reset_calls.append(True)
            sim.localizer.relocalize=reset
            controls=[]
            def mission_step(nav,*args):
                controls.append(sim.perception.epoch)
                self.assertTrue(np.isfinite(nav).all())
                self.assertEqual(sim.perception.epoch,old_epoch+1)
                if not scans:
                    self.assertFalse(sim.perception.estimator_valid)
                    self.assertFalse(sim.perception.zone_memories)
                    self.assertTrue(all(seen<0 for seen in sim.perception.last_seen.values()))
                return np.zeros(3)
            sim.mission.step=mission_step
            sim.state.relocalize_requested=True
            for _ in range(9):
                sim._tick(.02)
            self.assertTrue(controls)
            self.assertEqual(len(reset_calls),1)
            self.assertFalse(scans)
            self.assertFalse(sim.perception.estimator_valid)
            self.assertEqual(sim.perception.epoch,old_epoch+1)
            sim._tick(.02)
            self.assertTrue(scans)
            self.assertTrue(sim.perception.estimator_valid)
            self.assertEqual(sim.perception.epoch,old_epoch+1)
            # A non-finite GLIM yaw must select AND label the localizer, and
            # recovering finite GLIM must clear that source's support memory.
            sim.glim_pose=np.array([pose[0],pose[1],np.nan])
            sim.glim_stamp=float(sim.data.time);sim._last_glim_pose=None
            sim._tick(.02)
            self.assertEqual(sim.vision_source,'localizer')
            np.testing.assert_allclose(sim.vision_pose,sim.localizer.pose)
            sim.perception.zone_memories['food']=object()
            sim.glim_pose=np.array([pose[0],pose[1],0.])
            sim.glim_stamp=float(sim.data.time);sim._last_glim_pose=None
            sim._tick(.02)
            self.assertEqual(sim.vision_source,'glim')
            self.assertFalse(sim.perception.estimator_valid)
            self.assertFalse(sim.perception.zone_memories)
            # Even a round trip to the original source between camera frames
            # must wait for new sensor ingestion before restoring eligibility.
            sim.perception.ingest([],sim.vision_pose,float(sim.data.time),pose_source='glim')
            cargo=sim.cargo.cargo[0]
            sim.perception.sources[cargo.index]='observed'
            sim.perception.categories[cargo.index]='food'
            sim.perception.last_seen[cargo.index]=float(sim.data.time)
            sim.perception.visible_indices.add(cargo.index)
            self.assertTrue(sim.perception.fresh(cargo,float(sim.data.time)))
            before_scans=len(scans)
            sim.glim_pose[2]=np.nan
            sim._tick(.02)
            self.assertEqual(sim.vision_source,'localizer')
            self.assertFalse(sim.perception.fresh(cargo,float(sim.data.time)))
            sim.glim_pose[2]=0.
            sim._tick(.02)
            self.assertEqual(sim.vision_source,'glim')
            self.assertEqual(len(scans),before_scans)
            self.assertFalse(sim.perception.estimator_valid)
            self.assertFalse(sim.perception.fresh(cargo,float(sim.data.time)))
        finally:
            sim.perception.detector.close()
            sim.glim_bridge.close()

    def test_invalid_navigation_retracts_active_pick_before_arm_step(self):
        from sim.mission import PickTask,TaskState
        class AfterArmStep(Exception):pass
        for source,status,finite,expected_valid in (
                ('auto','LOST',True,False),('glim','TRACKING',True,False),
                ('localizer','TRACKING',False,False),('auto','TRACKING',True,True)):
            with self.subTest(source=source,status=status,finite=finite):
                sim=Simulator(SimState(),SimpleNamespace(nav_source=source,panels=False));sim.load()
                try:
                    sim.started=True;sim.perception_clock=-100.;sim.glim_pose=None;sim.glim_stamp=None
                    sim.localizer.status=status
                    sim.localizer.predict=lambda *args:None
                    sim.localizer.update=lambda *args:None
                    if not finite:sim.localizer.pose[2]=np.nan
                    sim.arms.pick_body(-1,np.array([.48,-.18,-.16]))
                    task=PickTask.__new__(PickTask);task.m=sim.mission;task.cargo=sim.cargo.cargo[4];task.side=-1
                    task.t=TaskState('pick',state='reach',timeout=26.,elapsed=.125);task.grasp_snapshot={}
                    sim.mission.task=task;cursor=sim.mission.sequence_cursor
                    calls=[];attachments=[];states=[]
                    sim.mission.step=lambda *a:calls.append(a) or np.zeros(3)
                    sim.cargo.attach=lambda *a:attachments.append(a)
                    original_arm_step=sim.arms.step
                    def arm_step(dt,p,q):
                        states.append((task.t.state,sim.arms.arms[-1].mode))
                        original_arm_step(dt,p,q);raise AfterArmStep()
                    sim.arms.step=arm_step
                    with self.assertRaises(AfterArmStep):sim._tick(.02)
                    self.assertEqual(sim.nav_valid,expected_valid)
                    self.assertEqual(len(calls),int(expected_valid))
                    self.assertEqual(states,[('reach','pick')] if expected_valid else [('failed','retract')])
                    np.testing.assert_array_equal(sim._last_command,0.)
                    self.assertEqual(attachments,[]);self.assertEqual(sim.mission.sequence_cursor,cursor)
                    self.assertIs(sim.mission.task,task);self.assertEqual(task.t.elapsed,.125)
                finally:
                    sim.perception.detector.close();sim.glim_bridge.close()

    def test_invalid_navigation_stops_normal_lift_and_delivery_before_arm_step(self):
        from sim.mission import PickTask,DeliverTask,TaskState
        class AfterArmStep(Exception):pass
        for kind,stage,initial_mode,expected_mode in (
                ('pick','lift','carry','retract'),('deliver','prepare_place_heading','carry','carry'),
                ('deliver','observe_zone','carry','carry'),
                ('deliver','final','place','carry'),('deliver','align','place','carry'),
                ('deliver','lower','place','carry')):
            with self.subTest(kind=kind,stage=stage):
                sim=Simulator(SimState(),SimpleNamespace(nav_source='auto',panels=False,
                    debug_known_boxes=True));sim.load()
                try:
                    sim.started=True;sim.perception_clock=-100.;sim.glim_pose=None;sim.glim_stamp=None
                    sim.localizer.status='LOST';sim.localizer.predict=lambda *args:None
                    sim.localizer.update=lambda *args:None
                    cargo=sim.cargo.cargo[4];cargo.side=-1
                    task=(PickTask if kind=='pick' else DeliverTask).__new__(PickTask if kind=='pick' else DeliverTask)
                    task.m=sim.mission;task.side=-1;task.cargo=cargo
                    task.t=TaskState(kind,state=stage,elapsed=.125)
                    sim.mission.task=task
                    arm=sim.arms.arms[-1];arm.mode=initial_mode
                    calls=[]
                    sim.mission.step=lambda *args:self.fail('invalid nav stepped mission with stale pose')
                    def arm_step(*args):
                        calls.append((task.t.state,arm.mode));raise AfterArmStep()
                    sim.arms.step=arm_step
                    with self.assertRaises(AfterArmStep):sim._tick(.02)
                    self.assertEqual(calls,[('failed',expected_mode)])
                    np.testing.assert_array_equal(sim._last_command,0.)
                    self.assertEqual(cargo.side,-1)
                    self.assertEqual(task.t.elapsed,.125)
                finally:
                    sim.perception.detector.close();sim.glim_bridge.close()

    def test_truth_arm_handoff_continues_with_frozen_estimate_when_navigation_is_lost(self):
        from sim.mission import PickTask, TaskState
        class AfterArmStep(Exception):
            pass
        sim = Simulator(SimState(), SimpleNamespace(
            nav_source='auto', panels=False, debug_known_boxes=True, debug_arm_truth=True))
        sim.load()
        try:
            sim.started = True
            sim.perception_clock = -100.
            sim.glim_pose = None
            sim.glim_stamp = None
            sim.localizer.status = 'LOST'
            sim.localizer.predict = lambda *args: None
            sim.localizer.update = lambda *args: None
            frozen = np.array([9., -1., .03])
            sim.mission.pose = frozen.copy()
            task = PickTask.__new__(PickTask)
            task.m = sim.mission
            task.truth_grasp_started = True
            sim.mission.task = task
            calls = []
            sim.mission.step = lambda pose, *args: calls.append(pose.copy()) or np.zeros(3)
            def arm_step(*args):
                raise AfterArmStep()
            sim.arms.step = arm_step
            for stage in ('reach', 'lift'):
                task.t = TaskState('pick', state=stage)
                with self.assertRaises(AfterArmStep):
                    sim._tick(.02)
                self.assertFalse(sim.nav_valid)
                self.assertEqual(task.t.state, stage)
                np.testing.assert_array_equal(calls[-1], frozen)
                np.testing.assert_array_equal(sim._last_command, 0.)
            self.assertEqual(len(calls), 2)
        finally:
            sim.perception.detector.close()
            sim.glim_bridge.close()


if __name__=='__main__':
    unittest.main()
