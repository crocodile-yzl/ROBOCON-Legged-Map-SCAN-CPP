"""Ground placement frame, marker eligibility and physical lift boundaries."""
import unittest
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from sim.place_calibration import (detect_place_patch, PlacePatch, PlacementAnchor,
    placement_body_center, rotation)
from sim.mission import PickTask, DeliverTask, TaskState
from sim.config import HOME, SCENE, ARM_PICK_BASE_HEIGHT, ARM_PLACE_FORWARD_BACKOFF
from sim.arms import ArmController
import mujoco


class PlaceCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.rgb=np.zeros((30,30,3),np.uint8)
        self.depth=np.ones((30,30))
        self.det=NS(category='medicine',clipped=False,coverage=.50,confidence=.8,
                    body_xyz=np.array([.715,-.18,-.26]))

    def detect(self,detections,**kwargs):
        with patch('sim.place_calibration.detect_patches',return_value=detections) as detector:
            result=detect_place_patch(self.rgb,self.depth,'medicine',-1,
                frame_id=3,stamp=1.,context=('localizer',0,1,2),**kwargs)
            if detections: self.assertFalse(detector.call_args.kwargs['best_per_color'])
            return result

    def test_category_roi_ground_and_complete_marker_for_each_class(self):
        for category in HOME:
            self.det.category=category
            with patch('sim.place_calibration.detect_patches',return_value=[self.det]):
                self.assertIsNotNone(detect_place_patch(self.rgb,self.depth,category,-1))
            for key,value in [('category','wrong'),('coverage',.18),('coverage',float('nan')),('confidence',float('nan')),('clipped',True),
                ('body_xyz',np.array([np.nan,-.18,-.26])),('body_xyz',np.array([.715,-.18,-.06])),
                ('body_xyz',np.array([.9,-.18,-.26]))]:
                det=NS(**vars(self.det));setattr(det,key,value)
                self.assertIsNone(self.detect([det]))
        self.det.category='medicine'
        self.assertIsNotNone(self.detect([self.det]))
        self.assertIsNone(self.detect([self.det,self.det]))

    def test_invalid_input_never_calls_detector(self):
        for rgb,depth in [(None,self.depth),(self.rgb,np.zeros((30,30))),
                          (self.rgb,np.full((30,30),np.nan)),(self.rgb,np.ones((4,4))),
                          (self.rgb[:,:,0],self.depth)]:
            with patch('sim.place_calibration.detect_patches') as detector:
                self.assertIsNone(detect_place_patch(rgb,depth,'medicine',-1))
                detector.assert_not_called()

    def test_xy_bias_removed_once_and_navigation_deltas_propagate(self):
        pose=np.array([2.,3.,.12]);true=np.array([1.9,3.07,.12]);home=np.array([2.7,3.3])
        body=np.r_[rotation(pose[2]).T@(home-true[:2]),-.26]
        patch=PlacePatch('medicine',body,.5,.8,4,1.,('localizer',0,1,2))
        anchor=PlacementAnchor.from_patch(home,pose,patch)
        np.testing.assert_allclose(anchor.pose(pose,patch.context),true)
        delta=np.array([.21,-.02,.01])
        np.testing.assert_allclose(anchor.pose(pose+delta,patch.context),true+delta)
        self.assertIsNone(anchor.pose(pose,('glim',0,1,2)))
        for index in (1,2,3):
            context=list(patch.context);context[index]+=1
            self.assertIsNone(anchor.pose(pose,context))
        altered=replace(patch,body_xyz=body+[0.,0.,.2])
        np.testing.assert_array_equal(PlacementAnchor.from_patch(home,pose,altered).anchor_xy,anchor.anchor_xy)

    def test_final_moves_forward_and_fixed_height_body_ik_uses_no_true_base(self):
        model=mujoco.MjModel.from_xml_path(str(SCENE));data=mujoco.MjData(model)
        arms=ArmController(model,data)
        pose=np.array([2.,1.,.1]);home=pose[:2]+rotation(pose[2])@np.array([.715,-.18])
        p=PlacePatch('medicine',np.array([.715,-.18,-.26]),.5,.8,4,1.,('localizer',0,1,2))
        anchor=PlacementAnchor.from_patch(home,pose,p)
        final=np.r_[home-rotation(pose[2])@np.array([.465,-.18]),pose[2]]
        np.testing.assert_allclose(rotation(pose[2]).T@(final[:2]-anchor.anchor_xy),[.25,0.],atol=1e-14)
        for z in (.101,.301):
            center=np.r_[home,z]
            arms.place(-1,center,base_pose=final)
            arm=arms.arms[-1]
            self.assertEqual(arm.target_frame,'body')
            expected=np.array([.465,-.18,z-ARM_PICK_BASE_HEIGHT+.1])
            np.testing.assert_allclose(arm.target_cup,expected)
            np.testing.assert_allclose(placement_body_center(center,final)+[0.,0.,.1],expected)

    def test_patch_requires_new_fresh_frame_and_current_estimate(self):
        t=DeliverTask.__new__(DeliverTask);t.category='medicine';t.side=-1;t.observe_after_frame=2
        p=NS(estimator_valid=True,raw_stamp=1.,last_scan_time=1.,pose_source='localizer',
             raw_generation=0,epoch=1,alignment=NS(revision=0),estimated_pose=np.array([1.,2.,0.]),
             detector=NS(frame_id=2,last_rgb=self.rgb,last_depth=self.depth))
        t.m=NS(perception=p,pose=np.array([1.,2.,0.]),sensor_time=1.)
        with patch('sim.place_calibration.detect_patches',return_value=[self.det]):
            self.assertIsNone(t._place_patch())
            p.detector.frame_id=3;self.assertIsNotNone(t._place_patch())
            t.observe_after_stamp=1.;self.assertIsNone(t._place_patch())
            t.observe_after_stamp=.9;self.assertIsNotNone(t._place_patch())
            t.m.sensor_time=2.;self.assertIsNone(t._place_patch())
            t.m.sensor_time=1.;p.estimator_valid=False;self.assertIsNone(t._place_patch())

    def lift(self):
        t=PickTask.__new__(PickTask);t.side=-1;t.cargo=NS(index=4,side=-1)
        t.t=TaskState('pick',state='lift');t.lift_initial_z=.101
        t.lift_relative=np.array([0.,0.,-.1]);t.lift_max_slip=0.;t.lift_hold_since=None
        self.relative=t.lift_relative.copy();self.center=np.array([0.,0.,.101])
        t._truth_relative_position=lambda:self.relative.copy()
        t.m=NS(sensor_time=0.,cargo=NS(grasp_eq={(-1,4):0},grasp_active={4:0},
                    data=NS(eq_active=[1]),position=lambda c:self.center.copy()))
        t._fail=lambda note:setattr(t.t,'state','failed')
        return t

    def test_real_lift_hold_not_encoder_or_elapsed_time(self):
        t=self.lift();t.m.sensor_time=10.;self.assertFalse(t._truth_lift_complete())
        self.center[2]+=.11;self.assertFalse(t._truth_lift_complete())
        t.m.sensor_time=10.49;self.assertFalse(t._truth_lift_complete())
        t.m.sensor_time=10.5;self.assertTrue(t._truth_lift_complete())
        self.center[2]=.15;t.m.sensor_time=11.;self.assertFalse(t._truth_lift_complete())
        self.assertIsNone(t.lift_hold_since)

    def test_weld_loss_wrong_side_and_slip_fail_lift(self):
        for change in ('weld','side','handle','slip'):
            t=self.lift();self.center[2]+=.2
            if change=='weld': t.m.cargo.data.eq_active[0]=0
            elif change=='side': t.cargo.side=1
            elif change=='handle': t.m.cargo.grasp_active={}
            else:self.relative[0]+=.005
            self.assertFalse(t._truth_lift_complete());self.assertEqual(t.t.state,'failed')

class ObserveAndSupportTests(unittest.TestCase):
    def task(self):
        t=DeliverTask.__new__(DeliverTask);t.category='medicine';t.side=-1
        t.t=TaskState('deliver',state='observe_zone',approach=(1.2,2.))
        t.phase_elapsed=0.;t.patch_ever_captured=False;t.patch_proof=None;t.place_anchor=None
        t.zone=HOME['medicine'];t.place_body_center=None
        t.place_observation_context=('localizer',0,1,2)
        t.m=NS(pose=np.array([1.,2.,.03]),sensor_time=1.,
            perception=NS(estimator_valid=True,raw_stamp=1.,pose_source='localizer',
                raw_generation=0,epoch=1,alignment=NS(revision=2),estimated_pose=np.array([1.,2.,.03])),refresh_perception=lambda:None,
            cargo=NS(carried_count=1,carried=[NS(side=-1)]),
            arms=NS(carry=lambda side:None))
        t._place_patch=lambda:None
        return t

    def test_first_capture_navigation_closure_then_loss_is_zero(self):
        t=self.task();command=t.tick(.02)
        self.assertGreater(command[0],0.)
        self.assertLess(command[1],0.)  # Proper world-to-body rotation.
        t.patch_ever_captured=True
        np.testing.assert_array_equal(t.tick(.02),0.)
        t.patch_ever_captured=False;t.m.pose[:2]=t.t.approach
        np.testing.assert_array_equal(t.tick(.02),0.)

    def test_subthreshold_servo_uses_existing_gait_floor(self):
        t=self.task();t.patch_ever_captured=True
        t._place_patch=lambda:PlacePatch('medicine',np.array([.735,-.18,-.26]),.5,.8,3,1.,t.place_observation_context,t.m.pose.copy())
        command=t.tick(.02)
        self.assertAlmostEqual(float(np.linalg.norm(command[:2])+abs(command[2])),.105,places=6)
        self.assertLessEqual(abs(command[0]),.12)

    def test_heading_has_separate_bound_and_starts_observe_with_new_frame_boundary(self):
        t=self.task();t.t.state='prepare_place_heading';t.m.pose[2]=1.4
        t.m.perception.detector=NS(frame_id=12)
        command=t.tick(.02)
        self.assertEqual(t.t.state,'prepare_place_heading');np.testing.assert_array_equal(command[:2],0.)
        self.assertLess(command[2],0.)
        t.m.pose[2]=.04;t.phase_elapsed=4.5;t.tick(.02)
        self.assertEqual(t.t.state,'observe_zone');self.assertEqual(t.phase_elapsed,0.)
        self.assertEqual(t.observe_after_frame,12);self.assertEqual(t.observe_after_stamp,1.)
        t.phase_elapsed=5.99;t.tick(.02);self.assertEqual(t.t.state,'failed')
        t=self.task();t.t.state='prepare_place_heading';t.phase_elapsed=4.99;t.tick(.02)
        self.assertEqual(t.t.state,'failed')
        t=self.task();t.t.state='prepare_place_heading';t.t.elapsed=29.99;t.tick(.02)
        self.assertEqual(t.t.state,'failed')

    def test_observe_timeout_or_invalid_estimate_never_advances(self):
        for reason in ('timeout','estimate'):
            t=self.task()
            if reason=='timeout':t.phase_elapsed=5.99
            else:t.m.perception.estimator_valid=False
            np.testing.assert_array_equal(t.tick(.02),0.)
            self.assertEqual(t.t.state,'failed')

    def test_two_distinct_frames_required_and_context_is_not_mixed(self):
        t=self.task();t.patch_ever_captured=True
        p=PlacePatch('medicine',np.array([.715,-.18,-.26]),.5,.8,3,1.,('localizer',0,1,2),t.m.pose.copy())
        t._place_patch=lambda:p
        t.tick(.02);self.assertEqual(t.t.state,'observe_zone')
        t.tick(.02);self.assertIsNone(t.place_anchor)
        q=replace(p,frame_id=4,stamp=1.1,context=('localizer',1,1,2))
        t._place_patch=lambda:q
        t.tick(.02);self.assertIsNone(t.place_anchor)

    def test_noncentered_bounded_two_frames_freeze_without_servo_or_settle(self):
        for body in ([.6155,-.0502,-.26],[.6454,-.1427,-.26]):
            t=self.task();p=t.m.perception
            saved=[]
            p.remember_zone=lambda *args,**kwargs:saved.append(kwargs) or True
            first=PlacePatch(t.category,np.array(body),.5,.8,3,1.,
                             t.place_observation_context,p.estimated_pose.copy())
            t._place_patch=lambda:first
            np.testing.assert_array_equal(t.tick(.02),0.)
            self.assertIsNone(t.place_anchor)
            second=replace(first,frame_id=4,stamp=1.1)
            t._place_patch=lambda:second
            np.testing.assert_array_equal(t.tick(.02),0.)
            self.assertEqual(t.t.state,'final')
            self.assertEqual(t.place_anchor.frame_id,4)
            self.assertEqual(saved[0]['frame_identity'],t.place_anchor.identity)
            final=np.array([t.zone[0]-.465,t.zone[1]+.18])
            self.assertLessEqual(np.linalg.norm(final-t.place_anchor.anchor_xy),.25)

    def test_yaw_inconsistent_or_distant_patch_never_authorizes_anchor(self):
        for reason in ('yaw','distant'):
            t=self.task();p=t.m.perception
            p.remember_zone=lambda *args,**kwargs:self.fail('invalid pair authorized support')
            body=np.array([.85 if reason=='distant' else .6454,-.1427,-.26])
            first=PlacePatch(t.category,body,.5,.8,3,1.,t.place_observation_context,p.estimated_pose.copy())
            t._place_patch=lambda:first;t.tick(.02)
            second=replace(first,frame_id=4,stamp=1.1,
                capture_pose=first.capture_pose+[0.,0.,.021 if reason=='yaw' else 0.])
            t._place_patch=lambda:second;t.tick(.02)
            self.assertIsNone(t.place_anchor)
            self.assertEqual(t.t.state,'observe_zone')

    def test_prepare_and_observe_context_change_aborts_even_after_fresh_ingest(self):
        for state in ('prepare_place_heading','observe_zone'):
            for field in ('pose_source','raw_generation','epoch'):
                t=self.task();t.t.state=state
                p=t.m.perception
                setattr(p,field,'glim' if field=='pose_source' else 8)
                np.testing.assert_array_equal(t.tick(.02),0.)
                self.assertEqual(t.t.state,'failed')
        t=self.task()
        def ingest_changed_source():
            t.m.perception.raw_generation+=1
            t.m.perception.estimator_valid=True
            t.m.perception.raw_stamp=t.m.sensor_time
        t.m.refresh_perception=ingest_changed_source
        np.testing.assert_array_equal(t.tick(.02),0.)
        self.assertEqual(t.t.state,'failed')

    def placement_task(self,body=(.5,-.18),state='final'):
        t=self.task();t.t.state=state;t.target_xy=t.zone;t.target_z=.101
        t.m.pose=np.array([t.zone[0]-body[0],t.zone[1]-body[1],0.])
        t.m.perception.estimated_pose=t.m.pose.copy()
        marker=PlacePatch(t.category,np.array([.645,-.14,-.26]),.5,.8,4,1.,
                           t.place_observation_context,t.m.pose.copy())
        t.place_anchor=PlacementAnchor(t.m.pose[:2].copy(),t.m.pose.copy(),
                                      marker.context,marker.frame_id,marker.stamp)
        support=NS(level=0,support_center=None,fresh=lambda *args:True)
        t._zone_observation=lambda:support
        model=mujoco.MjModel.from_xml_path(str(SCENE))
        t.m.arms=ArmController(model,mujoco.MjData(model))
        return t

    def test_original_workspace_boundaries_immediately_lower_with_actual_ik(self):
        for state in ('final','align'):
            for body in ((.456,-.18),(.5,-.18),(.48,-.05),(.48,-.2)):
                t=self.placement_task(body,state)
                np.testing.assert_array_equal(t.tick(.02),0.)
                self.assertEqual(t.t.state,'lower')
                np.testing.assert_allclose(t.place_body_center,[body[0]-ARM_PLACE_FORWARD_BACKOFF,body[1],-.159],atol=1e-14)
                self.assertEqual(t.m.arms.arms[-1].target_frame,'body')

    def test_outside_workspace_invalid_ik_or_missing_support_cannot_lower(self):
        for reason in ('outside','ik','support'):
            t=self.placement_task((.51,-.18) if reason=='outside' else (.5,-.18))
            if reason=='ik':t.m.arms.body_path_feasible=lambda *args:False
            if reason=='support':t._zone_observation=lambda:None
            t.tick(.02)
            self.assertNotEqual(t.t.state,'lower')

    def test_lower_keeps_frozen_body_target_during_finite_xy_drift_but_invalid_estimate_aborts(self):
        t=self.placement_task();t.tick(.02)
        frozen=t.place_body_center.copy();cup=t.m.arms.arms[-1].target_cup.copy()
        t.m.arms.is_reached=lambda *args:False
        t.m.pose[:2]+=[.03,-.04]
        np.testing.assert_array_equal(t.tick(.02),0.)
        self.assertEqual(t.t.state,'lower')
        np.testing.assert_array_equal(t.place_body_center,frozen)
        np.testing.assert_array_equal(t.m.arms.arms[-1].target_cup,cup)
        t.m.perception.estimator_valid=False
        np.testing.assert_array_equal(t.tick(.02),0.)
        self.assertEqual(t.t.state,'failed')

    def test_backoff_is_once_in_body_x_with_nonzero_yaw_and_matching_release_prior(self):
        t=self.placement_task((.48,-.08));yaw=.1
        t.m.pose=np.r_[np.asarray(t.zone)-rotation(yaw)@np.array([.48,-.08]),yaw]
        t.m.perception.estimated_pose=t.m.pose.copy()
        t.place_anchor=replace(t.place_anchor,anchor_xy=t.m.pose[:2].copy(),navigation_pose=t.m.pose.copy())
        nominal_approach=t.t.approach
        self.assertTrue(t._place_in_range(t.m.pose,t._zone_observation()))
        t.tick(.02)
        self.assertEqual(t.t.state,'lower')
        np.testing.assert_allclose(t.place_body_center,[.45,-.08,-.159],atol=1e-14)
        shifted=np.asarray(t.zone)-rotation(yaw)@np.array([.030,0.])
        np.testing.assert_allclose(t.target_xy,shifted,atol=1e-14)
        self.assertEqual(t.t.approach,nominal_approach)
        t.m.arms.is_reached=lambda side,tolerance:False
        for _ in range(3):
            t.m.pose[:2]+=[.002,-.001]
            t.tick(.02)
            np.testing.assert_allclose(t.place_body_center,[.45,-.08,-.159],atol=1e-14)
            np.testing.assert_allclose(t.target_xy,shifted,atol=1e-14)
            np.testing.assert_allclose(t.m.arms.arms[-1].target_cup,[.45,-.08,-.059],atol=1e-14)
        calls=[];placed=[];cargo=NS(side=0)
        def reached(side,tolerance):
            calls.append(tolerance)
            return True
        t.m.arms.is_reached=reached
        t.m.cargo.release=lambda *args:cargo
        t.m.perception.invalidate_zone=lambda *args:None
        t.m.perception.set_position=lambda item,position:placed.append(position.copy())
        t.m.log=lambda *args:None
        t.placed=0;t.tick(.02)
        self.assertEqual(calls,[.008]);self.assertEqual(t.t.state,'raise')
        np.testing.assert_allclose(placed[0],[*shifted,.101],atol=1e-14)

    def test_admission_checks_shifted_contact_and_hover_target(self):
        t=self.placement_task((.5,-.18));checked=[]
        def feasible(side,body):
            checked.append(body.copy())
            return False
        t.m.arms.body_path_feasible=feasible
        np.testing.assert_array_equal(t.tick(.02),0.)
        self.assertEqual(t.t.state,'failed')
        np.testing.assert_allclose(checked[0],[.47,-.18,-.159],atol=1e-14)

    def test_support_reprojection_uses_anchor_and_rejects_old_frame(self):
        from test_visual_sources import fake_world,synthetic_depth
        world,_=fake_world();home=np.asarray(HOME['food'])
        actual=np.array([*(home-[.715,-.18]),0.])
        biased=actual+[.11,-.07,0.]
        world.detector.last_depth=synthetic_depth(actual)
        world.ingest([],biased,1.,'localizer')
        key=(('localizer',0,world.epoch,0),3,1.)
        self.assertTrue(world.remember_zone('food',1.,estimated_pose=actual,frame_identity=key))
        memory=world.zone_memories['food']
        np.testing.assert_array_equal(memory.estimated_pose,actual)
        self.assertEqual(memory.observation.level,0)
        self.assertEqual(world.approach_zone('food',1.,estimated_pose=actual,
            current_pose=actual,frame_identity=key).level,0)
        self.assertIsNone(world.approach_zone('food',1.,estimated_pose=actual,
            current_pose=actual,frame_identity=('old',)).level)
        self.assertNotIn('food',world.zone_memories)
        # Neither current-pose motion nor old support can escape original .25 m bound.
        self.assertTrue(world.remember_zone('food',1.,estimated_pose=actual,frame_identity=key))
        self.assertIsNone(world.approach_zone('food',1.,estimated_pose=actual,
            current_pose=actual+[.251,0.,0.],frame_identity=key).level)

class NormalLiftContextTests(unittest.TestCase):
    def test_normal_lift_invalid_source_or_age_stops_before_carry_and_reads_no_truth(self):
        import test_landmark_localization as landmarks
        for change in ('invalid','source','age'):
            t=landmarks.LandmarkTests().terminal_task('align',1.3)
            t.tick(.02);self.assertEqual(t.t.state,'reach')
            t.cargo.side=-1;t.t.state='lift'
            p=t.m.perception
            if change=='invalid':p.estimator_valid=False
            elif change=='source':p.alignment.context=('glim',0,1)
            else:p.raw_stamp=-1.
            t.m.arms.carry=lambda side:self.fail('invalid estimate commanded carry')
            t.m.cargo.position=lambda *args:self.fail('normal lift read box truth')
            np.testing.assert_array_equal(t.tick(.02),0.)
            self.assertEqual(t.t.state,'failed')

if __name__=='__main__':unittest.main()
