"""Box-only oracle is separate from measured depth and estimated navigation."""
import argparse
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import patch
import unittest
import numpy as np
from sim.perception import (PerceptionWorld,KnownBoxesWorld,CameraDetection,
    body_to_camera,depth_geometry_detections,optical_cloud,camera_to_body)
from sim.landmark_localization import LandmarkAlignment
from sim.config import HOME
from sim.mission import PickTask,DeliverTask,TaskState
from sim.arms import arm_body_fk,solve_arm_body_ik,quat_rotate_inv
from sim.yolo_detector import add_yolo_arguments
from test_landmark_localization import measurement,CONTEXT,KNOWN
import test_landmark_localization as landmark_tests
from test_grasp_geometry import synthetic


def world(cls=KnownBoxesWorld):
    boxes=[NS(index=4,initial=tuple(KNOWN),side=0,deposited_zone=None,category='medicine',body_id=0),
           NS(index=0,initial=(9.3,-1.5,.101),side=0,deposited_zone=None,category='food',body_id=1)]
    positions={c.index:np.array(c.initial) for c in boxes}
    manager=NS(cargo=boxes,position=lambda c:positions[c.index].copy(),
        data=NS(xquat=np.array([[1.,0,0,0],[1.,0,0,0]]),eq_active=np.zeros(4,dtype=int)),
        grasp_active={},grasp_eq={(-1,4):0,(1,4):1,(-1,0):2,(1,0):3})
    detector=NS(last_depth=np.full((360,640),np.nan),frame_id=2,last_rgb=np.zeros((360,640,3),np.uint8))
    w=cls(None,None,manager,detector);w.landmark_target=4
    return w,boxes,positions


def detection(frame=1,stamp=.2):
    m=measurement(frame,stamp)
    return CameraDetection('debug_depth',body_to_camera(m.relative),0.,100,stamp=stamp,frame_id=frame,
        source='depth_geometry',category_source='bypassed',geometry_supported=True,debug_known_index=4)


class KnownBoxesTests(unittest.TestCase):
    def test_default_rejects_depth_and_does_not_read_box_truth(self):
        w,boxes,_=world(PerceptionWorld)
        w.cargo.position=lambda *_:self.fail('normal mode read box truth')
        w.cargo.data=NS(xquat=None)
        for frame in (1,2):w.ingest([detection(frame,frame*.2)],measurement().raw_pose,frame*.2,'localizer')
        self.assertFalse(w.alignment.valid);self.assertEqual(w.detections,[])
        self.assertIsNone(w.observation(boxes[0],.4))

    def test_dynamic_world_truth_does_not_change_frozen_landmark_or_depth(self):
        w,boxes,positions=world();box=boxes[0]
        self.assertTrue(w.freeze_landmark(box));fixed=w.landmarks[4].copy()
        for frame in (1,2):w.ingest([detection(frame,frame*.2)],measurement().raw_pose,frame*.2,'localizer')
        self.assertTrue(w.alignment.valid);proof=w.landmark_evidence
        positions[4]+=np.array([.02,0,.01])
        np.testing.assert_array_equal(w.observation(box,.6).position,positions[4])
        np.testing.assert_array_equal(w.landmarks[4],fixed)
        w.ingest([detection(3,.6)],measurement().raw_pose,.6,'localizer')
        np.testing.assert_array_equal(w.landmark_evidence.relative,proof.relative)
        np.testing.assert_array_equal(w.landmark_evidence.landmark,fixed)
        self.assertEqual(w.observation(box,.6).source,'box_truth_debug')
        self.assertEqual(w.landmark_evidence.source,'depth_geometry')
        self.assertEqual(w.landmark_evidence.category,'debug_depth')
        box.side=-1;self.assertFalse(w.freeze_landmark(box))

    def test_box_truth_cannot_be_relative_proof_or_cross_authorize_sources(self):
        w,boxes,_=world();obs=w.observation(boxes[0],1.)
        # KnownBoxObservation deliberately has no relative, raw-pose, frame or confidence probability.
        self.assertFalse(hasattr(obs,'relative'));self.assertFalse(hasattr(obs,'camera_position'))
        a=LandmarkAlignment(True);a.clear(CONTEXT)
        m=replace(measurement(),category='debug_depth',confidence=0.,source='depth_geometry',
                  category_source='bypassed',geometry_supported=True,landmark_source='box_truth_debug')
        self.assertFalse(a.offer(replace(m,source='box_truth_debug'),1.))
        a.offer(m,1.);a.offer(replace(m,frame_id=2,stamp=1.2,raw_stamp=1.2),1.2)
        self.assertTrue(a.valid)
        self.assertFalse(a.authorized(4,1.2,replace(m,frame_id=3,stamp=1.2,landmark_source='known_layout')))
        self.assertFalse(a.authorized(4,1.2,measurement(3,1.2)))

    def test_current_truth_landmark_frozen_at_original_orient_boundary(self):
        t=landmark_tests.LandmarkTests().terminal_task('orient',1.3);w,boxes,positions=world()
        positions[4]+=np.array([.04,0,0]);w.prepare_estimate(np.array([9.6,-1.2,0.]),1.3,1.3,'localizer')
        w.estimator_valid=True;w.estimated_pose=w.context_pose;w.pose_source='localizer';w.last_scan_time=1.3
        t.cargo=boxes[0];t.m.perception=w;t.heading_elapsed=0.;t.heading_context=None
        t.tick(.02);self.assertEqual(t.t.state,'acquire')
        np.testing.assert_array_equal(w.landmarks[4],positions[4])
        self.assertFalse(w.alignment.valid);self.assertIsNone(w.landmark_evidence)

    def test_depth_snapshot_provenance_stays_frozen_after_later_yolo_frame(self):
        t=landmark_tests.LandmarkTests().terminal_task('settle',2.1);p=t.m.perception
        p.debug_known_boxes=True;p.alignment.allow_depth_geometry=True
        def depth(m):return replace(m,category='debug_depth',confidence=0.,source='depth_geometry',
            category_source='bypassed',geometry_supported=True,landmark_source='box_truth_debug')
        p.alignment.accepted=depth(p.alignment.accepted)
        raw=p.context_pose-np.array([.2,-.1,0])
        p.landmark_evidence=depth(measurement(8,2.1,raw));t.m.category=lambda c:'medicine'
        t.settle_context=p.alignment.context;t.settle_poses=[(1.69,p.context_pose.copy())]
        t.tick(.02);self.assertEqual(t.t.state,'reach')
        self.assertEqual(t.grasp_snapshot['source'],'depth_geometry')
        self.assertEqual(t.grasp_snapshot['landmark_source'],'box_truth_debug')
        self.assertEqual(t.grasp_snapshot['category'],'debug_depth')
        self.assertEqual(t.grasp_snapshot['routing_category'],'medicine')
        p.landmark_evidence=measurement(9,2.1,raw);t.tick(.02)
        self.assertEqual(t.t.state,'reach')
        self.assertEqual(t.grasp_snapshot['source'],'depth_geometry')

    def test_actual_occupancy_and_supported_layers_ignore_deposited_labels(self):
        w,boxes,p=world();zx,zy=HOME['medicine']
        self.assertEqual(w.zone('medicine',1.).level,0)
        boxes[0].deposited_zone='tool';p[4]=np.array([zx,zy,.101])
        self.assertEqual(w.zone('medicine',1.).level,1)
        np.testing.assert_allclose(w.zone('medicine',1.).support_center,[zx,zy,.201])
        p[0]=np.array([zx,zy,.301]);self.assertEqual(w.zone('medicine',1.).level,2)
        boxes[0].side=-1;self.assertIsNone(w.zone('medicine',1.).level)
        p[0][0]+=1.;self.assertEqual(w.zone('medicine',1.).level,0)
        boxes[0].side=0;p[4][2]=.18;self.assertIsNone(w.zone('medicine',1.).level)
        p[4][2]=.101;w.cargo.data.xquat[0]=[.70710678,.70710678,0,0]
        self.assertIsNone(w.zone('medicine',1.).level)
        self.assertEqual(w.zone('medicine',1.).source,'box_truth_debug')

    def test_placement_requires_actual_weld_off_support_and_correct_category(self):
        w,boxes,p=world();box=boxes[0];zx,zy=HOME['medicine'];p[4]=np.array([zx,zy,.101])
        self.assertTrue(w.placement_supported(box,'medicine',.101,1.))
        w.cargo.data.eq_active[0]=1;self.assertFalse(w.placement_supported(box,'medicine',.101,1.))
        w.cargo.data.eq_active[0]=0;self.assertFalse(w.placement_supported(box,'tool',.101,1.))
        p[4][2]=.301;self.assertFalse(w.placement_supported(box,'medicine',.301,1.))
        p[0]=np.array([zx,zy,.101]);self.assertTrue(w.placement_supported(box,'medicine',.301,1.))
        p[0][0]+=.1;self.assertFalse(w.placement_supported(box,'medicine',.301,1.))

    def test_invalid_truth_is_not_an_observation(self):
        w,boxes,p=world();p[4][0]=np.nan
        self.assertIsNone(w.observation(boxes[0],1.));self.assertFalse(w.freeze_landmark(boxes[0]))
        p[4]=KNOWN.copy();w.cargo.data.xquat[0]=0
        self.assertIsNone(w.observation(boxes[0],1.))

    def test_debug_simulator_loads_without_model_and_keeps_selected_estimator(self):
        from sim.app import Simulator,SimState
        with patch('sim.perception.YoloOBBDetector',side_effect=AssertionError('YOLO forbidden')):
            sim=Simulator(SimState(),NS(nav_source='auto',panels=False,
                debug_known_boxes=True,yolo_model='/absent/weights.onnx'))
            sim.load()
        try:
            self.assertIsInstance(sim.perception,KnownBoxesWorld)
            self.assertIsNone(sim.perception.detector.yolo)
            self.assertEqual(sim.nav_source,'auto')
            self.assertTrue(sim.state.config['perception']['recognition_bypassed'])
            self.assertEqual(sim.state.config['perception']['relative_source'],'depth_geometry')
            # Change capture pose/attitude, retaining EXACT sensor depth and raw
            # estimate. A renderer pose cannot alter the measured geometry.
            depth=synthetic([[.7,-.18,-.16]])
            detector=sim.perception.detector
            detector._render=lambda *a:(np.zeros((360,640,3),np.uint8),depth.copy())
            first=detector.scan([0,0,.26],[1,0,0,0],1.)
            second=detector.scan([20,-30,.45],[np.cos(.2),np.sin(.2),0,0],1.2)
            self.assertTrue(first);self.assertEqual(len(first),len(second))
            for a,b in zip(first,second):np.testing.assert_array_equal(a.position,b.position)
        finally:
            sim.perception.detector.close();sim.glim_bridge.close()

    def test_shared_cli_and_debug_panel_have_honest_sources(self):
        parser=argparse.ArgumentParser();add_yolo_arguments(parser)
        self.assertFalse(parser.parse_args([]).debug_known_boxes)
        self.assertTrue(parser.parse_args(['--debug-known-boxes','--yolo-model','/absent']).debug_known_boxes)
        w,_,_=world();w.ingest([detection()],measurement().raw_pose,.2,'localizer')
        self.assertTrue(w.panel_jpeg().startswith(b'\xff\xd8'))
        self.assertEqual(w.snapshot()[0]['confidence'],None)

    def test_clipped_sparse_foreground_and_floor_only_depth_are_rejected(self):
        center=[.7,-.18,-.16];depth=synthetic([center],floor=True)
        body=camera_to_body(optical_cloud(depth))
        for foreground in (False,True):
            changed=depth.copy();mask=body[:,:,2]>-.063
            changed[mask]=depth[mask]*.85 if foreground else np.nan
            self.assertEqual(depth_geometry_detections(changed),[])
        depth[::2]=np.nan;self.assertEqual(depth_geometry_detections(depth),[])
        self.assertEqual(depth_geometry_detections(synthetic([],floor=True)),[])


class PhysicalPhaseTests(unittest.TestCase):
    def test_pick_lift_waits_for_actual_command_fk_even_with_tilt(self):
        from sim.config import ARM_CARRY_BOX
        q=np.array([np.cos(.05),np.sin(.05),0,0])
        commanded=np.array([ARM_CARRY_BOX[0],-ARM_CARRY_BOX[1],ARM_CARRY_BOX[2]])+quat_rotate_inv(q,[0,0,.1])
        joints=solve_arm_body_ik(commanded,-1)
        self.assertGreater(np.linalg.norm(commanded-(np.array([.24,-.30,.34]))),.006)
        t=PickTask.__new__(PickTask);t.cargo=NS(side=-1);t.side=-1
        t.t=TaskState('pick',state='lift',timeout=26.);t.phase_elapsed=.4
        cup=[commanded+np.array([0,0,-.02])]
        t.m=NS(arms=NS(carry=lambda s:None,arms={-1:NS(target_joints=joints)},cup_body=lambda s:cup[0]))
        t._normal_pick_context_valid=lambda:True
        t.tick(.02);self.assertEqual(t.t.state,'lift')
        cup[0]=arm_body_fk(joints,-1);t.tick(.02);self.assertEqual(t.t.state,'done')

    def deliver(self):
        t=DeliverTask.__new__(DeliverTask);t.t=TaskState('deliver',state='raise',timeout=30.)
        t.side=-1;t.phase_elapsed=.5;t.released_cargo=NS(side=0);t.placement_since=None;t.placement_verified=False
        t.target_z=.101;t.category='medicine';t._next_side=lambda:0
        t.m=NS(sensor_time=1.,cargo=NS(carried_count=0,carried=[]),
               arms=NS(arms={-1:NS(mode='retract')}),
               perception=NS(debug_known_boxes=True,placement_supported=lambda *a:True,
                   observation=lambda *a:NS(position=np.array([1.,2.,.101]))))
        return t

    def test_release_does_not_shortcut_raise_or_retreat_and_stability(self):
        t=self.deliver();t.tick(.02);self.assertEqual(t.t.state,'raise')
        t.m.arms.arms[-1].mode='stow';t.tick(.02);self.assertEqual(t.t.state,'retreat')
        t.m.sensor_time=2.5;t.phase_elapsed=1.5;t.tick(.02);self.assertEqual(t.t.state,'retreat')
        t.m.sensor_time=2.61;t.tick(.1);self.assertEqual(t.t.state,'done');self.assertTrue(t.placement_verified)

    def test_sliding_release_restarts_supported_stability_window(self):
        t=self.deliver();t.tick(.02);self.assertEqual(t.placement_since,1.)
        t.m.sensor_time=2.7
        t.m.perception.observation=lambda *a:NS(position=np.array([1.02,2.,.101]))
        t.tick(.02);self.assertFalse(t.placement_verified);self.assertEqual(t.placement_since,2.7)

    def test_unstable_release_and_unfinished_retract_block_instead_of_advance(self):
        t=self.deliver();t.phase_elapsed=1.5;t.tick(.02);self.assertEqual(t.t.state,'failed')
        t=self.deliver();t.t.state='retreat';t.phase_elapsed=1.6
        t.m.perception.placement_supported=lambda *a:False;t.tick(.02)
        self.assertEqual(t.t.state,'failed');self.assertFalse(t.placement_verified)


if __name__=='__main__':unittest.main()
