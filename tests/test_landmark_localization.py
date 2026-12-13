"""Known stationary box landmarks correct robot translation, never map boxes."""
import unittest
from types import SimpleNamespace as NS
import numpy as np
from sim.landmark_localization import LandmarkAlignment,LandmarkMeasurement,rotation,map_to_body
from sim.perception import PerceptionWorld,CameraDetection,body_to_camera,camera_to_body,camera_to_world
from sim.mission import pick_coordinate_command,pick_target_body,PickTask,TaskState

KNOWN=np.array([10.3,-1.5,.101])
CONTEXT=('localizer',0,1)

def measurement(frame=1,stamp=1.,raw=None,offset=(.2,-.1,-.08),target=4,category='medicine'):
 raw=np.array([9.6,-1.2,.1]) if raw is None else np.asarray(raw,dtype=float)
 base=np.array([*raw[:2],.34])+offset
 relative=rotation(raw[2]).T@(KNOWN-base)
 return LandmarkMeasurement(target,KNOWN.copy(),relative,category,.9,frame,stamp,raw,stamp,CONTEXT,.3)

def anchored():
 align=LandmarkAlignment();align.clear(CONTEXT)
 align.offer(measurement(),1.)
 align.offer(measurement(2,1.2),1.2)
 return align

class LandmarkTests(unittest.TestCase):
 def test_two_frames_solve_only_xy_and_preserve_fixed_height_and_yaw(self):
  for yaw in (-1.,0.,1.2):
   align=LandmarkAlignment();align.clear(CONTEXT)
   for frame in (1,2):
    m=measurement(frame,1.+frame*.2,raw=[9.6+frame*.01,-1.2,yaw])
    committed=align.offer(m,m.stamp)
    self.assertEqual(committed,frame==2)
   np.testing.assert_allclose(align.offset,[.2,-.1,0.],atol=1e-12)
   for dx in (0.,.03,.1):
    raw=np.array([9.7+dx,-1.3,yaw]);pose,height=align.corrected(raw,2.,2.,CONTEXT)
    np.testing.assert_allclose(pose,[9.9+dx,-1.4,yaw],atol=1e-12)
    self.assertAlmostEqual(height,.26)
   np.testing.assert_allclose(map_to_body(KNOWN,m.raw_pose+[.2,-.1,0],.26),m.relative,atol=1e-12)
 def test_capture_context_not_commit_pose_and_invalid_frames(self):
  align=LandmarkAlignment();align.clear(CONTEXT);align.offer(measurement(),1.)
  self.assertFalse(align.offer(measurement(),1.1))
  self.assertFalse(align.offer(measurement(2,2.),1.2))
  self.assertFalse(align.offer(measurement(2,.5),2.))
  self.assertTrue(align.offer(measurement(2,1.2),1.3))
  pose,height=align.corrected([10.,-1.,.1],1.3,1.3,CONTEXT)
  np.testing.assert_allclose(pose,[10.2,-1.1,.1])
  self.assertIsNone(align.corrected([10.,-1.,.1],1.,2.,CONTEXT)[0])
  self.assertIsNone(align.corrected([10.,-1.,.1],2.,2.,('glim',0,1))[0])
  align.clear(('localizer',1,1));self.assertFalse(align.valid)
 def test_pending_pair_must_both_be_fresh_at_commit(self):
  from sim.config import VISION_MAX_AGE
  for age,accept in ((VISION_MAX_AGE,True),(VISION_MAX_AGE+.001,False),(1.,False)):
   with self.subTest(age=age):
    align=LandmarkAlignment();align.clear(CONTEXT)
    first=measurement(1,1.);second=measurement(2,1.+age)
    align.offer(first,first.stamp)
    self.assertEqual(align.offer(second,second.stamp),accept)
    if not accept:
     self.assertFalse(align.valid);self.assertIs(align.pending,second)
     self.assertFalse(align.offer(second,second.stamp+.01))
     self.assertTrue(align.offer(measurement(3,second.stamp+.2),second.stamp+.2))
 def test_expired_pending_replacement_preserves_existing_anchor(self):
  align=anchored();before=(align.revision,align.accepted,align.offset.copy())
  current=measurement(3,2.1)
  self.assertFalse(align.offer(current,2.1))
  self.assertIs(align.pending,current);self.assertIs(align.accepted,before[1])
  self.assertEqual(align.revision,before[0]);np.testing.assert_array_equal(align.offset,before[2])
  self.assertTrue(align.offer(measurement(4,2.3),2.3))
 def test_large_step_reacquires_and_active_revision_is_locked(self):
  align=anchored();revision=align.revision
  self.assertFalse(align.offer(measurement(3,1.4,offset=(.4,-.1,-.08)),1.4))
  self.assertTrue(align.large_pending);self.assertEqual(align.revision,revision)
  self.assertTrue(align.offer(measurement(4,1.6,offset=(.4,-.1,-.08)),1.6))
  self.assertFalse(align.large_pending);revision=align.revision;offset=align.offset.copy()
  self.assertFalse(align.offer(measurement(5,1.8),1.8,locked=True))
  self.assertEqual(align.revision,revision);np.testing.assert_array_equal(align.offset,offset)
 def test_camera_z_changes_do_not_change_anchor_height_or_authorization(self):
  from dataclasses import replace
  for z in (-10.,-.3,.3,10.):
   align=LandmarkAlignment();align.clear(CONTEXT)
   self.assertFalse(align.offer(measurement(offset=(.2,-.1,z)),1.))
   self.assertTrue(align.offer(measurement(2,1.2,offset=(.2,-.1,-z)),1.2))
   np.testing.assert_allclose(align.offset,[.2,-.1,0.],atol=1e-12)
   pose,height=align.corrected([9.6,-1.2,.1],1.2,1.2,CONTEXT)
   self.assertEqual(height,.26)
   proof=measurement(3,1.4,offset=(.2,-.1,z*2))
   self.assertTrue(align.authorized(4,1.4,proof))
   expected=map_to_body(KNOWN,pose,height)
   changed=replace(proof,relative=proof.relative+[0.,0.,3.])
   self.assertTrue(align.authorized(4,1.4,changed))
   np.testing.assert_array_equal(expected,map_to_body(KNOWN,*align.corrected([9.6,-1.2,.1],1.4,1.4,CONTEXT)))
 def test_inconsistent_xy_translation_does_not_anchor(self):
  align=LandmarkAlignment();align.clear(CONTEXT);align.offer(measurement(),1.)
  self.assertFalse(align.offer(measurement(2,1.2,offset=(.3,-.1,-.08)),1.2));self.assertFalse(align.valid)
 def test_nonfinite_full_3d_measurement_still_rejects(self):
  from dataclasses import replace
  for field in ('relative','landmark'):
   for value in (np.nan,np.inf):
    align=LandmarkAlignment();align.clear(CONTEXT)
    point=getattr(measurement(),field).copy();point[2]=value
    m=replace(measurement(),**{field:point})
    self.assertFalse(align.qualified(m,1.));self.assertFalse(align.offer(m,1.))
   for size in (2,4):
    align=LandmarkAlignment();align.clear(CONTEXT)
    m=replace(measurement(),**{field:np.ones(size)})
    self.assertFalse(align.qualified(m,1.));self.assertFalse(align.offer(m,1.))
 def world(self):
  box=NS(index=4,initial=tuple(KNOWN),side=0,category='WRONG_PHYSICAL_CLASS',deposited_zone=None)
  other=NS(index=0,initial=(9.3,-1.5,.101),side=0,category='WRONG',deposited_zone=None)
  detector=NS(last_depth=np.full((360,640),np.nan))
  world=PerceptionWorld(None,None,NS(cargo=[box,other]),detector);world.landmark_target=4
  return world,box
 def ingest(self,world,frame,allow=True,conf=.9,relative=None):
  raw=np.array([9.6,-1.2,.1]);m=measurement(frame,frame*.2,raw)
  position=body_to_camera(m.relative if relative is None else relative)
  world.alignment_allow_commit=allow
  world.ingest([CameraDetection('medicine',position,conf,100,stamp=m.stamp,frame_id=frame)],raw,m.stamp,'localizer')
 def test_known_map_immutable_and_navigation_does_not_collect_calibration(self):
  world,box=self.world();before={k:v.tobytes() for k,v in world.landmarks.items()}
  for frame in (1,2,3):self.ingest(world,frame,allow=False)
  self.assertIsNone(world.alignment.pending);self.assertFalse(world.alignment.valid)
  self.assertIsNone(world.landmark_evidence)
  world.calibration_after_stamp=.6;world.calibration_after_frame=3
  self.ingest(world,3);self.assertFalse(world.alignment.valid)
  self.ingest(world,4);self.assertFalse(world.alignment.valid)
  self.ingest(world,5);self.assertTrue(world.alignment.valid)
  self.assertEqual(before,{k:v.tobytes() for k,v in world.landmarks.items()})
  np.testing.assert_array_equal(world.position(box),KNOWN)
  self.assertEqual(world.category(box),'medicine')
  revision=world.alignment.revision
  self.ingest(world,6,allow=False)
  self.assertEqual(world.alignment.revision,revision)
 def test_ingest_camera_z_does_not_control_xy_matching_or_grasp_height(self):
  baseline=None
  for z in (-1.,0.,1.):
   world,box=self.world()
   for frame in (1,2):
    self.ingest(world,frame,relative=measurement().relative+[0.,0.,z])
   self.assertTrue(world.alignment.valid)
   self.assertIsNotNone(world.observation(box,.4))
   self.assertEqual(world.base_height,.26)
   target=map_to_body(world.landmarks[4],world.context_pose,world.base_height)
   if baseline is None:baseline=target
   np.testing.assert_allclose(target,baseline,atol=1e-12)
 def test_reach_camera_z_change_keeps_original_pick_body_target(self):
  from dataclasses import replace
  task=self.terminal_task('settle',2.1);p=task.m.perception
  raw=p.context_pose-np.array([.2,-.1,0.]);p.landmark_evidence=measurement(8,2.1,raw)
  task.settle_context=p.alignment.context;task.settle_poses=[(1.69,p.context_pose.copy())]
  targets=[];task.m.arms.pick_body=lambda side,point:targets.append(point.copy())
  task.tick(.02);self.assertEqual(task.t.state,'reach')
  p.landmark_evidence=replace(measurement(9,2.1,raw),relative=p.landmark_evidence.relative+[0.,0.,1.])
  task.tick(.02);self.assertEqual(task.t.state,'reach')
  self.assertEqual(len(targets),2)
  np.testing.assert_array_equal(targets[0],targets[1])
  self.assertAlmostEqual(targets[1][2]+.10,-.059)
 def test_landmark_z_and_perception_height_cannot_change_pick_admission_or_reach_z(self):
  from sim.config import ARM_PICK_BODY_CENTER_Z
  for z,height in ((.101,.26),(.301,.34),(1.5,.5)):
   task=self.terminal_task('settle',2.1);p=task.m.perception
   p.landmarks={4:np.array([*KNOWN[:2],z])};p.base_height=height
   raw=p.context_pose-np.array([.2,-.1,0.]);p.landmark_evidence=measurement(8,2.1,raw)
   task.settle_context=p.alignment.context;task.settle_poses=[(1.69,p.context_pose.copy())]
   targets=[];checks=[]
   task.m.arms.pick_body=lambda side,point:targets.append(point.copy())
   task.m.arms.body_path_feasible=lambda side,point:checks.append(point.copy()) or True
   task.tick(.02);self.assertEqual(task.t.state,'reach')
   task.tick(.02);self.assertEqual(task.t.state,'reach')
   self.assertGreaterEqual(len(checks),3)
   for point in targets+checks:self.assertAlmostEqual(point[2],ARM_PICK_BODY_CENTER_Z)
 def test_fixed_pick_height_preserves_estimated_xy_and_yaw_transform(self):
  from sim.config import ARM_PICK_BODY_CENTER_Z
  for yaw in (-1.,0.,1.2):
   pose=np.array([9.8,-1.4,yaw])
   expected=map_to_body(KNOWN,pose,.26)
   for z in (.101,.501,2.):
    point=pick_target_body(np.array([*KNOWN[:2],z]),pose)
    np.testing.assert_allclose(point[:2],expected[:2],atol=1e-12)
    self.assertAlmostEqual(point[2],ARM_PICK_BODY_CENTER_Z)
 def test_low_confidence_wrong_order_ambiguity_and_retired_box_do_not_anchor(self):
  world,box=self.world()
  self.ingest(world,1,conf=.49);self.ingest(world,2,conf=.49);self.assertFalse(world.alignment.valid)
  for position in ([9.3,-1.5,.101],[9.8,-1.5,.101]):
   world,box=self.world();raw=np.array([9.,-1.5,0.]);relative=map_to_body(position,raw,.34)
   for frame in (1,2):
    world.ingest([CameraDetection('medicine',body_to_camera(relative),.9,100,stamp=frame*.2,frame_id=frame)],raw,frame*.2,'localizer')
   self.assertFalse(world.alignment.valid)
  world,box=self.world();box.side=-1;self.ingest(world,1);box.side=0;self.ingest(world,2)
  self.assertFalse(world.alignment.valid)
 def test_read_only_settle_proof_refreshes_without_mutating_anchor(self):
  world,box=self.world();self.ingest(world,1);self.ingest(world,2)
  anchor=world.alignment;revision=anchor.revision;offset=anchor.offset.copy();pending=anchor.pending
  world.alignment_readonly=True
  self.ingest(world,7,allow=False)
  now=world.landmark_evidence.stamp
  self.assertEqual(world.landmark_evidence.frame_id,7)
  self.assertTrue(anchor.authorized(4,now,world.landmark_evidence))
  self.assertFalse(anchor.authorized(4,now))
  self.assertEqual(anchor.revision,revision);self.assertIs(anchor.pending,pending)
  np.testing.assert_array_equal(anchor.offset,offset)
  from dataclasses import replace
  evidence=world.landmark_evidence
  for bad in (replace(evidence,category='tool'),replace(evidence,confidence=.49),
              replace(evidence,relative=evidence.relative+[.031,0.,0.]),
              replace(evidence,stamp=1.5),replace(evidence,frame_id=1),
              replace(evidence,stamp=now,raw_stamp=now+.01),
              replace(evidence,context=('glim',0,1))):
   self.assertFalse(anchor.authorized(4,now,bad))
 def test_stage_blocked_offer_cannot_accumulate_or_refine(self):
  anchor=anchored();state=(anchor.pending,anchor.last_stamp,anchor.last_frame,anchor.revision)
  self.assertFalse(anchor.offer(measurement(3,1.4),1.4,allow_commit=False))
  self.assertIs(anchor.pending,state[0]);self.assertEqual(state[1:],(anchor.last_stamp,anchor.last_frame,anchor.revision))
 def terminal_task(self,state='align',now=2.):
  task=PickTask.__new__(PickTask);task.cargo=NS(index=4,side=0);task.side=-1
  task.t=TaskState('pick',state=state,timeout=26.);task.phase_elapsed=0.;task.coverage_wait=0.
  task.parking_acquired=True
  anchor=anchored();pose=np.array([9.82,-1.32,0.])
  perception=NS(alignment=anchor,landmark_evidence=None,context_pose=pose,
   estimated_pose=pose,estimator_valid=True,raw_stamp=now,pose_source='localizer',
   base_height=.26,landmarks={4:KNOWN},detector=NS(frame_id=5))
  task.m=NS(perception=perception,sensor_time=now,observation=lambda c:object(),
   refresh_perception=lambda:None,cargo=NS(side_available=lambda s:True),
   arms=NS(body_path_feasible=lambda *a:True,retract=lambda *a:None,
           pick_body=lambda *a:None,is_reached=lambda *a:False))
  return task
 def test_first_stale_terminal_tick_stops_and_reacquires(self):
  for state in ('align','settle'):
   task=self.terminal_task(state,2.1);task.m.perception.context_pose=np.array([9.7,-1.32,0.])
   np.testing.assert_array_equal(task.tick(.02),0)
   self.assertEqual(task.t.state,'calibrate');self.assertEqual(task.settle_poses,[])
 def test_terminal_budgets_survive_phase_reentries(self):
  task=self.terminal_task('align',1.3)
  task.m.perception.context_pose=np.array([9.7,-1.32,0.])
  for _ in range(3):
   task.t.state='align';task.phase_elapsed=0.;task.tick(1.7)
  self.assertEqual(task.t.state,'failed')
 def test_consistent_initial_proof_authorizes_frozen_reach_without_later_visual_veto(self):
  task=self.terminal_task('settle',2.1);perception=task.m.perception
  raw=perception.context_pose-np.array([.2,-.1,0])
  perception.landmark_evidence=measurement(8,2.1,raw)
  task.settle_context=perception.alignment.context
  task.settle_poses=[(1.69,perception.context_pose.copy())]
  np.testing.assert_array_equal(task.tick(.02),0)
  self.assertEqual(task.t.state,'reach');revision=perception.alignment.revision
  # Missing/low-confidence frames do not erase the authorized bounded snapshot.
  perception.landmark_evidence=None
  for _ in range(3):task.tick(.02)
  self.assertEqual(task.t.state,'reach');self.assertEqual(perception.alignment.revision,revision)
  from dataclasses import replace
  perception.landmark_evidence=replace(measurement(9,2.1,raw),category='tool')
  task.tick(.02);self.assertEqual(task.t.state,'reach')
 def test_navigation_arrival_requires_final_feasible_unblocked_plan(self):
  for remain,index,ok,blocked,stuck,expected in (
      (.25,1,True,False,False,'approach'),(.10,0,True,False,False,'approach'),
      (.17,1,False,False,False,'approach'),(.17,1,True,True,False,'approach'),
      (.17,1,True,False,True,'approach'),(.17,1,True,False,False,'orient')):
   task=self.terminal_task('approach',1.3);task.t.approach=(9.82,-1.32)
   task._dbg_t=0.;task.replans=0;task._replan=lambda:None
   task.m.pose=np.array([9.7,-1.32,0.]);task.m.log=lambda *a:None
   task.follower=NS(plan=NS(ok=ok,points=[(9.,-1.),(9.82,-1.32)]),index=index,
    blocked=blocked,stuck=stuck,command=lambda *a,**k:(np.array([.2,.1,.1]),None,remain))
   command=task.tick(.02);self.assertEqual(task.t.state,expected)
   if expected=='orient' or stuck:np.testing.assert_array_equal(command,0)
 def test_reach_rejects_invalid_context_revision_age_and_unreachable_target(self):
  from dataclasses import replace
  for change in ('context','revision','raw_age','unreachable'):
   task=self.terminal_task('settle',2.1);p=task.m.perception
   raw=p.context_pose-np.array([.2,-.1,0.]);p.landmark_evidence=measurement(8,2.1,raw)
   task.settle_context=p.alignment.context;task.settle_poses=[(1.69,p.context_pose.copy())]
   task.tick(.02);self.assertEqual(task.t.state,'reach')
   if change=='context':p.alignment.context=('glim',0,1)
   elif change=='revision':p.alignment.revision+=1
   elif change=='raw_age':p.raw_stamp=1.
   elif change=='unreachable':task.m.arms.body_path_feasible=lambda *a:False
   else:p.landmark_evidence=replace(measurement(9,2.1,raw),relative=p.landmark_evidence.relative+[.05,0.,0.])
   np.testing.assert_array_equal(task.tick(.02),0);self.assertEqual(task.t.state,'failed',change)
 def test_pre_reach_class_change_stops_and_requires_two_new_same_class_frames(self):
  task=self.terminal_task('align',2.1);p=task.m.perception
  p.context_pose=self.workspace_pose(.48,-.08,0.)
  raw=p.context_pose-np.array([.2,-.1,0.]);changed=measurement(8,2.1,raw,category='instrument')
  p.landmark_evidence=changed;p.alignment.pending=changed
  picks=[];task.m.arms.pick_body=lambda *args:picks.append(args)
  np.testing.assert_array_equal(task.tick(.02),0)
  self.assertEqual(task.t.state,'calibrate');self.assertIsNone(p.alignment.pending)
  self.assertEqual(task.settle_poses,[]);self.assertEqual(picks,[])
  for frame,stamp in ((9,2.3),(10,2.5)):
   new=measurement(frame,stamp,raw,category='instrument')
   self.assertEqual(p.alignment.offer(new,stamp),frame==10)
   p.landmark_evidence=new;p.raw_stamp=stamp;task.m.sensor_time=stamp
   np.testing.assert_array_equal(task.tick(.02),0)
   if frame==9:self.assertEqual(task.t.state,'calibrate')
  self.assertEqual(p.alignment.accepted.category,'instrument')
  self.assertEqual(task.t.state,'reach');self.assertEqual(len(picks),1)
 def test_class_reacquisition_cannot_reset_calibration_budget(self):
  task=self.terminal_task('align',2.1);p=task.m.perception
  raw=p.context_pose-np.array([.2,-.1,0.])
  p.landmark_evidence=measurement(8,2.1,raw,category='instrument')
  task.terminal_budgets={'calibrate':4.9}
  task.tick(.02);self.assertEqual(task.t.state,'calibrate')
  task.tick(.11);self.assertEqual(task.t.state,'failed')
 def test_coordinate_control_has_no_pixel_input_and_keeps_gait_limits(self):
  command,aligned=pick_coordinate_command(KNOWN,[9.763,-1.32,0],.26,-1)
  self.assertFalse(aligned);self.assertAlmostEqual(float(command[0]),.105,places=6)
  np.testing.assert_allclose(command[1:],0,atol=1e-12)
  command,aligned=pick_coordinate_command(KNOWN,[9.82,-1.32,0],.26,-1)
  self.assertTrue(aligned);np.testing.assert_array_equal(command,0)
 def workspace_pose(self,x=.493767,y=-.079296,yaw=-.104274):
  xy=KNOWN[:2]-(rotation(yaw)@np.array([x,y,0.]))[:2]
  return np.array([*xy,yaw])
 def test_right_workspace_preserves_exact_landmark_without_lateral_steering(self):
  p=self.workspace_pose();before=KNOWN.copy()
  command,eligible=pick_coordinate_command(KNOWN,p,.309517,-1)
  self.assertTrue(eligible);np.testing.assert_array_equal(command,0)
  np.testing.assert_array_equal(KNOWN,before)
  task=self.terminal_task('align',1.3);task.m.perception.context_pose=p
  calls=[];task.m.arms.body_path_feasible=lambda side,center:calls.append((side,center.copy())) or True
  np.testing.assert_array_equal(task.tick(.02),0)
  self.assertEqual(task.t.state,'reach');self.assertEqual(calls[0][0],-1)
  np.testing.assert_allclose(calls[0][1],map_to_body(KNOWN,p,.26))
 def test_workspace_boundaries_and_invalid_estimates(self):
  for x,y,yaw,wanted in ((.455,-.1,0.,False),(.455001,-.1,0.,True),
      (.504999,-.1,0.,True),(.505,-.1,0.,False),
      (.48,-.20,0.,True),(.48,-.200001,0.,False),
      (.48,-.05,0.,True),(.48,-.049999,0.,False),
      (.48,-.1,.119999,True),(.48,-.1,.12,False),(.48,-.1,-.12,False),(.48,-.1,.120001,False),
      (.48,-.1,-.120001,False),(.694,-.079,0.,False)):
   with self.subTest(x=x,y=y,yaw=yaw):
    landmark=rotation(yaw)@np.array([x,y,.101])
    command,eligible=pick_coordinate_command(landmark,[0.,0.,yaw],.26,-1)
    self.assertEqual(eligible,wanted)
    if eligible:np.testing.assert_array_equal(command,0)
  for pose,height in (([np.nan,0,0],.26),([0,0,0],np.nan)):
   command,eligible=pick_coordinate_command(KNOWN,pose,height,-1)
   self.assertFalse(eligible);np.testing.assert_array_equal(command,0)
 def test_workspace_exit_clears_settle_and_preserves_budget(self):
  task=self.terminal_task('settle',1.3);p=task.m.perception
  task.settle_context=p.alignment.context;task.settle_poses=[(.8,p.context_pose.copy())]
  task.terminal_budgets={'settle':.7,'align':.4}
  p.context_pose=self.workspace_pose(.506,-.08,0.)
  self.assertGreater(float(np.linalg.norm(task.tick(.02))),0.)
  self.assertEqual(task.t.state,'align');self.assertEqual(task.settle_poses,[])
  self.assertAlmostEqual(task.terminal_budgets['settle'],.72)
  self.assertEqual(task.terminal_budgets['align'],.4)
 def test_workspace_requires_fresh_calibration_and_original_ik(self):
  for reason in ('precommit','unreachable'):
   task=self.terminal_task('align',1.3);p=task.m.perception
   p.context_pose=self.workspace_pose()
   if reason=='precommit':p.alignment.valid=False
   else:task.m.arms.body_path_feasible=lambda *a:False
   picks=[];task.m.arms.pick_body=lambda *a:picks.append(a)
   np.testing.assert_array_equal(task.tick(.02),0)
   self.assertEqual(task.t.state,'calibrate' if reason=='precommit' else 'failed')
   self.assertEqual(picks,[])
 def test_workspace_rechecks_original_ik_immediately_before_freeze(self):
  task=self.terminal_task('settle',2.1);p=task.m.perception
  raw=p.context_pose-np.array([.2,-.1,0.]);p.landmark_evidence=measurement(8,2.1,raw)
  task.settle_context=p.alignment.context;task.settle_poses=[(1.69,p.context_pose.copy())]
  calls=[];picks=[]
  def feasible(*args):calls.append(args);return len(calls)<2
  task.m.arms.body_path_feasible=feasible
  task.m.arms.pick_body=lambda *a:picks.append(a)
  np.testing.assert_array_equal(task.tick(.02),0)
  self.assertEqual(len(calls),2);self.assertEqual(task.t.state,'failed');self.assertEqual(picks,[])

 def test_workspace_controls_only_violating_components(self):
  for x,y,yaw,axis in ((.506,-.08,-.10,0),(.48,-.21,0.,1),(.48,-.1,.13,2)):
   command,eligible=pick_coordinate_command(KNOWN,self.workspace_pose(x,y,yaw),.26,-1)
   self.assertFalse(eligible);self.assertGreater(abs(command[axis]),.1)
   np.testing.assert_array_equal(np.delete(command,axis),0.)
 def test_broad_range_freezes_with_original_reserve_without_settle(self):
  task=self.terminal_task('align',1.3);p=task.m.perception
  p.context_pose=self.workspace_pose(.493767,-.079296,-.104274)
  calls=[]
  task.m.arms.body_path_feasible=lambda side,center:calls.append(center.copy()) or True
  np.testing.assert_array_equal(task.tick(.02),0.)
  self.assertEqual(task.t.state,'reach');self.assertEqual(len(calls),4)
  np.testing.assert_array_equal(calls[0],calls[2])
  np.testing.assert_allclose(calls[1]-calls[0],[.025,0.,0.])
  np.testing.assert_array_equal(p.landmarks[4],KNOWN)
  self.assertTrue(p.alignment_locked);self.assertFalse(p.alignment_allow_commit)
 def test_post_handoff_xy_drift_does_not_recalibrate_or_move_target(self):
  from dataclasses import replace
  task=self.terminal_task('align',1.3);p=task.m.perception
  task.tick(.02);self.assertEqual(task.t.state,'reach')
  center=task.box_center.copy();calls=[]
  task.m.arms.pick_body=lambda side,point:calls.append(point.copy())
  p.context_pose=p.context_pose+[.05,-.03,0.]
  p.landmark_evidence=replace(p.alignment.accepted,frame_id=10,stamp=1.3,
                             relative=p.alignment.accepted.relative+[.08,0.,0.])
  task.tick(.02)
  self.assertEqual(task.t.state,'reach');np.testing.assert_array_equal(calls[-1],center)
 def test_original_contact_hover_ik_rechecked_at_command(self):
  task=self.terminal_task('align',1.3);calls=[];picks=[]
  task.m.arms.body_path_feasible=lambda side,center:calls.append(center.copy()) or len(calls)<2
  task.m.arms.pick_body=lambda *a:picks.append(a)
  np.testing.assert_array_equal(task.tick(.02),0.)
  self.assertEqual(len(calls),2);self.assertEqual(task.t.state,'failed');self.assertEqual(picks,[])

if __name__=='__main__':unittest.main()
