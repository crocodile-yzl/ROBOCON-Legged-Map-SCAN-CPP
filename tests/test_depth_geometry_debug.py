"""Opt-in geometry calibration is explicit, unclassified and independent of YOLO."""
import unittest
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from sim.perception import (depth_geometry_detections,DepthBoxDetector,CameraDetection,
    PerceptionWorld,KnownBoxesWorld,body_to_camera,deduplicate_depth_candidates)
from sim.landmark_localization import LandmarkAlignment
from test_landmark_localization import measurement,CONTEXT,KNOWN
from test_grasp_geometry import synthetic

class DepthDebugTests(unittest.TestCase):
 def test_frozen_failed_near_depth_is_supported_without_rgb(self):
  depth=np.load(Path(__file__).parent/'fixtures/depth_debug/failed_near.npz')['depth']
  found=depth_geometry_detections(depth,stamp=1.,frame_id=1)
  self.assertEqual(len(found),1)
  self.assertEqual(found[0].source,'depth_geometry');self.assertTrue(found[0].geometry_supported)
  self.assertEqual(found[0].category,'debug_depth');self.assertEqual(found[0].category_source,'bypassed')
  self.assertEqual(found[0].confidence,0.);self.assertIsNone(found[0].obb)
 def test_debug_does_not_initialize_or_predict_yolo_with_missing_weights(self):
  with patch('sim.perception.YoloOBBDetector',side_effect=AssertionError('model must not load')):
   detector=DepthBoxDetector(None,NS(time=1.),'/absent/weights.onnx',debug_known_boxes=True)
   depth=synthetic([np.array([.7,-.18,-.16])])
   detector._render=lambda *a:(np.zeros((360,640,3),np.uint8),depth)
   self.assertTrue(detector.scan([0,0,.26],[1,0,0,0]))
   self.assertEqual(detector.last_obbs,[])
 def test_plain_planes_and_invalid_depth_reject(self):
  for value in (np.nan,0.,-.2,.5):
   self.assertEqual(depth_geometry_detections(np.full((360,640),value)),[])
 def test_dedup_requires_all_pair_agreement_and_preserves_independent_neighbors(self):
  def det(x):return CameraDetection('debug_depth',np.array([x,0.,1.]),0.,100,
       source='depth_geometry',geometry_supported=True,category_source='bypassed')
  self.assertEqual(len(deduplicate_depth_candidates([det(0.),det(.015)])),1)
  self.assertEqual(len(deduplicate_depth_candidates([det(0.),det(.015),det(.03)])),2)
  self.assertEqual(len(deduplicate_depth_candidates([det(0.),det(.20)])),2)
 def test_alignment_requires_opt_in_and_cannot_mix_measurement_sources(self):
  m=replace(measurement(),category='debug_depth',confidence=0.,source='depth_geometry',
            geometry_supported=True,category_source='bypassed')
  normal=LandmarkAlignment();normal.clear(CONTEXT);self.assertFalse(normal.qualified(m,1.))
  debug=LandmarkAlignment(allow_depth_geometry=True);debug.clear(CONTEXT)
  for bad in (replace(m,geometry_supported=False),replace(m,category='medicine'),replace(m,confidence=1.)):
   self.assertFalse(debug.qualified(bad,1.))
  self.assertFalse(debug.offer(m,1.));self.assertTrue(debug.offer(replace(m,frame_id=2,stamp=1.2,raw_stamp=1.2),1.2))
  self.assertFalse(debug.authorized(4,1.2,measurement(3,1.2)))
  debug.clear(CONTEXT);debug.offer(measurement(),1.)
  self.assertFalse(debug.offer(replace(m,frame_id=2,stamp=1.2,raw_stamp=1.2),1.2))
 def world(self):
  cargo=NS(index=4,initial=tuple(KNOWN),side=0,deposited_zone=None,category='medicine',body_id=0)
  other=NS(index=0,initial=(9.3,-1.5,.101),side=0,deposited_zone=None,category='food',body_id=1)
  detector=NS(debug_known_boxes=True,last_depth=np.full((360,640),np.nan))
  manager=NS(cargo=[cargo,other],position=lambda c:np.array(c.initial),data=NS(xquat=np.array([[1.,0,0,0],[1.,0,0,0]]),eq_active=np.zeros(2,dtype=int)),grasp_active={},grasp_eq={},eq_active=np.array([],dtype=int))
  w=KnownBoxesWorld(None,None,manager,detector);w.landmark_target=4
  w.freeze_landmark(cargo)
  return w,cargo
 def detection(self,frame,offset=(0.,0.,0.)):
  m=measurement(frame,frame*.2)
  return CameraDetection('debug_depth',body_to_camera(m.relative+offset),0.,100,stamp=m.stamp,
    frame_id=frame,source='depth_geometry',geometry_supported=True,category_source='bypassed',debug_known_index=4)
 def test_provenance_propagates_and_multiple_target_groups_are_ambiguous(self):
  w,cargo=self.world();raw=measurement().raw_pose
  before={k:v.tobytes() for k,v in w.landmarks.items()}
  for frame in (1,2):w.ingest([self.detection(frame)],raw,frame*.2,'localizer')
  self.assertTrue(w.alignment.valid);obs=w.observation(cargo,.4)
  self.assertEqual(obs.source,'box_truth_debug');self.assertEqual(obs.category_source,'box_truth_debug')
  self.assertIsNone(obs.confidence);self.assertEqual(obs.category,'medicine')
  proof=w.landmark_evidence
  self.assertEqual(proof.source,'depth_geometry');self.assertEqual(proof.landmark_source,'box_truth_debug')
  self.assertEqual(proof.confidence,0.);self.assertTrue(proof.geometry_supported)
  self.assertEqual(w.snapshot()[0]['source'],'box_truth_debug')
  self.assertEqual(before,{k:v.tobytes() for k,v in w.landmarks.items()})
  w,cargo=self.world()
  for frame in (1,2):w.ingest([self.detection(frame),self.detection(frame,(.05,0,0))],raw,frame*.2,'localizer')
  self.assertFalse(w.alignment.valid);self.assertIsNone(w.landmark_evidence)
  self.assertEqual(w.observation(cargo,.4).source,'box_truth_debug')

if __name__=='__main__':unittest.main()
