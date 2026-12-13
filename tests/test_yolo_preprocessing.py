"""Uniform input scaling contract with independent forward-coordinate oracles."""
import sys,unittest,hashlib
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path[:0]=[str(R),str(R/'tests')]
from sim.yolo_detector import OBB,decode,rotated_iou
from sim.perception import reconstruct_cube_detections,camera_to_body
from test_grasp_geometry import synthetic,seed
from sim.yolo_detector import prepare_input,decode_content,YoloOBBDetector

def raw_boxes(boxes,gain,padding):
 raw=np.zeros((1,9,len(boxes)),dtype=np.float64)
 for i,b in enumerate(boxes):
  raw[0,:4,i]=[b.cx*gain+padding[0],b.cy*gain+padding[1],b.w*gain,b.h*gain]
  raw[0,4+b.class_id,i]=b.confidence;raw[0,8,i]=b.angle
 return raw

class UniformAffineInverseTests(unittest.TestCase):
 def test_centers_sizes_angles_corners_roundtrip_odd_and_nonsquare_images(self):
  for shape in ((360,640),(359,641),(777,321),(1080,1920)):
   h,w=shape;_,gain,pad=prepare_input(np.zeros((*shape,3),np.uint8))
   self.assertAlmostEqual(gain,.85*640/max(shape))
   for category in range(4):
    for cx,cy in ((0,0),(w-1,0),(0,h-1),(w-1,h-1),(w*.37,h*.62)):
     for angle in (0.,.37,-.8,1.5):
      with self.subTest(shape=shape,category=category,center=(cx,cy),angle=angle):
       source=OBB(cx,cy,71.3,43.7,angle,.9,category)
       out=decode_content(raw_boxes([source],gain,pad),shape,gain,pad)
       self.assertEqual(len(out),1);target=out[0]
       np.testing.assert_allclose([target.cx,target.cy,target.w,target.h],[cx,cy,71.3,43.7],atol=1e-10)
       np.testing.assert_allclose(target.corners(),source.corners(),atol=1e-10)
       self.assertEqual(target.angle,angle);self.assertEqual(target.class_id,category)
 def test_edge_crossing_corners_are_not_individually_clipped(self):
  shape=(359,641);_,gain,pad=prepare_input(np.zeros((*shape,3),np.uint8))
  source=OBB(1.2,1.8,80.4,59.6,.6,.9,2)
  self.assertTrue(np.any(source.corners()<0))
  target=decode_content(raw_boxes([source],gain,pad),shape,gain,pad)[0]
  np.testing.assert_allclose(target.corners(),source.corners(),atol=1e-10)
 def test_padding_only_boxes_removed_before_same_class_nms(self):
  shape=(360,640);_,gain,pad=prepare_input(np.zeros((*shape,3),np.uint8))
  edge=OBB(20.,1.,80.,60.,0.,.9,1);padding=OBB(20.,-1.,80.,60.,0.,.99,1)
  self.assertGreater(rotated_iou(edge,padding),.45)
  raw=raw_boxes([padding,edge],gain,pad)
  # Existing NMS would keep only the stronger padding box and lose edge.
  self.assertEqual(len(decode(raw,(640,640))),1)
  out=decode_content(raw,shape,gain,pad)
  self.assertEqual(len(out),1);self.assertAlmostEqual(out[0].confidence,.9)
  np.testing.assert_allclose(out[0].corners(),edge.corners(),atol=1e-10)
  for source in (OBB(-1,100,40,40,0,.9,0),OBB(100,-1,40,40,0,.9,0),OBB(640,100,40,40,0,.9,0),OBB(100,360,40,40,0,.9,0)):
   self.assertEqual(decode_content(raw_boxes([source],gain,pad),shape,gain,pad),[])
 def test_recovered_boxes_sample_original_axial_depth_all_classes(self):
  center=np.array([.7,-.18,-.16]);depth=synthetic([center]);before=hashlib.sha256(depth.tobytes()).hexdigest()
  _,gain,pad=prepare_input(np.zeros((360,640,3),np.uint8))
  for category in range(4):
   source=seed(center,0,category)
   boxes=decode_content(raw_boxes([source],gain,pad),depth.shape,gain,pad)
   found=reconstruct_cube_detections(boxes,depth)
   self.assertEqual(len(found),1)
   self.assertEqual(found[0].category,source.category)
   np.testing.assert_allclose(camera_to_body(found[0].position),center,atol=.004)
  self.assertEqual(hashlib.sha256(depth.tobytes()).hexdigest(),before)
 def test_preprocessing_is_single_inference_with_gray_padding(self):
  rgb=np.full((359,641,3),(31,63,127),np.uint8);tensor,gain,pad=prepare_input(rgb)
  self.assertEqual(tensor.shape,(1,3,640,640));self.assertEqual(tensor.dtype,np.float32)
  np.testing.assert_allclose(tensor[0,:,0,0],114/255,atol=1e-7)
  np.testing.assert_allclose(tensor[0,:,320,320],[31/255,63/255,127/255],atol=1e-7)
  class Session:
   calls=0
   def run(self,outputs,inputs):
    self.calls+=1;np.testing.assert_allclose(inputs['images'],tensor)
    return [raw_boxes([OBB(200,100,30,20,.3,.9,3)],gain,pad)]
  session=Session();yolo=NS(session=session,input_name='images',confidence=.25,iou=.45)
  result=YoloOBBDetector.predict(yolo,rgb);self.assertEqual(session.calls,1);self.assertEqual(len(result),1)
  self.assertAlmostEqual(result[0].cx,200);self.assertAlmostEqual(result[0].cy,100)

if __name__=='__main__':unittest.main(verbosity=2)
