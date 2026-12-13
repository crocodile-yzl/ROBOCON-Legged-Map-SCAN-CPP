"""Frozen-state and actual native ONNX/callback parity against the frozen pre-migration oracle."""
import importlib.util,json,sys,unittest
from pathlib import Path
import mujoco,numpy as np
from sim.config import SCENE,POLICY
from sim.robot import SdogPolicy
from sim._native import control
spec=importlib.util.spec_from_file_location('original_robot',Path(__file__).resolve().parents[1]/'native/migration_reference/robot.py')
ref=importlib.util.module_from_spec(spec);spec.loader.exec_module(ref)
METRICS={}
class Parity(unittest.TestCase):
 def setUp(self):
  self.model=mujoco.MjModel.from_xml_path(str(SCENE));self.a=mujoco.MjData(self.model);self.b=mujoco.MjData(self.model)
  self.native=SdogPolicy(self.model,self.a,POLICY);self.ref=ref.SdogPolicy(self.model,self.b,POLICY)
  self.native.reset((1,1,.33),.3);self.ref.reset((1,1,.33),.3)
 def equal(self,k,x,y,tol):
  error=float(np.max(np.abs(np.asarray(x)-np.asarray(y))));METRICS[k]=max(METRICS.get(k,0),error);self.assertLessEqual(error,tol,k)
 def test_frozen_and_onnx(self):
  rng=np.random.default_rng(20261205)
  commands=[np.array(c,np.float32) for c in [[0,0,0],[.3,-.1,.2],[-.1,.2,-.3],[0,0,0],[.7,0,.2],[0,.1,0]]]
  for index,cmd in enumerate(commands):
   # Frozen matching state is independently supplied before every inference.
   self.b.qpos[:]=self.a.qpos;self.b.qvel[:]=self.a.qvel;self.b.ctrl[:]=self.a.ctrl;self.b.time=self.a.time;mujoco.mj_forward(self.model,self.b)
   self.equal('observe',self.native.observe(cmd),self.ref.observe(cmd),0)
   self.native.infer_step(cmd);self.ref.infer_step(cmd)
   self.equal('history',self.native.history,self.ref.history,0)
   self.equal('action',self.native.action,self.ref.action,2e-6)
   self.equal('ctrl',self.a.ctrl,self.b.ctrl,2e-5)
   self.equal('qpos',self.a.qpos,self.b.qpos,2e-8)
   self.equal('qvel',self.a.qvel,self.b.qvel,2e-6)
   self.assertEqual(self.native.step_index,self.ref.step_index)
  self.assertEqual(self.native.runtime_version,'1.32.0');self.assertEqual(self.native.backend,'cpp')
 def test_gait_reset(self):
  for idx in [0,1,29,30,31,999,-1]:
   self.native.step_index=idx;self.ref.step_index=idx
   for cmd in [[0,0,0],[.1,0,0],[0,0,.1],[.1000001,0,0],[.06,.08,0],[0,0,-.2]]:
    cmd=np.array(cmd,np.float32);self.equal('gait',self.native.observe(cmd),self.ref.observe(cmd),0)
  self.native.infer_step(np.ones(3,np.float32));self.native.yaw_rate_world();self.native.reset((2,3,.31),-.4)
  self.assertIsNone(self.native.history);self.assertIsNone(self.native._last_yaw);self.assertEqual(self.native.step_index,0);np.testing.assert_array_equal(self.native.action,0)
  self.ref.reset((2,3,.31),-.4);self.equal('reset_qpos',self.a.qpos,self.b.qpos,0)
 def test_callbacks(self):
  events=[]
  def pre():events.append(('pre',round(self.a.time,6),self.native.step_index))
  def post():events.append(('post',round(self.a.time,6),self.native.step_index))
  self.native.infer_step(np.zeros(3,np.float32),pre,post)
  self.assertEqual(len(events),20)
  for i in range(10):self.assertEqual(events[2*i],('pre',round(.002*i,6),0));self.assertEqual(events[2*i+1],('post',round(.002*(i+1),6),0))
  self.assertEqual(self.native.step_index,1)
 def test_callback_exceptions(self):
  for phase in ['pre','post']:
   self.native.reset((1,1,.33));self.a.time=0;calls=[]
   def pre():
    calls.append('pre')
    if phase=='pre' and calls.count('pre')==3:raise RuntimeError('boundary')
   def post():
    calls.append('post')
    if phase=='post' and calls.count('post')==2:raise RuntimeError('boundary')
   with self.assertRaisesRegex(RuntimeError,'boundary'):self.native.infer_step(np.zeros(3,np.float32),pre,post)
   self.assertAlmostEqual(self.a.time,.004);self.assertEqual(self.native.step_index,0);self.assertEqual(calls.count('post'),2)
 def test_python_owner_lifetime(self):
  import gc,weakref
  mr=weakref.ref(self.model);dr=weakref.ref(self.a)
  del self.ref,self.model,self.a,self.b
  gc.collect();self.assertIsNotNone(mr());self.assertIsNotNone(dr())
  self.native.infer_step(np.zeros(3,np.float32));self.assertEqual(self.native.step_index,1)
 def test_helpers_pd(self):
  rng=np.random.default_rng(12)
  for _ in range(20):
   q=rng.normal(size=4);q/=np.linalg.norm(q);v=rng.normal(size=12)*40;t=rng.normal(size=12);p=rng.normal(size=12)
   self.equal('gravity',control.projected_gravity(q),ref.projected_gravity(q),0)
   self.equal('matrix',control.quat_to_matrix(q),ref.quat_to_matrix(q),1e-15)
   self.equal('velocity',control.velocity_body(v,q),ref.velocity_body(v,q),2e-5)
   self.equal('pd',control.pd_control(t,p,v),ref.pd_control(t,p,v),1e-14)
if __name__=='__main__':
 result=unittest.main(exit=False)
 print(json.dumps(METRICS,indent=2))
 sys.exit(not result.result.wasSuccessful())
