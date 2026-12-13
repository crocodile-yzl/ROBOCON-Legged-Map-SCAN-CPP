"""Native arm/planner parity against frozen pre-migration reference.

Only this offline test executes reference Python; production adapters contain
no reference import or fallback. Real MuJoCo state backs arm and field queries.
"""
import importlib.util
import math
from pathlib import Path
import sys
import unittest
import mujoco
import numpy as np
from sim import arms as native_arm
from sim import scan_planner as native_plan
from sim.config import SCENE


def reference(name):
    path=Path(__file__).resolve().parents[1]/'native'/'migration_reference'/(name+'.py')
    spec=importlib.util.spec_from_file_location('sim._parity_reference_'+name,path)
    module=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=module
    spec.loader.exec_module(module)
    return module


arm_reference=reference('arms')
plan_reference=reference('scan_planner')


class NativeArmParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=mujoco.MjModel.from_xml_path(str(SCENE))

    def pair(self):
        a=mujoco.MjData(self.model); b=mujoco.MjData(self.model)
        mujoco.mj_forward(self.model,a);mujoco.mj_forward(self.model,b)
        return native_arm.ArmController(self.model,a),arm_reference.ArmController(self.model,b)

    def test_random_ik_fk_world_transforms(self):
        rng=np.random.default_rng(31)
        error=0.
        for side in (-1,1):
            for _ in range(100):
                p=rng.uniform([-.3,-.5,-.3],[.6,.5,.6])
                q=rng.normal(size=4);q/=np.linalg.norm(q)
                base=rng.normal(size=3)
                for function,args in [
                    ('solve_arm_body_ik',(p,side)),
                    ('solve_arm_ik',(base,q,p,side)),
                    ('arm_body_fk',(rng.normal(size=4),side)),
                    ('quat_rotate',(q,p)),('quat_rotate_inv',(q,p)),
                    ('quat_from_yaw',(float(rng.normal()),))]:
                    n=getattr(native_arm,function)(*args);r=getattr(arm_reference,function)(*args)
                    error=max(error,float(np.max(np.abs(n-r))))
                    np.testing.assert_allclose(n,r,atol=2e-12,rtol=0)
        print('arm randomized max_abs_error=',error)

    def test_controller_slew_paths_and_targets(self):
        n,r=self.pair()
        base=np.array([1.,2.,.26]);quat=native_arm.quat_from_yaw(.7)
        for controller in (n,r):controller.reset(base,quat)
        for method,args in [('pick_body',(-1,[.48,-.18,-.159])),('pick',(-1,[1.4,1.8,.101])),
                            ('place_body',(-1,[.435,-.18,-.159])),('carry',(-1,)),('retract',(-1,)),('stow',(-1,))]:
            for c in (n,r):getattr(c,method)(*args)
            for _ in range(8):
                for c in (n,r):c.step(.02,base,quat)
                for side in (-1,1):
                    np.testing.assert_allclose(n.joints(side),r.joints(side),atol=2e-12,rtol=0)
                    np.testing.assert_allclose(n.arms[side].target_joints,r.arms[side].target_joints,atol=2e-12,rtol=0)
                    self.assertEqual(n.arms[side].mode,r.arms[side].mode)
                    self.assertEqual(n.arms[side].path_index,r.arms[side].path_index)
                np.testing.assert_allclose(n.data.ctrl,r.data.ctrl,atol=2e-12,rtol=0)

    def test_feasibility_coverage_and_encoder_arrival(self):
        n,r=self.pair()
        for side in (-1,1):
            for center in ([.48,side*.18,-.159],[.7,side*.4,-.2],[.2,side*.1,.2],[float('nan'),0,0]):
                self.assertEqual(n.body_path_feasible(side,center),r.body_path_feasible(side,center))
            for c in (n,r):
                c.pick_body(side,[.4,side*.27,-.16]);a=c.arms[side]
                c.data.qpos[list(a.qpos_adrs)]=native_arm.solve_arm_body_ik(a.path[0],side)
                c.step(.02,np.array([1.,2.,.26]),np.array([1.,0,0,0]))
                self.assertEqual(a.path_index,1)
                c.data.qpos[list(a.qpos_adrs)]=native_arm.solve_arm_body_ik(a.target_cup,side)
                self.assertTrue(c.is_reached(side,.006))
            for center in ([0,0,.1],[.2,-.1,.1]):
                self.assertEqual(n.grasp_coverage(side,center),r.grasp_coverage(side,center))
            for center in ([.48,-.18,.101],[2.,3.,.101]):
                self.assertEqual(n.world_path_feasible(side,center,np.array([0.,0.,.26]),np.array([1.,0,0,0])),r.world_path_feasible(side,center,np.array([0.,0.,.26]),np.array([1.,0,0,0])))
            np.testing.assert_allclose(n.carried_box_pose(side)[0],r.carried_box_pose(side)[0],atol=1e-12)

    def test_nearest_wrap_invalid_and_mutable_state(self):
        for a in (-12.,-math.pi,math.pi,17.):
            for r in (-7.,0.,9.):self.assertAlmostEqual(native_arm.nearest_angle(a,r),arm_reference.nearest_angle(a,r),places=13)
        n,r=self.pair()
        with self.assertRaises(ValueError):n.pick_body(-1,[1,2])
        with self.assertRaises(TypeError):n.pick_body(-1,[1,2,3], extra=True)
        with self.assertRaises(TypeError):native_arm.nearest_angle(1.,2.,3.)
        n.arms[-1].mode='carry';self.assertEqual(n.arms[-1].mode,'carry')
        command=n.arms[-1].cmd_joints
        n.step(.02,np.array([0.,0.,.26]),np.array([1.,0,0,0]))
        self.assertIs(n.arms[-1].cmd_joints,command)


class NativePlanningParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=mujoco.MjModel.from_xml_path(str(SCENE));cls.data=mujoco.MjData(cls.model)
        cls.native=native_plan.ScanPlanner(cls.model,cls.data)
        cls.reference=plan_reference.ScanPlanner(cls.model,cls.data)

    def test_real_field_map_and_heading_occupancy(self):
        a,b=self.native,self.reference
        for field in ('occupancy','blocked_body','bar_body','nonbar_body','height','cover','slope'):
            np.testing.assert_allclose(getattr(a.map,field),getattr(b.map,field),atol=2e-12,rtol=0)
        np.testing.assert_array_equal(a._local,b._local)
        for n,r in zip(a._heading_grids(a.map.nonbar_body),b._heading_grids(b.map.nonbar_body)):
            np.testing.assert_array_equal(n,r)
        self.assertEqual(a.map.snapshot(),b.map.snapshot())

    def test_free_pose_exact_bars_and_segment_distance(self):
        a,b=self.native,self.reference
        rng=np.random.default_rng(7)
        for _ in range(120):
            x,y,yaw=rng.uniform([8.,-2.8,-math.pi],[13.8,2.8,math.pi])
            self.assertEqual(a.free_pose(x,y,yaw),b.free_pose(x,y,yaw))
            self.assertEqual(a.bar_free_pose(x,y,yaw),b.bar_free_pose(x,y,yaw))
        for aa,bb in [((11.2,0.),(12.,0.)),((10.,-2.),(13.,2.)),((0.,0.),(2.,0.))]:
            self.assertEqual(a._bar_segment_free(aa,bb),b._bar_segment_free(aa,bb))
        for aa,bb in [((-1.,0.),(2.,0.)),((-1.,3.),(2.,3.)),((.5,.5),(.5,.5))]:
            self.assertAlmostEqual(a._segment_box_distance2(aa,bb,(0.,0.),(1.,1.)),b._segment_box_distance2(aa,bb,(0.,0.),(1.,1.)))

    def test_planning_routes_and_obstructed_start(self):
        for start,goal in [((9.79022,-1.28247,-.101),(12.135,1.53)),((11.70088,.20495,.6804),(12.135,1.53))]:
            n=self.native.plan(start,goal);r=self.reference.plan(start,goal)
            self.assertEqual(n.ok,r.ok);self.assertTrue(n.ok)
            self.assertAlmostEqual(n.length,r.length,places=10)
            np.testing.assert_allclose(n.points,r.points,atol=2e-12,rtol=0)
            for aa,bb in zip(n.points,n.points[1:]):self.assertTrue(self.native._bar_segment_free(aa,bb))
        lo,hi=self.native.map.bar_aabbs[0];mid=(lo+hi)*.5
        self.assertFalse(self.native.plan((*mid,0.),(12.,0.)).ok)

    def test_follower_commands_and_progress(self):
        n=native_plan.ScanPathFollower(self.native);r=plan_reference.ScanPathFollower(self.reference)
        pts=[(9.7,-1.4),(10.,-1.),(10.5,-.5),(11.1,0.)]
        n.set(native_plan.PathPlan(pts,2.));r.set(plan_reference.PathPlan(pts,2.))
        for k in range(15):
            pose=(9.7+k*.025,-1.4+k*.025,.4)
            nc,nt,nr=n.command(pose);rc,rt,rr=r.command(pose)
            np.testing.assert_allclose(nc,rc,atol=1e-7,rtol=0)
            np.testing.assert_allclose(nt,rt,atol=1e-12,rtol=0)
            self.assertAlmostEqual(nr,rr,places=12)
            self.assertEqual(n.blocked,r.blocked)
        for constructor,planclass in [(native_plan.ScanPathFollower,native_plan.PathPlan),(plan_reference.ScanPathFollower,plan_reference.PathPlan)]:
            f=constructor();f.set(planclass([(0.,0.),(3.,0.)],3.))
            for _ in range(85):f.command((0.,0.,0.))
            self.assertTrue(f.stuck)
            f.clear();self.assertTrue(f.done)

    def test_blocked_horizon_brakes_then_stalls(self):
        for constructor,planclass in [(native_plan.ScanPathFollower,native_plan.PathPlan),(plan_reference.ScanPathFollower,plan_reference.PathPlan)]:
            f=constructor(self.native if constructor is native_plan.ScanPathFollower else self.reference)
            f.set(planclass([(9.,0.),(12.,0.)],3.))
            f._choose_target=lambda pose,target:(target,None)
            for _ in range(101):
                command,target,remain=f.command((9.,0.,0.))
                np.testing.assert_array_equal(command,np.zeros(3,dtype=np.float32))
                self.assertTrue(f.blocked)
            self.assertTrue(f.stuck)

    def test_native_dilation_matches_scipy(self):
        rng=np.random.default_rng(21);grid=rng.random((self.native.nx,self.native.ny))<.003
        for n in (0,1,2):np.testing.assert_array_equal(self.native._inflate(grid.copy(),n),self.reference._inflate(grid.copy(),n))


if __name__=='__main__':unittest.main()
