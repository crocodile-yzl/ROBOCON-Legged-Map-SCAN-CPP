"""Tight barrier rasterization keeps the original continuous robot footprint."""
import math
import unittest
from unittest.mock import patch
import mujoco
import numpy as np
from sim.config import SCENE
from sim.scan_planner import SpatialMap,ScanPlanner,ScanPathFollower,_geom_aabb,TwinCylinder


class BarInflationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=mujoco.MjModel.from_xml_path(str(SCENE));cls.data=mujoco.MjData(cls.model)
        cls.planner=ScanPlanner(cls.model,cls.data)

    def synthetic(self,overlap=False):
        wall='<geom name="extra_wall_overlap" type="box" pos="1 1 .3" size=".01 .01 .2"/>' if overlap else ''
        model=mujoco.MjModel.from_xml_string('<mujoco><worldbody>'
            '<geom name="extra_bar_thin" type="box" pos="1.035 1 .3" size=".005 .4 .2"/>'
            +wall+'</worldbody></mujoco>')
        return ScanPlanner(model,mujoco.MjData(model))

    def test_physical_75mm_bar_is_one_column_not_three(self):
        p=self.planner;m=p.map
        widths=[]
        for lo,hi in m.bar_aabbs:
            widths.append(hi[0]-lo[0])
            first,last=m._tight_axis(lo[0],hi[0],m.x0,m.nx)
            self.assertEqual(last-first+1,1)
            oldfirst=int(np.floor((lo[0]-m.x0)/m.res));oldlast=int(np.ceil((hi[0]-m.x0)/m.res))
            self.assertEqual(oldlast-oldfirst+1,3)
        self.assertTrue(widths)
        np.testing.assert_allclose(widths,.075)
        np.testing.assert_array_equal(m.blocked_body,m.bar_body|m.nonbar_body)
        self.assertEqual(p.body.radius,.235);self.assertEqual(p.body.offset,.15)
        np.testing.assert_array_equal(p._local,TwinCylinder(.235,.15).samples())

    def test_subcell_bar_never_disappears(self):
        p=self.synthetic();m=p.map
        self.assertGreater(m.bar_body.sum(),0)
        self.assertEqual(np.count_nonzero(m.bar_body.any(axis=1)),1)
        self.assertFalse(p.bar_free_pose(1.035,1.,0.))

    def test_nonbar_overlap_and_retry_inflation_are_retained_independently(self):
        p=self.synthetic(overlap=True);m=p.map
        self.assertTrue(np.any(m.bar_body&m.nonbar_body))
        i,j=m.to_cell(1.,1.)
        self.assertTrue(m.nonbar_body[i,j])
        # Nonbar keeps floor/ceil inclusive raster, including overlap with bar.
        expected=np.zeros_like(m.nonbar_body)
        i0=max(0,int(np.floor((.99-m.x0)/m.res)));i1=min(m.nx-1,int(np.ceil((1.01-m.x0)/m.res)))
        j0=max(0,int(np.floor((.99-m.y0)/m.res)));j1=min(m.ny-1,int(np.ceil((1.01-m.y0)/m.res)))
        expected[i0:i1+1,j0:j1+1]=True
        np.testing.assert_array_equal(m.nonbar_body,expected)
        original=p._heading_grids;bases=[]
        def capture(base,*args,**kwargs):
            bases.append(base.copy());return original(base,*args,**kwargs)
        with patch.object(p,'_heading_grids',side_effect=capture):
            plan=p.plan((-4.,0.,0.),(-3.,0.),extra_clearance=1)
        self.assertTrue(plan.ok)
        np.testing.assert_array_equal(bases[0][i-3:i+4,j-3:j+4],
                                    p._inflate(m.nonbar_body,1)[i-3:i+4,j-3:j+4])

    def test_true_bar_collision_survives_empty_grid_and_clear_start_multiple_yaws(self):
        p=self.synthetic();empty=np.zeros_like(p.map.blocked_body)
        for yaw in (0.,.6,math.pi/2,-1.2):
            pose=(1.035-.15*math.cos(yaw),1.-.15*math.sin(yaw),yaw)
            self.assertFalse(p.free_pose(*pose,grid=empty))
            plan=p.plan(pose,(2.5,1.),clear_start=True,extra_clearance=1)
            self.assertFalse(plan.ok)
            self.assertIn('真实拦车杆',p.last_failure)

    def test_sweep_fastpath_and_segment_cannot_cross_real_bar(self):
        p=self.synthetic();f=ScanPathFollower(p)
        f._local_grid=np.zeros_like(p.map.blocked_body);f._local_origin=(0,0)
        self.assertFalse(f._sweep_free((0.,1.,0.),(2.,1.)))
        self.assertFalse(p._segment_free((0.,1.),(2.,1.),np.zeros_like(p.map.blocked_body)))
        self.assertFalse(p._bar_segment_free((0.,.8),(2.,.8)))
        self.assertTrue(p._bar_segment_free((0.,0.),(2.,0.)))

    def test_original_first_cycle_poses_replan_without_bar_extra_inflation(self):
        p=self.planner
        initial=np.array([9.790221688124738,-1.2824753539270046,-.10106672904198799])
        stalled=np.array([11.700880859,.2049461418,.6804236076])
        for pose in (initial,stalled,np.r_[stalled[:2],0.]):
            self.assertTrue(p.free_pose(*pose))
            for extra in (0,1):
                plan=p.plan(pose,(12.135,1.53),extra_clearance=extra)
                self.assertTrue(plan.ok,getattr(p,'last_failure',''))
                for a,b in zip(plan.points,plan.points[1:]):
                    self.assertTrue(p._bar_segment_free(a,b))
        self.assertTrue(p._segment_free((11.2,0.),(12.,0.),p.map.nonbar_body))

if __name__=='__main__':unittest.main()
