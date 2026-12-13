"""Relative visual grasp contract; simulator truth appears only as offline FK oracle."""
import unittest
from types import SimpleNamespace
import mujoco
import numpy as np
from sim.config import SCENE
from sim.arms import ArmController, quat_rotate_inv, solve_arm_body_ik
from sim.perception import body_to_camera


class RelativeVisualArmTests(unittest.TestCase):
    def setUp(self):
        self.model=mujoco.MjModel.from_xml_path(str(SCENE))
        self.data=mujoco.MjData(self.model)
        self.arms=ArmController(self.model,self.data)

    def test_camera_to_body_round_trip_both_flanks(self):
        from sim.perception import camera_to_body
        for side in (-1,1):
            point=np.array([.42,side*.28,-.16])
            np.testing.assert_allclose(camera_to_body(body_to_camera(point)),point,atol=1e-12)
            self.assertEqual(np.sign(camera_to_body(body_to_camera(point))[1]),side)

    def test_fixed_ground_pick_contact_hover_and_forward_reserve_original_ik(self):
        from sim.config import ARM_PICK_BASE_HEIGHT,ARM_PICK_BODY_CENTER_Z,ARM_HOVER_HEIGHT
        from sim.mission import pick_target_body
        self.assertAlmostEqual(ARM_PICK_BASE_HEIGHT,.260)
        self.assertAlmostEqual(ARM_PICK_BODY_CENTER_Z,-.159)
        for z in (.101,.301,1.):
            center=pick_target_body(np.array([.48,-.08,z]),np.zeros(3))
            for dx in (0.,.025):
                target=center+np.array([dx,0.,0.])
                self.assertTrue(self.arms.body_path_feasible(-1,target))
                self.arms.pick_body(-1,target)
                arm=self.arms.arms[-1]
                self.assertAlmostEqual(arm.target_cup[2],-.059)
                self.assertAlmostEqual(arm.path[0][2],.061)
                self.assertAlmostEqual(arm.path[0][2]-arm.target_cup[2],ARM_HOVER_HEIGHT)

    def test_encoder_fk_matches_offline_mujoco_with_nonzero_wrist(self):
        for side in (-1,1):
            for joints in ([.7,-.6,1.2,-.3],[-.4,-1.,.8,.9],[.2,.3,-.5,.6]):
                arm=self.arms.arms[side]
                self.data.qpos[list(arm.qpos_adrs)]=joints
                mujoco.mj_forward(self.model,self.data)
                base=self.model.body('base_link').id
                expected=quat_rotate_inv(self.data.xquat[base],self.data.site_xpos[arm.cup_site]-self.data.xpos[base])
                np.testing.assert_allclose(self.arms.cup_body(side),expected,atol=1e-10)

    def test_body_path_and_ik_ignore_world_pose_and_world_site(self):
        # Replacing the world cup accessor with a bomb covers path progression,
        # IK and arrival. Only measured arm qpos may drive body-space feedback.
        self.arms.cup_world=lambda side: (_ for _ in ()).throw(AssertionError('world cup leaked'))
        for side in (-1,1):
            arm=self.arms.arms[side]
            self.arms.pick_body(side,[.40,side*.27,-.16])
            self.assertEqual(arm.target_frame,'body')
            self.arms.step(.02,np.array([0.,0.,.26]),np.array([1.,0.,0.,0.]))
            first=arm.target_joints.copy();path=[p.copy() for p in arm.path]
            self.arms.step(.02,np.array([100.,-7.,5.]),np.array([0.,0.,0.,1.]))
            np.testing.assert_allclose(arm.target_joints,first,atol=1e-12)
            for a,b in zip(path,arm.path):np.testing.assert_array_equal(a,b)
            self.assertFalse(self.arms.is_reached(side,.006))

    def test_target_frame_switch_rebuilds_path_and_body_updates_keep_descent(self):
        arm=self.arms.arms[1]
        self.arms.pick_body(1,[.40,.27,-.16]);arm.path_index=1
        self.arms.pick_body(1,[.405,.275,-.165])
        self.assertEqual(arm.path_index,1)
        self.arms.pick(1,[.405,.275,-.165])
        self.assertEqual(arm.target_frame,'world');self.assertEqual(arm.path_index,0)
        arm.path_index=1
        self.arms.pick_body(1,[.405,.275,-.165])
        self.assertEqual(arm.target_frame,'body');self.assertEqual(arm.path_index,0)

    def test_hover_progress_and_arrival_use_encoders_at_any_base_height(self):
        arm=self.arms.arms[1]
        self.arms.pick_body(1,[.40,.27,-.16])
        self.arms.cup_world=lambda side: (_ for _ in ()).throw(AssertionError('world site leaked'))
        self.data.qpos[list(arm.qpos_adrs)]=solve_arm_body_ik(arm.path[0],1)
        self.arms.step(.02,np.array([1.,2.,.34]),np.array([1.,0.,0.,0.]))
        self.assertEqual(arm.path_index,1)
        self.data.qpos[list(arm.qpos_adrs)]=solve_arm_body_ik(arm.target_cup,1)
        self.assertTrue(self.arms.is_reached(1,.006))
        root=self.model.joint('root').qposadr[0]
        self.data.qpos[root:root+3]=[100.,-9.,.26]
        self.data.qpos[root+3:root+7]=[0.,0.,0.,1.]
        mujoco.mj_forward(self.model,self.data)
        self.assertTrue(self.arms.is_reached(1,.006))

    def test_fixed_map_target_uses_same_estimated_height_frame(self):
        from sim.landmark_localization import map_to_body
        from sim.perception import camera_to_world
        for yaw in (-1.,0.,.8):
            pose=np.array([9.,-1.,yaw]);height=.26
            relative=np.array([.48,-.18,-.16]);optical=body_to_camera(relative)
            landmark=camera_to_world(optical,pose,height)
            np.testing.assert_allclose(map_to_body(landmark,pose,height),relative,atol=1e-12)
            self.arms.pick_body(-1,map_to_body(landmark,pose,height))
            first=self.arms.arms[-1].target_cup.copy()
            self.data.qpos[:3]=[100.,-900.,5.]
            self.arms.pick_body(-1,map_to_body(landmark,pose,height))
            np.testing.assert_array_equal(self.arms.arms[-1].target_cup,first)


if __name__=='__main__':unittest.main()
