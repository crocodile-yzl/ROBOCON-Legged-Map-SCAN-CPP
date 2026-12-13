"""Native pointer owners and control-array boundaries must remain safe."""
import gc
import unittest
import weakref
import mujoco
import numpy as np
from sim.config import SCENE, POLICY
from sim.robot import SdogPolicy

class NativeRobotSafety(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.robot = SdogPolicy(self.model, self.data, POLICY)
        self.robot.reset((1., 1., .33))

    def test_raw_pointer_owners_cannot_be_replaced(self):
        for name in ('model', 'data'):
            with self.subTest(name=name), self.assertRaises(AttributeError):
                setattr(self.robot, name, None)
        mr, dr = weakref.ref(self.model), weakref.ref(self.data)
        del self.model, self.data
        gc.collect()
        self.assertIsNotNone(mr()); self.assertIsNotNone(dr())
        self.robot.infer_step(np.zeros(3, np.float32))
        self.assertEqual(self.robot.step_index, 1)

    def test_address_metadata_cannot_be_replaced(self):
        for name in ('root_joint','qpos_adr','dof_adr','base_id','belly_id',
                     'joint_ids','actuator_ids','qpos_ids','qvel_ids'):
            with self.subTest(name=name), self.assertRaises(AttributeError):
                setattr(self.robot, name, -100000)

    def test_public_index_arrays_are_detached_snapshots(self):
        for name in ('joint_ids','actuator_ids','qpos_ids','qvel_ids'):
            with self.subTest(name=name):
                snapshot = getattr(self.robot, name)
                expected = snapshot.copy()
                snapshot[:] = -100000
                np.testing.assert_array_equal(getattr(self.robot, name), expected)
        self.assertTrue(np.all(np.isfinite(self.robot.observe(np.zeros(3,np.float32)))))

    def test_invalid_control_array_replacements_are_rejected(self):
        for name in ('action', 'default'):
            for value in (np.zeros(1,np.float32),np.zeros(24,np.float32),
                          np.zeros((3,4),np.float32),np.full(12,np.nan,np.float32)):
                with self.subTest(name=name,shape=value.shape), self.assertRaises(ValueError):
                    setattr(self.robot,name,value)
            self.assertEqual(getattr(self.robot,name).shape,(12,))
            self.assertTrue(np.all(np.isfinite(getattr(self.robot,name))))

    def test_replacement_is_owned_and_normalizes_strides(self):
        for name in ('action','default'):
            with self.subTest(name=name):
                source=np.arange(24,dtype=np.float32)[::2]
                expected=source.copy();setattr(self.robot,name,source)
                self.assertTrue(getattr(self.robot,name).flags.c_contiguous)
                source[:]=np.nan
                np.testing.assert_array_equal(getattr(self.robot,name),expected)

    def test_inplace_resize_rejected_before_native_reads(self):
        self.robot.action.resize((1,),refcheck=False)
        with self.assertRaisesRegex(ValueError,'action'):
            self.robot.observe(np.zeros(3,np.float32))

    def test_inplace_dtype_changes_rejected(self):
        for name in ('action','default'):
            with self.subTest(name=name):
                value=getattr(self.robot,name)
                value.dtype=np.int32
                with self.assertRaisesRegex(ValueError,name):
                    self.robot.observe(np.zeros(3,np.float32))
                setattr(self.robot,name,np.zeros(12,np.float32))

    def test_pre_callback_cannot_invalidate_array_bounds(self):
        def pre(): self.robot.default.resize((1,),refcheck=False)
        with self.assertRaisesRegex(ValueError,'default'):
            self.robot.infer_step(np.zeros(3,np.float32),pre_step=pre)
        self.assertEqual(self.data.time,0.)
        self.assertEqual(self.robot.step_index,0)

if __name__ == '__main__': unittest.main()
