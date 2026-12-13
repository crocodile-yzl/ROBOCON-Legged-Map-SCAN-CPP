"""Control observations must depend on estimates/pixels, not cargo truth."""
import math
import unittest
from types import SimpleNamespace
import numpy as np
from sim.perception import CameraDetection, PerceptionWorld, camera_to_world, camera_extrinsics


class FakeDetector:
    def __init__(self):
        self.last_depth = np.full((360, 640), np.nan)
        self.last_rgb = np.zeros((360, 640, 3), np.uint8)
    def scan(self, *args):
        return []


def fake_world():
    cargo = SimpleNamespace(cargo=[SimpleNamespace(index=0, initial=(1., 0., .1), side=0,
                                                  category='food', deposited_zone=None)])
    return PerceptionWorld(None, None, cargo, FakeDetector()), cargo.cargo[0]


class VisualSourceTests(unittest.TestCase):
    def test_estimate_translation_and_yaw_are_applied(self):
        optical = np.array([.2, -.1, 1.2])
        a = camera_to_world(optical, [2., 3., 0.])
        b = camera_to_world(optical, [2.3, 2.6, 0.])
        np.testing.assert_allclose(b - a, [.3, -.4, 0])
        c = camera_to_world(optical, [2., 3., math.pi / 2])
        np.testing.assert_allclose(c[:2] - [2, 3], [-(a[1]-3), a[0]-2], atol=1e-9)

    def test_observed_class_overrides_physical_category_and_command_is_not_observation(self):
        world, cargo = fake_world()
        pose = np.array([0., 0., 0.])
        origin, rotation = camera_extrinsics(pose)
        optical = rotation.T @ (np.array(cargo.initial) - origin)
        det = CameraDetection('medicine', optical, .9, 100, (200, 200), stamp=1.)
        world.ingest([det], pose, 1.)
        self.assertEqual(cargo.category, 'food')
        self.assertEqual(world.category(cargo), 'medicine')
        self.assertTrue(world.fresh(cargo, 1.))
        world.set_position(cargo, [5., 0., .1])
        self.assertFalse(world.fresh(cargo, 1.))
        self.assertEqual(world.sources[cargo.index], 'commanded')
        self.assertEqual(world.last_seen[cargo.index], -1.)
        world.ingest([det], None, 2.)
        self.assertFalse(world.fresh(cargo, 2.))

    def test_new_missing_depth_frame_invalidates_previous_action_observation(self):
        world,cargo=fake_world()
        origin,rotation=camera_extrinsics([0.,0.,0.])
        camera=rotation.T@(np.asarray(cargo.initial)-origin)
        det=CameraDetection('food',camera,.9,100,stamp=1.)
        world.ingest([det],[0.,0.,0.],1.)
        self.assertIsNotNone(world.observation(cargo,1.))
        world.ingest([], [0.,0.,0.],1.1)
        self.assertIsNone(world.observation(cargo,1.1))
        self.assertEqual(world.category(cargo),'food')  # historical class is planning only

    def test_unknown_labels_start_unknown(self):
        world, cargo = fake_world()
        self.assertIsNone(world.category(cargo))
        self.assertFalse(world.fresh(cargo, 0.))
        self.assertEqual(world.sources[cargo.index], 'prior')

if __name__ == '__main__':
    unittest.main()


def synthetic_depth(pose,category='food',objects=()):
    """Analytic pinhole depth of ground and AABBs, no simulation metadata."""
    from sim.perception import camera_intrinsics,CAMERA_RANGE
    from sim.config import HOME
    origin,rotation=camera_extrinsics(pose)
    y,x=np.mgrid[:360,:640]
    fx,fy,cx,cy=camera_intrinsics()
    rays=np.stack(((x-cx)/fx,(y-cy)/fy,np.ones_like(x)),axis=-1)@rotation.T
    with np.errstate(divide='ignore',invalid='ignore'):
        depth=-origin[2]/rays[:,:,2]
    depth[(depth<=0)|(depth>CAMERA_RANGE)]=np.inf
    zx,zy=HOME[category]
    for zlow,zhigh,half in objects:
        lo=np.array([zx-half,zy-half,zlow]);hi=np.array([zx+half,zy+half,zhigh])
        with np.errstate(divide='ignore',invalid='ignore'):
            t1=(lo-origin)/rays;t2=(hi-origin)/rays
        enter=np.minimum(t1,t2).max(axis=-1);leave=np.maximum(t1,t2).min(axis=-1)
        valid=(leave>=enter)&(enter>0)
        depth=np.minimum(depth,np.where(valid,enter,np.inf))
    depth[~np.isfinite(depth)|(depth>CAMERA_RANGE)]=np.nan
    return depth


class ZoneDepthTests(unittest.TestCase):
    def setUp(self):
        from sim.config import HOME
        zx,zy=HOME['food']
        self.pose=np.array([zx-.8,zy,0.])

    def test_visible_empty_one_and_unseen_second_top(self):
        from sim.perception import observe_zone
        for level in (0,1,2):
            objects=() if level==0 else ((0.,level*.2,.1),)
            depth=synthetic_depth(self.pose,objects=objects)
            obs=observe_zone(depth,self.pose,'food',1.)
            # The front camera is at the second top's height, so cannot
            # measure its horizontal footprint. Preserve unknown, never one.
            self.assertEqual(obs.level,level if level<2 else None,obs)
            if level==1:
                self.assertAlmostEqual(obs.support_center[2],level*.2,places=3)
        self.assertIsNone(observe_zone(np.full((360,640),np.nan),self.pose,'food',1.).level)

    def test_floating_occlusion_partial_and_invalid_estimate_are_unknown(self):
        from sim.perception import observe_zone
        for objects in (((.1,.2,.1),),((.2,.4,.1),),((.18,.2,.18),)):
            depth=synthetic_depth(self.pose,objects=objects)
            self.assertIsNone(observe_zone(depth,self.pose,'food',1.).level,objects)
        depth=synthetic_depth(self.pose)
        depth[:,:320]=np.nan
        self.assertIsNone(observe_zone(depth,self.pose,'food',1.).level)
        self.assertIsNone(observe_zone(depth,None,'food',1.).level)

    def test_commanded_coordinates_never_become_zone_observation(self):
        from sim.config import HOME
        world,cargo=fake_world()
        zx,zy=HOME['food']
        world.set_position(cargo,[zx,zy,.1])
        self.assertIsNone(world.zone('food',1.).level)
        self.assertEqual(world.last_seen[cargo.index],-1.)


class MissionVisualGateTests(unittest.TestCase):
    def test_unobserved_category_never_selects_pick_or_done(self):
        from sim.mission import MissionController
        world,cargo=fake_world()
        manager=SimpleNamespace(cargo=[cargo],carried=[],carried_count=0)
        mission=MissionController(manager,None,None)
        mission.perception=world
        self.assertEqual(mission._decide(.02),'observe')
        self.assertFalse(mission.finished)

    def test_changed_observed_category_changes_destination(self):
        from sim.mission import MissionController
        world,cargo=fake_world()
        pose=np.array([0.,0.,0.]);origin,rot=camera_extrinsics(pose)
        det=CameraDetection('medicine',rot.T@(np.array(cargo.initial)-origin),.9,100,stamp=1.)
        world.ingest([det],pose,1.)
        manager=SimpleNamespace(cargo=[cargo],carried=[],carried_count=0)
        mission=MissionController(manager,None,None);mission.perception=world
        self.assertEqual(mission._choose_category()[1],'medicine')
        self.assertEqual(cargo.category,'food')

    def test_coordinate_alignment_uses_known_map_and_corrected_pose(self):
        from sim.mission import pick_coordinate_command
        command,aligned=pick_coordinate_command([10.,0.,.101],[9.463,.18,0.],.26,-1)
        self.assertFalse(aligned)
        self.assertGreater(command[0],.1)
        np.testing.assert_allclose(command[1:],0)
        again,_=pick_coordinate_command([110.,-30.,.101],[109.463,-29.82,0.],.26,-1)
        np.testing.assert_allclose(command,again,atol=1e-7)

    def test_timeout_does_not_bypass_freshness_gate(self):
        from sim.mission import PickTask,TaskState
        calls=[]
        task=PickTask.__new__(PickTask)
        task.cargo=SimpleNamespace(index=0,side=0)
        task.t=TaskState('pick',state='align',timeout=26.)
        task.phase_elapsed=0.;task.side=1
        task.m=SimpleNamespace(observation=lambda c:None,refresh_perception=lambda:None,sensor_time=1.,
                               perception=SimpleNamespace(estimator_valid=True,estimated_pose=np.zeros(3),context_pose=np.zeros(3),raw_stamp=1.,pose_source='localizer',alignment=SimpleNamespace(context=('localizer',0,1),valid=False)),
                               arms=SimpleNamespace(pick=lambda *args:calls.append('pick'),retract=lambda *args:None))
        command=task.tick(6.)
        self.assertEqual(task.t.state,'failed')
        self.assertEqual(calls,[])
        np.testing.assert_array_equal(command,np.zeros(3))

    def test_unknown_support_never_lowers_or_releases_on_timeout(self):
        from sim.mission import DeliverTask,TaskState
        calls=[]
        task=DeliverTask.__new__(DeliverTask)
        task.t=TaskState('deliver',state='align',timeout=30.,approach=(0.,0.))
        task.phase_elapsed=5.9;task.side=1
        task._zone_observation=lambda:None
        held=SimpleNamespace(side=1)
        task.m=SimpleNamespace(pose=np.zeros(3),refresh_perception=lambda:None,
            cargo=SimpleNamespace(carried_count=1,carried=[held]),
            arms=SimpleNamespace(place=lambda *args:calls.append('place'),
                                 carry=lambda *args:calls.append('carry')))
        command=task.tick(.2)
        self.assertEqual(task.t.state,'failed')
        self.assertNotIn('place',calls)
        np.testing.assert_array_equal(command,np.zeros(3))

    def test_truth_navigation_does_not_select_truth_for_vision(self):
        from sim.perception import select_vision_pose
        local=np.array([1.,2.,.3]);glim=np.array([2.,3.,.4])
        np.testing.assert_array_equal(select_vision_pose(glim,True,local,True),glim)
        np.testing.assert_array_equal(select_vision_pose(glim,False,local,True),local)
        self.assertIsNone(select_vision_pose(glim,False,local,False))

    def test_release_uses_held_side_not_hidden_scoring_category(self):
        from sim.cargo import CargoManager
        cargo=SimpleNamespace(index=0,side=1,category='food',dof_adr=0,
                              deposited_zone=None,deposited_full=False,stack_upper=False)
        manager=CargoManager.__new__(CargoManager)
        manager.cargo=[cargo]
        manager.grasp_active={0:0};manager.grasp_eq={(1,0):0}
        manager.data=SimpleNamespace(eq_active=np.ones(1),qvel=np.zeros(6))
        manager._collision=lambda *args:None
        manager.position=lambda c:np.array([0.,0.,.1])
        self.assertIs(manager.release('medicine',1),cargo)
        self.assertEqual(cargo.deposited_zone,'medicine')
        self.assertEqual(cargo.category,'food')
        self.assertEqual(cargo.side,0)

    def test_optical_y_increases_downwards(self):
        from sim.perception import optical_cloud
        depth=np.ones((360,640))
        cloud=optical_cloud(depth)
        self.assertGreater(cloud[300,320,1],0.)
        self.assertLess(cloud[50,320,1],0.)
        # The ROS bridge uses the same optical convention for PointCloud2.
        from pathlib import Path
        source=(Path(__file__).resolve().parents[1]/'ros2/camera_bridge.py').read_text()
        self.assertIn('y = (gallery - self.cy) / self.fy * z',source)


class ZoneSupportMemoryTests(unittest.TestCase):
    def setUp(self):
        from sim.config import HOME,ZONE_OBSERVE_STAND_OFFSET,ARM_PLACE_STAND_OFFSET,ARM_PLACE_SIDE_OFFSET
        from sim.perception import observe_zone,ZoneSupportMemory
        self.zone='food';zx,zy=HOME[self.zone]
        self.start=np.array([zx-ZONE_OBSERVE_STAND_OFFSET,zy+ARM_PLACE_SIDE_OFFSET,0.])
        self.end=np.array([zx-ARM_PLACE_STAND_OFFSET,zy+ARM_PLACE_SIDE_OFFSET,0.])
        initial=observe_zone(synthetic_depth(self.start),self.start,self.zone,1.)
        self.assertEqual(initial.level,0,initial)
        self.memory=ZoneSupportMemory(initial,self.start,self.zone,'localizer',1)

    def usable(self,depth=None,pose=None,category='food',source='localizer',epoch=1,now=2.):
        from sim.perception import observe_zone
        pose=self.end if pose is None else pose
        depth=synthetic_depth(pose) if depth is None else depth
        current=observe_zone(depth,pose,category,now)
        return self.memory.usable(depth,pose,category,source,epoch,now,current)

    def test_predicted_clipping_preserves_original_measured_stamp(self):
        from sim.perception import observe_zone
        depth=synthetic_depth(self.end)
        current=observe_zone(depth,self.end,self.zone,2.)
        self.assertEqual(current.reason,'fov_clipped')
        self.assertTrue(self.usable(depth))
        self.assertEqual(self.memory.observation.stamp,1.)

    def test_new_occluder_depth_loss_pose_source_epoch_age_change_invalidate(self):
        self.assertFalse(self.usable(synthetic_depth(self.end,objects=((.2,.4,.1),))))
        missing=synthetic_depth(self.end);missing[:]=np.nan
        self.assertFalse(self.usable(missing))
        self.assertFalse(self.usable(source='glim'))
        self.assertFalse(self.usable(epoch=2))
        self.assertFalse(self.usable(now=4.01))
        self.assertFalse(self.usable(pose=self.start+[.26,0.,0.]))
        self.assertFalse(self.usable(pose=self.start+[0.,0.,.16]))
        self.assertFalse(self.usable(category='medicine'))


class FrontCameraHeadingTests(unittest.TestCase):
    def task(self,yaw=-1.3):
        from sim.mission import PickTask,TaskState
        perception=SimpleNamespace(estimator_valid=True,estimated_pose=np.array([0.,0.,yaw]),
            context_pose=np.array([0.,0.,yaw]),pose_source='localizer',epoch=1,last_scan_time=1.,
            raw_stamp=1.,alignment=SimpleNamespace(pending=None,context=('localizer',0,1),valid=False),
            detector=SimpleNamespace(frame_id=4))
        task=PickTask.__new__(PickTask);task.cargo=SimpleNamespace(index=0,side=0)
        task.side=1;task.t=TaskState('pick',state='orient',timeout=26.)
        task.phase_elapsed=0.;task.heading_elapsed=0.
        task.m=SimpleNamespace(perception=perception,sensor_time=1.,pose=np.array([0.,0.,2.]),
            observation=lambda cargo:None,refresh_perception=lambda:None,
            arms=SimpleNamespace(retract=lambda *args:None))
        return task

    def test_heading_uses_estimate_and_never_translates_without_detection(self):
        task=self.task();command=task.tick(.02)
        self.assertEqual(tuple(command[:2]),(0.,0.))
        self.assertGreater(command[2],0.)
        self.assertLessEqual(command[2],.600001)
        task.m.perception.estimator_valid=False
        np.testing.assert_array_equal(task.tick(.02),np.zeros(3))

    def test_heading_times_out_and_needs_new_actual_frame_after_alignment(self):
        task=self.task();task.tick(4.01);self.assertEqual(task.t.state,'failed')
        task=self.task(0.);np.testing.assert_array_equal(task.tick(.02),np.zeros(3))
        self.assertEqual(task.t.state,'acquire')
        task.tick(.02);self.assertEqual(task.t.state,'acquire')
        task.m.perception.last_scan_time=1.2;task.m.perception.detector.frame_id=5;task.m.sensor_time=1.2
        task.tick(.02);self.assertEqual(task.t.state,'calibrate')
        self.assertNotEqual(task.t.state,'reach')

    def test_expired_heading_context_stops_and_front_candidates_keep_right_side(self):
        task=self.task();task.m.sensor_time=2.
        np.testing.assert_array_equal(task.tick(.02),np.zeros(3))
        task.m._pos=lambda cargo:np.array([10.,0.,.1]);task.m.cargo=SimpleNamespace(carried=[])
        approaches=task._candidate_approaches()
        self.assertEqual({side for side,goal,cost in approaches},{-1})
        from sim.config import ARM_PICK_STAND_OFFSET
        self.assertTrue(all(abs(goal[0]-(10.-ARM_PICK_STAND_OFFSET))<1e-9 for _,goal,_ in approaches))

    def test_source_or_reset_change_stops_and_requires_heading_again(self):
        for field,value in (('pose_source','glim'),('epoch',2)):
            task=self.task(0.);task.tick(.02)
            self.assertEqual(task.t.state,'acquire')
            setattr(task.m.perception,field,value)
            task.m.perception.last_scan_time=1.2;task.m.perception.detector.frame_id=5;task.m.sensor_time=1.2
            np.testing.assert_array_equal(task.tick(.02),np.zeros(3))
            self.assertEqual(task.t.state,'orient')
            task.tick(.02);self.assertEqual(task.t.state,'acquire')
            task.tick(.02);self.assertEqual(task.t.state,'acquire')

    def test_delayed_new_frame_preserves_five_seconds_for_alignment(self):
        task=self.task(0.);task.tick(.02)
        for _ in range(20):task.tick(.02)
        task.m.perception.last_scan_time=1.42;task.m.perception.detector.frame_id=5
        task.m.sensor_time=1.42
        task.tick(.02)
        self.assertEqual(task.t.state,'calibrate')
        self.assertEqual(task.phase_elapsed,0.)
        self.assertAlmostEqual(task.t.elapsed,.44)
        task.tick(4.99);self.assertEqual(task.t.state,'calibrate')
        task.tick(.02);self.assertEqual(task.t.state,'failed')

    def test_acquisition_wait_remains_in_overall_task_timeout(self):
        task=self.task(0.);task.tick(.02)
        task.t.elapsed=25.98
        task.tick(.01);self.assertEqual(task.t.state,'acquire')
        task.m.perception.last_scan_time=1.42;task.m.perception.detector.frame_id=5
        task.m.sensor_time=1.42
        task.tick(.02)
        self.assertEqual(task.t.state,'failed')
        self.assertEqual(task.t.note,'取箱超时')
