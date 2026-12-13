"""Deterministic snapshots against the frozen, nonproduction Python reference.

These tests load the reference only as an oracle. Production sim.mission is a
constructor facade and its methods execute the compiled C++ state machines.
"""
import importlib.machinery
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

from sim import mission as native
from sim.config import HOME, STORAGE
from sim.scan_planner import PathPlan


def load_reference():
    name = 'sim._mission_reference_parity'
    path = Path(__file__).resolve().parents[1] / 'native/reference/mission.py.txt'
    loader = importlib.machinery.SourceFileLoader(name, str(path))
    spec = importlib.util.spec_from_loader(name, loader)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    loader.exec_module(mod)
    # ObstacleTour has the same retained services as app, with no app loop import.
    tour_path = path.with_name('obstacle_tour.py.txt')
    from sim.config import OBSTACLE_ROUTE, OBSTACLE_CHECKPOINT_RADIUS
    mod.OBSTACLE_ROUTE = OBSTACLE_ROUTE
    mod.OBSTACLE_CHECKPOINT_RADIUS = OBSTACLE_CHECKPOINT_RADIUS
    exec(compile(tour_path.read_text(), str(tour_path), 'exec'), mod.__dict__)
    return mod


reference = load_reference()


def blank(cls, **attrs):
    obj = cls.__new__(cls)
    obj.__dict__.update(attrs)
    return obj


class Cargo:
    def __init__(self):
        self.cargo = [NS(index=i, initial=(x,y,.101), side=0,
                         category='food', deposited_zone=None, storage_departed=False,
                         body_id=i) for i,(x,y,_) in enumerate(STORAGE)]
        self.positions = {c.index:np.asarray(c.initial).copy() for c in self.cargo}
    @property
    def carried(self): return [c for c in self.cargo if c.side]
    @property
    def carried_count(self): return len(self.carried)
    def position(self,c): return self.positions[c.index].copy()
    def side_available(self,side): return not any(c.side==side for c in self.carried)
    def attach(self,c,side): c.side=side
    def release(self,category,side):
        c = next((c for c in self.carried if c.category==category and c.side==side),None)
        if c is not None: c.side=0;c.deposited_zone=category
        return c


def planner():
    p=NS(stats={'local_blocked':0},body=NS(radius=.2,offset=.25),free_pose=lambda *_:True)
    p.map=NS(x0=0.,x1=20.,y0=-3.,y1=3.,bar_aabbs=[
        (np.array([11.45,-2.]),np.array([11.55,-.4])),
        (np.array([11.45,.4]),np.array([11.55,2.]))])
    p.plan=lambda start,goal,*a,**kw:PathPlan([tuple(start[:2]),tuple(goal)],math.dist(start[:2],goal),True)
    return p


def pick_fixture(mod,debug=False):
    cargo=Cargo();c=cargo.cargo[4];calls=[]
    arms=NS(world_path_feasible=lambda *_:True,body_path_feasible=lambda *_:True,
            pick=lambda *a:calls.append(('pick',a)),pick_body=lambda *a:calls.append(('pick_body',a)),
            carry=lambda *a:calls.append(('carry',a)),retract=lambda *a:calls.append(('retract',a)),
            is_reached=lambda *_:True,grasp_coverage=lambda *_:True)
    context=('localizer',0,1)
    p=NS(alignment=NS(context=context,revision=1,valid=True,large_pending=False),
         estimator_valid=True,context_pose=np.zeros(3),raw_stamp=1.,retired_landmarks=set())
    m=NS(debug_arm_truth=debug,cargo=cargo,arms=arms,perception=p,sensor_time=1.,
         m_robot=NS(pose=lambda:(np.array([9.8,-1.,.26]),np.array([1.,0.,0.,0.]),0),
                    data=NS(xquat=np.tile([1.,0.,0.,0.],(8,1)))),log=lambda *_:None)
    t=blank(mod.PickTask,m=m,cargo=c,t=mod.TaskState('pick',state='reach'),side=-1,
            phase_elapsed=0.,coverage_wait=0.,box_center=np.array([.48,-.1,-.159]),
            grasp_snapshot={'context':context,'revision':1},truth_grasp_started=debug)
    if debug:t._truth_relative_position=lambda:np.zeros(3)
    return t,calls


class NativeMissionParity(unittest.TestCase):
    def assertCommand(self,a,b):
        np.testing.assert_allclose(a,b,rtol=0.,atol=1e-7)
        self.assertEqual(np.asarray(a).dtype,np.asarray(b).dtype)
    def test_constructor_defaults_and_public_state(self):
        for kwargs in ({},{'points':None},{'state':'align','side':-1,'timeout':26.}):
            self.assertEqual(native.TaskState('pick',**kwargs).__dict__,reference.TaskState('pick',**kwargs).__dict__)
        a=native.TaskState('a');b=native.TaskState('b');a.points.append((1.,2.));self.assertEqual(b.points,[])
        self.assertEqual(native.MISSION_BACKEND,'cpp')
    def test_scheduler_uses_handwritten_cpp_controller(self):
        self.assertEqual(native.MISSION_CONTROLLER_BACKEND, 'native-cpp')

    def test_observe_task_uses_handwritten_cpp_state_machine(self):
        self.assertEqual(native.OBSERVE_TASK_BACKEND, 'native-cpp')

    def test_return_task_uses_handwritten_cpp_state_machine(self):
        self.assertEqual(native.RETURN_TASK_BACKEND, 'native-cpp')

    def test_return_to_pickup_uses_handwritten_cpp_state_machine(self):
        self.assertEqual(native.RETURN_TO_PICKUP_BACKEND, 'native-cpp')
    def test_coordinate_commands_frozen_height_and_workspace_margins(self):
        landmark=np.array([10.3,-1.4,.101])
        for x in (9.7,9.8,9.82,9.85):
            for yaw in (0.,.08,.3):
                for interior in (False,True):
                    args=(landmark,np.array([x,-1.3,yaw]),.26,-1)
                    a,aa=native.pick_coordinate_command(*args,acquire_interior=interior)
                    b,bb=reference.pick_coordinate_command(*args,acquire_interior=interior)
                    self.assertCommand(a,b);self.assertEqual(aa,bb)
        for pose in (np.array([np.nan,0.,0.]),np.zeros(2)):
            self.assertCommand(native.pick_coordinate_command(landmark,pose,.26,-1)[0],np.zeros(3,np.float32))
    def test_scoring_native_matches_reference_for_storage_home_wrong_and_stack(self):
        cargo=Cargo();cats=list(HOME)
        for idx,cat in enumerate(cats):
            c=cargo.cargo[idx];c.category=cat;c.storage_departed=True
            cargo.positions[idx]=np.array([*HOME[cat],.101])
        cargo.cargo[4].category=cats[0];cargo.positions[4]=np.array([*HOME[cats[0]],.301])
        cargo.cargo[5].category=cats[1];cargo.positions[5]=np.array([*HOME[cats[2]],.101])
        a=native.RuleScoring();b=reference.RuleScoring();a.bar_crossed=b.bar_crossed=True
        self.assertEqual(a.evaluate(cargo),b.evaluate(cargo));a.reset();self.assertFalse(a.bar_crossed)
    def test_scheduler_sequence_decisions_guards_and_telemetry(self):
        for scenario in ('fresh','unknown','stale','carried','left','wrong','time'):
            result=[]
            for mod in (native,reference):
                cargo=Cargo();m=mod.MissionController(cargo,None,None)
                m.perception=NS(category=lambda c:None if scenario=='unknown' else 'food',
                    observation=lambda *_:None if scenario=='stale' else NS(category='food'))
                m.m_robot=NS(fallen=lambda:False)
                if scenario in ('carried','left','wrong'):cargo.cargo[4 if scenario!='wrong' else 5].side=1 if scenario=='left' else -1
                if scenario=='time':m.mission_time=170.
                result.append((m.sequence,m._decide(.02),m.telemetry()))
            self.assertEqual(result[0],result[1])
    def test_observe_task_matches_reference_across_approach_scan_and_completion(self):
        class Follower:
            def __init__(self, remain): self.remain=remain; self.plan=None; self.calls=[]
            def set(self, plan): self.plan=plan
            def command(self, pose, **kwargs):
                self.calls.append((np.asarray(pose).copy(), kwargs))
                return np.array([.1, 0., 0.], dtype=np.float32), None, self.remain

        results=[]
        for mod in (native, reference):
            target=NS(index=4, initial=(10., .5, .1))
            plan=PathPlan([(0.,0.),(9.,.5)],9.,True)
            mission=NS(planner=NS(plan=lambda *a,**k:plan), pose=np.array([0.,0.,0.]),
                       _pos=lambda box:np.asarray(box.initial), observation=lambda *_:None,
                       refresh_perception=lambda:None)
            task=mod.ObserveTask(mission,target)
            task.follower=Follower(.1)
            approach=task.tick(.02)
            self.assertEqual(task.t.state,'observe')
            task.t.state='observe'
            scan=task.tick(.25)
            mission.observation=lambda *_:NS(category='food')
            done=task.tick(.02)
            results.append((task.t.state,task.t.elapsed,task.scan_time,task.t.points,task.t.approach,
                            approach,scan,done,task.done,task.follower.calls))
        self.assertEqual(results[0][:5],results[1][:5])
        for j in (5,6,7): self.assertCommand(results[0][j],results[1][j])
        self.assertEqual(results[0][8],results[1][8])
        self.assertEqual(len(results[0][9]),len(results[1][9]))
        np.testing.assert_array_equal(results[0][9][0][0],results[1][9][0][0])
        self.assertEqual(results[0][9][0][1],results[1][9][0][1])

    def test_observe_task_times_out_without_fresh_observation(self):
        for mod in (native, reference):
            target=NS(index=4, initial=(10., .5, .1))
            mission=NS(planner=NS(plan=lambda *a,**k:PathPlan([(0.,0.)],0.,True)),
                       pose=np.zeros(3), _pos=lambda box:np.asarray(box.initial),
                       observation=lambda *_:None, refresh_perception=lambda:None)
            task=mod.ObserveTask(mission,target)
            task.follower=NS(command=lambda *a,**k:(np.zeros(3,dtype=np.float32),None,.5))
            task.t.state='observe'
            command=task.tick(5.01)
            self.assertEqual(task.t.state,'failed')
            self.assertEqual(task.t.note,'视觉观察不足，未确认目标')
            self.assertCommand(command,np.zeros(3,dtype=np.float32))
            self.assertTrue(task.done)

    def test_return_task_matches_reference_finish_and_stuck_recovery(self):
        class Follower:
            def __init__(self): self.plan=None; self.commands=[]
            def set(self, plan): self.plan=plan
            def command(self, pose, **kwargs):
                self.commands.append((np.asarray(pose).copy(),kwargs))
                return np.array([.2,0.,0.],dtype=np.float32),None,.2
        traces=[]
        for mod in (native,reference):
            calls=[]
            mission=NS(planner=NS(plan=lambda *a,**k:(calls.append((a,k)) or PathPlan([(0.,0.)],0.,True))),
                       pose=np.zeros(3),start_xy=(7.6,0.),finished=False)
            task=mod.ReturnTask(mission);task.follower=Follower()
            moving=task.tick(.1);task.t.elapsed=24.95;stopping=task.tick(.1)
            self.assertTrue(task.done);self.assertTrue(mission.finished)
            task.on_stuck(mission)
            traces.append((task.t.state,task.t.note,task.t.elapsed,task.stuck_recoveries,
                           moving,stopping,mission.finished,len(calls),task.follower.plan.points))
        self.assertEqual(traces[0][:4],traces[1][:4])
        self.assertCommand(traces[0][4],traces[1][4]);self.assertCommand(traces[0][5],traces[1][5])
        self.assertEqual(traces[0][6:],traces[1][6:])

    def test_reach_attaches_only_after_coverage_and_preserves_truth_boundary(self):
        for debug in (False,True):
            tasks=[]
            for mod in (native,reference):
                t,calls=pick_fixture(mod,debug);command=t.tick(.02)
                tasks.append((t,calls,command))
            self.assertCommand(tasks[0][2],tasks[1][2])
            for t,calls,_ in tasks:
                self.assertEqual(t.t.state,'lift');self.assertEqual(t.cargo.side,-1)
                self.assertEqual(calls[0][0],'pick' if debug else 'pick_body')
                self.assertIn(4,t.m.perception.retired_landmarks)
        for mod in (native,reference):
            t,calls=pick_fixture(mod);t.m.arms.grasp_coverage=lambda *_:False;t.coverage_wait=.89
            self.assertCommand(t.tick(.02),np.zeros(3,np.float32));self.assertEqual(t.t.state,'failed');self.assertEqual(t.cargo.side,0)
            t,calls=pick_fixture(mod);t.m.perception.raw_stamp=-10.
            self.assertCommand(t.tick(.02),np.zeros(3,np.float32));self.assertEqual(t.t.state,'failed')
    def test_placement_start_has_original_three_centimeter_backoff(self):
        result=[]
        for mod in (native,reference):
            commands=[];cargo=Cargo();cargo.cargo[4].side=-1
            pose=np.array([HOME['food'][0]-.48,HOME['food'][1]+.1,0.])
            m=NS(arms=NS(body_path_feasible=lambda *_:True,place_body=lambda side,center:commands.append(center.copy()),carry=lambda *_:None),cargo=cargo)
            t=blank(mod.DeliverTask,m=m,t=mod.TaskState('deliver'),side=-1,zone=HOME['food'])
            t._place_base=lambda:pose.copy();t._stack_target_xy=lambda:HOME['food']
            self.assertTrue(t._start_place(NS(level=0)))
            result.append((commands[0],t.target_xy,t.target_z,t.t.state))
        self.assertCommand(result[0][0],result[1][0]);np.testing.assert_allclose(result[0][0][0],.45,atol=1e-12)
        self.assertEqual(result[0][1:],result[1][1:])
    def test_retreat_movement_point_eight_release_verification_one_point_six(self):
        for debug in (False,True):
            results=[]
            for mod in (native,reference):
                m=NS(cargo=NS(carried_count=0,carried=[]),perception=NS(debug_known_boxes=debug),arms=NS(carry=lambda *_:None))
                t=blank(mod.DeliverTask,m=m,t=mod.TaskState('deliver',state='retreat'),phase_elapsed=0.,released_cargo=None,placement_verified=False)
                trace=[]
                for dt in (.4,.4,.4,.41):trace.append((t.tick(dt).copy(),t.t.state))
                results.append(trace)
            for (a,sa),(b,sb) in zip(*results):self.assertCommand(a,b);self.assertEqual(sa,sb)
            self.assertLess(results[0][0][0][0],0.);self.assertCommand(results[0][1][0],np.zeros(3,np.float32))
            self.assertEqual(results[0][-1][1],'failed' if debug else 'done')
    def test_return_turn_and_context_snapshots(self):
        for y in (1.4,-1.4,0.):
            values=[]
            for mod in (native,reference):
                target=NS(index=5,initial=(10.3,-.5,.101),side=0,deposited_zone=None)
                p=NS(pose_source='localizer',raw_generation=0,epoch=1,alignment=NS(revision=2),estimator_valid=True,raw_stamp=1.,landmarks={5:np.array(target.initial)},positions={})
                m=NS(pose=np.array([13.,y,0.]),perception=p,sensor_time=1.,planner=planner(),cargo=NS(cargo=[target],carried=[]),arms=NS(arms={-1:NS(mode='stow')}),_current_target=lambda:target)
                t=mod.ReturnToPickupTask(m,target);first=t.tick(.02);m.pose[2]=t.inward_heading;t.tick(.02)
                m.pose[:2]=t.follower.plan.points[t.central_turn_index];t.follower.index=t.central_turn_index;t.tick(.02);second=t.tick(.02)
                values.append((first,second,t.t.state,t.t.points,t.heading_reference))
                p.raw_generation+=1;self.assertCommand(t.tick(.02),np.zeros(3,np.float32));self.assertEqual(t.t.state,'failed')
            for j in (0,1):self.assertCommand(values[0][j],values[1][j]);self.assertCommand(values[0][j][:2],np.zeros(2,np.float32))
            self.assertEqual(values[0][2:],values[1][2:])
    def test_release_handoff_preserves_order_anchor_and_next_pick_orient(self):
        results=[]
        for mod in (native,reference):
            cargo=Cargo();m=mod.MissionController(cargo,planner(),None)
            m.pose=np.array([13.,1.4,0.]);m.sensor_time=1.
            p=NS(pose_source='localizer',raw_generation=0,epoch=1,
                 alignment=NS(revision=2,pending=None),estimator_valid=True,raw_stamp=1.,
                 landmarks={c.index:np.asarray(c.initial) for c in cargo.cargo},positions={},
                 category=lambda c:'food',position=lambda c:np.asarray(c.initial),
                 debug_known_boxes=False,adopt_place_anchor=lambda anchor,pose,now:pose.copy())
            m.perception=p;m.arms=NS(arms={-1:NS(mode='stow')})
            c=cargo.cargo[4];c.deposited_zone='food';p.positions[4]=np.array([*HOME['food'],.101])
            m.delivery_target=4;m.delivery_category='food'
            m.task=blank(mod.DeliverTask,t=mod.TaskState('deliver',state='done'),
                         placed=1,placement_verified=True,place_anchor=object())
            self.assertTrue(m._finish_task());self.assertEqual(m.sequence_cursor,1)
            self.assertIsInstance(m.task,mod.ReturnToPickupTask);self.assertEqual(m.task.target.index,5)
            m.pose[:2]=m.task.t.approach;m.task.t.state='done'
            self.assertTrue(m._finish_task());self.assertIsInstance(m.task,mod.PickTask)
            results.append((m.sequence_cursor,m.delivered_total,m.task.cargo.index,m.task.t.state,m.task.side))
            self.assertEqual(m.task.t.state,'orient')
        self.assertEqual(results[0],results[1])

    def test_obstacle_tour_native_decisions_and_timeout(self):
        results=[]
        for mod in (native,reference):
            t=mod.ObstacleTour(planner(),(0.,0.));t.start_tour();t.follower.command=lambda *a,**kw:(np.array([.2,0.,0.],np.float32),None,.1)
            first=t.step(np.zeros(3),.02);snapshot=t.telemetry();t.elapsed=179.99;last=t.step(np.zeros(3),.02)
            results.append((first,snapshot,last,t.finished))
        self.assertCommand(results[0][0],results[1][0]);self.assertEqual(results[0][1],results[1][1]);self.assertCommand(results[0][2],results[1][2]);self.assertTrue(results[0][3])

if __name__=='__main__': unittest.main()
