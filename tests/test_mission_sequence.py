"""Sequence scheduler checks; manipulation tasks are mocked, physics is not claimed."""
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from sim.config import CARRY_LIMIT, MISSION_ARM_SIDE, STORAGE, TREE
from sim.mission import MissionController, PickTask, TaskState


class Cargo:
    def __init__(self):
        self.cargo = [NS(index=i, initial=(x, y, .101), side=0,
                         category='truth-must-not-select', deposited_zone=None)
                      for i, (x, y, _) in enumerate(STORAGE)]
    @property
    def carried(self):
        return [c for c in self.cargo if c.side]
    @property
    def carried_count(self):
        return len(self.carried)
    def position(self, *_):
        raise AssertionError('scheduler read physical position')


class FakeTask:
    def __init__(self, mission, *args):
        self.m = mission
        self.t = TaskState(self.kind, state='active')
    def tick(self, dt):
        return np.zeros(3, dtype=np.float32)
    @property
    def done(self):
        return self.t.state in ('done', 'failed')


class FakePick(FakeTask):
    kind = 'pick'
    def __init__(self, mission, target):
        super().__init__(mission)
        self.t.target = target
        self.side = MISSION_ARM_SIDE


class FakeDeliver(FakeTask):
    kind = 'deliver'
    def __init__(self, mission, category):
        super().__init__(mission)
        self.category = category
        self.placed = 0


class FakeObserve(FakeTask):
    kind = 'observe'
    def __init__(self, mission, target):
        super().__init__(mission)
        self.t.target = target.index


class FakeReturn(FakeTask):
    kind = 'return'


class MissionSequenceTests(unittest.TestCase):
    def setUp(self):
        self.cargo = Cargo()
        self.m = MissionController(self.cargo, None, None)
        self.known = {c.index: 'food' for c in self.cargo.cargo}
        self.fresh = set(range(8))
        self.m.perception = NS(category=lambda c: self.known.get(c.index),
            observation=lambda c, t: NS(category=self.known[c.index])
                if c.index in self.fresh and c.index in self.known else None,
            position=lambda c: np.array([999., -999., .1]))
        self.robot = NS(fallen=lambda: False, pose=lambda: (_ for _ in ()).throw(AssertionError('truth pose')))
        self.patches = [patch('sim.mission.'+name, cls) for name,cls in
                        [('PickTask',FakePick),('DeliverTask',FakeDeliver),
                         ('ObserveTask',FakeObserve),('ReturnTask',FakeReturn)]]
        for p in self.patches: p.start(); self.addCleanup(p.stop)
        self.m.start()

    def step(self):
        return self.m.step(np.array([7.6, 0., 0.]), self.robot, .02)

    def complete_pick(self):
        self.assertIsInstance(self.m.task, FakePick)
        self.cargo.cargo[self.m.task.t.target].side = -1
        self.m.task.t.state = 'done'
        self.step()
        self.assertIsInstance(self.m.task, FakeDeliver)

    def release(self, state='done', placed=1, zone='food'):
        c = self.cargo.cargo[self.m.delivery_target]
        c.side = 0; c.deposited_zone = zone
        self.m.task.placed = placed
        self.m.task.t.state = state
        return c

    def test_eight_boxes_alternate_pick_deliver_in_frozen_order(self):
        self.step(); events=[]
        for ordinal, target in enumerate((4,5,6,7,0,1,2,3)):
            self.assertIsInstance(self.m.task,FakePick)
            self.assertEqual(self.m.task.t.target,target)
            self.assertEqual(self.m.task.side,-1)
            events.append(('pick',target))
            self.complete_pick(); events.append(('deliver',self.m.delivery_target))
            self.assertEqual(self.m.sequence_cursor,ordinal)
            self.release();self.step()
            self.assertEqual(self.m.sequence_cursor,ordinal+1)
        self.assertEqual(events,[(kind,i) for i in (4,5,6,7,0,1,2,3) for kind in ('pick','deliver')])
        self.assertIsInstance(self.m.task,FakeReturn)
        self.assertEqual(self.m.delivered_total,8)

    def test_unknown_or_stale_head_observes_only_head(self):
        self.known.pop(4);self.fresh.discard(4)
        self.step();self.assertIsInstance(self.m.task,FakeObserve)
        self.assertEqual(self.m.task.t.target,4)
        self.assertEqual(self.m.sequence_cursor,0)
        self.known[4]='medicine';self.fresh.add(4)
        self.m.task.t.state='done';self.step()
        self.assertEqual(self.m.task.t.target,4)
        self.assertIsInstance(self.m.task,FakePick)
        self.assertEqual(self.cargo.cargo[4].category,'truth-must-not-select')

    def test_known_class_without_fresh_observation_still_observes_head(self):
        self.fresh.discard(4);self.step()
        self.assertIsInstance(self.m.task,FakeObserve)
        self.assertEqual(self.m.task.t.target,4)

    def test_carried_right_box_preempts_observation_and_never_pairs(self):
        self.fresh.discard(4);self.step()
        self.cargo.cargo[4].side=-1
        self.m._pair_candidates=lambda *a: self.fail('entered old pairing path')
        self.m._choose_category=lambda *a: self.fail('entered old category ranking')
        self.step();self.assertIsInstance(self.m.task,FakeDeliver)
        self.assertEqual(self.m.delivery_target,4)

    def test_held_unknown_waits_at_rest_then_delivers(self):
        self.cargo.cargo[4].side=-1;self.known.pop(4)
        np.testing.assert_array_equal(self.step(),np.zeros(3))
        self.assertIsNone(self.m.task);self.assertEqual(self.m.action,'wait')
        self.known[4]='medicine';self.step()
        self.assertIsInstance(self.m.task,FakeDeliver)
        self.assertEqual(self.m.task.category,'medicine')

    def test_each_failure_latches_without_skipping_or_late_return(self):
        for taskkind in ('observe','pick','deliver'):
            with self.subTest(taskkind=taskkind):
                self.setUp();self.step()
                if taskkind=='observe':self.m.task=FakeObserve(self.m,self.cargo.cargo[4])
                if taskkind=='deliver':self.complete_pick();self.release(state='failed')
                self.m.task.t.state='failed';self.m.task.t.note='test failure'
                np.testing.assert_array_equal(self.step(),np.zeros(3))
                self.assertIsNotNone(self.m.blocked_reason)
                self.assertEqual(self.m.sequence_cursor,0)
                original=self.m.task
                self.m.mission_time=170.;self.m.start()
                np.testing.assert_array_equal(self.step(),np.zeros(3))
                self.assertIs(self.m.task,original)
                self.assertEqual(self.m.action,'blocked')

    def test_failed_held_unknown_also_latches(self):
        self.step();self.complete_pick()
        self.known.pop(4);self.m.task.t.state='failed';self.m.task.t.note='failed'
        self.step();self.assertIsNotNone(self.m.blocked_reason)

    def test_no_advance_on_missing_release_or_wrong_zone_or_zero_placed(self):
        for mode in ('held','wrong-zone','zero-placed','lost-box'):
            with self.subTest(mode=mode):
                self.setUp();self.step();self.complete_pick()
                if mode=='held':self.m.task.t.state='done';self.m.task.placed=1
                else:self.release(placed=0 if mode=='zero-placed' else 1,
                                  zone='medicine' if mode=='wrong-zone' else None if mode=='lost-box' else 'food')
                self.step();self.assertEqual(self.m.sequence_cursor,0)
                self.assertIsNotNone(self.m.blocked_reason)

    def test_release_alone_waits_until_delivery_done(self):
        self.step();self.complete_pick();self.release(state='retreat')
        self.step();self.assertEqual(self.m.sequence_cursor,0)
        self.assertIsInstance(self.m.task,FakeDeliver)
        self.m.task.t.state='done';self.step();self.assertEqual(self.m.sequence_cursor,1)

    def test_left_arm_double_load_and_wrong_box_stop(self):
        for load in (((4,1),),((4,-1),(5,1)),((5,-1),)):
            with self.subTest(load=load):
                self.setUp()
                for i,side in load:self.cargo.cargo[i].side=side
                np.testing.assert_array_equal(self.step(),np.zeros(3))
                self.assertIsNotNone(self.m.blocked_reason)
                self.assertIsNone(self.m.task)

    def test_reset_rebuilds_confirmed_layout_not_dynamic_truth(self):
        original=self.m.sequence
        self.m.perception.position=lambda c: self.fail('live position read in ordering')
        self.cargo.cargo[4].initial=(1.,1.,.1)
        self.assertEqual(self.m.sequence,original)
        self.m._block_sequence('test')
        self.m.reset();self.assertIsNone(self.m.blocked_reason)
        self.assertEqual(self.m.sequence_cursor,0)
        self.assertEqual(self.m.sequence[-1],4)
        self.assertFalse(self.m.started)
        self.m.start();self.assertTrue(self.m.started)

    def test_right_candidates_and_occupied_arm(self):
        task=PickTask.__new__(PickTask)
        task.cargo=self.cargo.cargo[4]
        task.m=NS(_pos=lambda c:np.asarray(c.initial),cargo=self.cargo)
        self.assertEqual({s for s,g,p in task._candidate_approaches()},{-1})
        self.cargo.cargo[4].side=-1
        self.assertEqual(task._candidate_approaches(),[])

    def test_telemetry_tree_ui_and_fixed_env_policy(self):
        telemetry=self.m.telemetry()
        self.assertEqual(telemetry['sequence'],[4,5,6,7,0,1,2,3])
        self.assertEqual(telemetry['current_target'],4)
        self.assertEqual(telemetry['arm_side'],-1)
        self.assertEqual(telemetry['carry_limit'],1)
        self.assertNotIn('pick_same',json.dumps(TREE))
        self.assertNotIn('双吸盘',json.dumps(TREE,ensure_ascii=False))
        root=Path(__file__).resolve().parents[1]
        js=(root/'sim/web/app.js').read_text()
        self.assertIn('d.carry_limit ?? config.carry_limit ?? 1',js)
        self.assertIn('d.current_target',js)
        self.assertIn('0 / 1',(root/'sim/web/index.html').read_text())
        output=subprocess.check_output([sys.executable,'-c',
             'from sim.config import CARRY_LIMIT,MISSION_ARM_SIDE;print(CARRY_LIMIT,MISSION_ARM_SIDE)'],
             cwd=root,env={**os.environ,'ROBOCON_CARRY_LIMIT':'2'},text=True)
        self.assertEqual(output.strip(),'1 -1')

    def test_failure_during_task_tick_or_stuck_guard_zeroes_same_step(self):
        for stage in ('tick', 'stuck'):
            with self.subTest(stage=stage):
                self.setUp(); self.step()
                def fail(dt):
                    self.m.task.t.state='failed'; self.m.task.t.note='immediate failure'
                    return np.array([.3,0.,0.], dtype=np.float32)
                if stage=='tick':
                    self.m.task.tick=fail
                else:
                    self.m.task.tick=lambda dt: np.array([.3,0.,0.],dtype=np.float32)
                    self.m._stuck_guard=lambda cmd,dt: fail(dt)
                np.testing.assert_array_equal(self.step(),np.zeros(3))
                self.assertIsNotNone(self.m.blocked_reason)
                self.assertEqual(self.m.sequence_cursor,0)

    def test_match_end_still_stops_and_does_not_advance(self):
        self.m.mission_time=179.99
        np.testing.assert_array_equal(self.step(),np.zeros(3))
        self.assertTrue(self.m.finished);self.assertEqual(self.m.sequence_cursor,0)

if __name__=='__main__':
    unittest.main()
