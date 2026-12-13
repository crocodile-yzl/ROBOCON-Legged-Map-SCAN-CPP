"""Python task logic retained from the original SCAN workspace.

Scoring, task data, pickup, and delivery stay in Python. Selected mission
states and the obstacle tour use the compiled control extension.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import (
    ARM_PICK_SIDE_OFFSET, ARM_PICK_STAND_OFFSET, ARM_PLACE_SIDE_OFFSET,
    ARM_PLACE_STAND_OFFSET, ARM_PLACE_FORWARD_BACKOFF, ARM_REACH_TOLERANCE, CARRY_LIMIT, MISSION_ARM_SIDE, CATEGORIES,
    CATEGORY_ZH, HOME, MISSION_SECONDS, PENALTY_WRONG_ZONE, ROBOT_RADIUS, SCORE_BAR,
    SCORE_HOME_FULL, SCORE_HOME_PARTIAL, SCORE_STACK, SCORE_STORAGE,
    START_LOGISTICS, TREE, VISION_NOMINAL_BASE_HEIGHT, ZONE_OBSERVE_STAND_OFFSET,
    BOX_OBSERVE_STAND_OFFSET, VISION_MAX_AGE, ARM_PICK_BASE_HEIGHT, ARM_PICK_BODY_CENTER_Z,
    PLACE_PATCH_ALIGN, PLACE_PATCH_CONSISTENCY, PLACE_PATCH_TIMEOUT,
    PLACE_HEADING_TOLERANCE, PLACE_HEADING_RATE_LIMIT, PLACE_RETREAT_SECONDS,
    DEBUG_LIFT_MIN_RISE, DEBUG_LIFT_HOLD, DEBUG_LIFT_MAX_SLIP,
)
from .place_calibration import detect_place_patch, PlacementAnchor, placement_body_center
from .scan_planner import ScanPathFollower, ScanPlanner, PathPlan
from .perception import body_to_camera, camera_to_body, camera_intrinsics, project_optical, valid_estimate


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _place_motion(command):
    """Keep nonzero terminal motion above the policy's existing gait deadband."""
    from .robot import MOVING_COMMAND_THRESHOLD
    magnitude=float(np.linalg.norm(command[:2])+abs(command[2]))
    if 0 < magnitude <= MOVING_COMMAND_THRESHOLD:
        command *= np.float32((MOVING_COMMAND_THRESHOLD+.005)/magnitude)
    return command


def _pose_dict(p):
    return {"x": round(float(p[0]), 3), "y": round(float(p[1]), 3), "yaw": round(float(p[2]), 3)}


class RuleScoring:
    def __init__(self):
        self.bar_crossed = False

    def reset(self):
        self.bar_crossed = False

    def evaluate(self, cargo, robot_z: float = 0.0):
        items = []
        total = 0.0
        zones = {c: [] for c in CATEGORIES}
        for c in cargo.cargo:
            p = cargo.position(c)
            if c.side != 0:
                continue
            for cat, (zx, zy) in HOME.items():
                if abs(p[0] - zx) < 0.30 and abs(p[1] - zy) < 0.30:
                    zones[cat].append((c, p))
                    break
        for c in cargo.cargo:
            p = cargo.position(c)
            storage = SCORE_STORAGE if (c.storage_departed or math.hypot(p[0] - c.initial[0], p[1] - c.initial[1]) > 0.16) else 0
            home = 0
            stack = 0
            penalty = 0
            zone = None
            for cat, (zx, zy) in HOME.items():
                if abs(p[0] - zx) < 0.27 and abs(p[1] - zy) < 0.27:
                    zone = cat
                    break
            if c.side == 0 and zone is not None:
                zx, zy = HOME[zone]
                if zone == c.category:
                    dx, dy = abs(p[0] - zx), abs(p[1] - zy)
                    if p[2] > 0.22:
                        below = [o for o, op in zones[zone] if o is not c and o.category == c.category and op[2] < 0.22 and math.hypot(op[0] - p[0], op[1] - p[1]) < 0.16]
                        if below:
                            stack = SCORE_STACK
                    elif dx <= 0.055 and dy <= 0.055:
                        home = SCORE_HOME_FULL
                    elif dx < 0.25 and dy < 0.25:
                        home = SCORE_HOME_PARTIAL
                else:
                    penalty = PENALTY_WRONG_ZONE
            points = storage + home + stack - penalty
            total += points
            items.append({
                "id": c.index, "category": c.category, "storage": storage,
                "home": home, "stack": stack, "penalty": penalty,
                "points": points, "zone": zone,
            })
        bar = SCORE_BAR if self.bar_crossed else 0
        total += bar
        return {
            "total": int(round(total)),
            "battle": int(round(total)),
            "bar": bar,
            "items": items,
            "max": 1900,
        }


@dataclass
class TaskState:
    name: str
    state: str = "idle"
    target: int | None = None
    side: int = 0
    direction: int = 1
    approach: tuple[float, float] | None = None
    points: list[tuple[float, float]] = field(default_factory=list)
    elapsed: float = 0.0
    timeout: float = 14.0
    note: str = ""
    started: bool = False


def pick_target_body(landmark,pose):
    """Use calibrated map XY/yaw and the declared ground-box grasp height."""
    from .landmark_localization import map_to_body
    center=map_to_body(landmark,pose,ARM_PICK_BASE_HEIGHT)
    center[2]=ARM_PICK_BODY_CENTER_Z
    return center


def pick_coordinate_command(landmark,pose,height,side,forward_margin=True,acquire_interior=False):
    """Park inside the right-arm workspace using its fixed grasp height."""
    from .robot import MOVING_COMMAND_THRESHOLD
    if not valid_estimate(pose) or not np.isfinite(height):
        return np.zeros(3,dtype=np.float32),False
    center=pick_target_body(landmark,pose)
    error=center-np.array([ARM_PICK_STAND_OFFSET,side*ARM_PICK_SIDE_OFFSET,center[2]])
    yaw_error=_wrap(-float(pose[2]))
    if side==-1 and acquire_interior:
        error[0]=center[0]-.48
        error[1]=center[1]-(-.08)
    if side==-1:
        x_ok=.455<center[0]<.505
        y_ok=-.20<=center[1]<=-.05
        yaw_ok=abs(yaw_error)<.12
        if acquire_interior:
            x_ok=x_ok and abs(error[0])<=.01+1e-12
            y_ok=y_ok and abs(error[1])<=.01+1e-12
        aligned=x_ok and y_ok and yaw_ok and forward_margin
    else:
        aligned=abs(error[0])<.025 and abs(error[1])<.010 and abs(yaw_error)<.12
    if aligned:return np.zeros(3,dtype=np.float32),True
    command=np.array([np.clip(.9*error[0],-.12,.12),np.clip(.8*error[1],-.14,.14),
                      np.clip(1.2*yaw_error,-.25,.25)],dtype=np.float32)
    if side==-1:
        if x_ok and (forward_margin or center[0]<=ARM_PICK_STAND_OFFSET):command[0]=0.
        if y_ok:command[1]=0.
        if yaw_ok:command[2]=0.
    magnitude=float(np.linalg.norm(command[:2])+abs(command[2]))
    if 0<magnitude<=MOVING_COMMAND_THRESHOLD:
        command*=np.float32((MOVING_COMMAND_THRESHOLD+.005)/magnitude)
    return command,False



class PickTask:
    """Approach a box, let one virtual arm reach it, grip and lift it high."""

    def __init__(self, mission, cargo_id: int, *, observation_staged=False):
        self.m = mission
        self.cargo = mission.cargo.cargo[cargo_id]
        self.t = TaskState("pick", target=cargo_id, timeout=26.0)
        self.follower = ScanPathFollower(self.m.planner)
        self.phase_elapsed = 0.0
        self.heading_elapsed = 0.0
        self.replans = 0
        self.stuck_recoveries = 0
        self.coverage_wait = 0.0
        self.side = MISSION_ARM_SIDE
        self.box_center = None
        self.truth_grasp_started = False
        self._dbg_t = -10.0
        self._compute_approach()
        if observation_staged and self.t.state!='failed':
            self.t.state='orient'
            self.phase_elapsed=0.;self.heading_elapsed=0.
            self.t.note='返回观察位就绪 · 按原流程获取新帧校准'

    def _command_pick(self, estimated_center=None):
        """Keep simulator arm truth separate from estimated base navigation."""
        if getattr(self.m, 'debug_arm_truth', False):
            center = self.m.cargo.position(self.cargo)
            base_pos, base_quat, _ = self.m.m_robot.pose()
            if not self.m.arms.world_path_feasible(self.side, center, base_pos, base_quat):
                self._fail('真值箱顶或悬停点超出机械臂工作空间')
                return False
            self.box_center = center.copy()
            self.m.arms.pick(self.side, center)
        else:
            self.box_center = estimated_center
            if (not self.m.arms.body_path_feasible(self.side, estimated_center)
                    or (self.side == -1 and not self.m.arms.body_path_feasible(
                        self.side, np.asarray(estimated_center)+[.025,0.,0.]))):
                self._fail('固定地图目标或悬停点不再可达，停止取箱')
                return False
            self.m.arms.pick_body(self.side, estimated_center)
        return True

    def _begin_truth_pick(self, landmark, evidence, context):
        """End calibrated parking and hand off once to world-truth arm control."""
        alignment = self.m.perception.alignment
        if not self.m.cargo.side_available(self.side):
            self._fail('目标机械臂已被占用')
            return
        self.grasp_snapshot = dict(
            landmark=landmark.copy(), category=evidence.category,
            revision=alignment.revision, context=context,
            frame_id=evidence.frame_id, stamp=evidence.stamp,
            offset=alignment.offset.copy(), source=evidence.source,
            category_source=evidence.category_source,
            landmark_source=evidence.landmark_source,
            routing_category=self.m.category(self.cargo) if getattr(self.m.perception, 'debug_known_boxes', False) else evidence.category,
            control_source='sim_truth_world')
        self.parking_acquired = True
        self.settle_poses = []
        self.t.state = 'reach'
        self.phase_elapsed = 0.
        if self._command_pick():
            self.truth_grasp_started = True
            self.m.perception.alignment_locked = True
            self.m.perception.alignment_allow_commit = False
            self.t.note = '已进入抓取范围 · 停止校准并零速真值抓取'

    # --------------------------------------------------------------- approach
    def _obstacles(self):
        # Keep the robot's full footprint clear of every box, including the
        # target.  The target used to be dropped from the obstacle set, so A*
        # happily routed the base through the 200 mm cube it was about to pick
        # and the swinging legs clipped it. The calibrated front/flank
        # workspaces are outside this ring, so the goal
        # stays free while the path keeps a leg-width margin.
        cargo_radius = 0.10 + ROBOT_RADIUS
        # The legs swing to 0.43 m from the base origin (measured), so give the
        # target box a slightly wider ring than the plain robot radius.
        target_radius = 0.10 + ROBOT_RADIUS + 0.04
        out = []
        for o in self.m.cargo.cargo:
            if o.side != 0:
                continue
            p = self.m._pos(o)
            radius = target_radius if o.index == self.cargo.index else cargo_radius
            out.append((float(p[0]), float(p[1]), radius))
        return out

    def _candidate_approaches(self):
        """Only the right-arm flank; an occupied arm has no pick candidate."""
        p = self.m._pos(self.cargo)
        self.primary_side = MISSION_ARM_SIDE
        if self.m.cargo.carried:
            return []
        sides = (MISSION_ARM_SIDE,)
        out = []
        # Keep the selected front flank visible to the fixed camera. The legacy
        # side-only candidate is filtered below by its optical depth.
        for kind, xoff, yoff, penalty in (
            ("front", -ARM_PICK_STAND_OFFSET, ARM_PICK_SIDE_OFFSET, 0.0),
            ("side", 0.0, 0.46, 2.20),
        ):
            for side in sides:
                # A front-mounted camera cannot see the old side-only
                # fallback: its cube is behind the optical near plane.
                optical=body_to_camera([-xoff,side*yoff,.101-VISION_NOMINAL_BASE_HEIGHT])
                if optical[2] <= .08:
                    continue
                gx = float(np.clip(p[0] + xoff, 8.30, 13.72))
                gy = float(np.clip(p[1] - side * yoff, -1.86, 1.86))
                if any(abs(gx - g[0]) < 1e-6 and abs(gy - g[1]) < 1e-6 for _, g, _ in out):
                    continue
                out.append((side, (gx, gy), penalty))
        return out

    def _plan_best(self, start, extra_clearance=0):
        best = None
        obstacles = self._obstacles()
        for side, goal, penalty in self._candidate_approaches():
            plan = self.m.planner.plan(
                start, goal, obstacles,
                clear_start=True,
                extra_clearance=extra_clearance,
            )
            if not plan.ok:
                continue
            # Before driving to this box, make sure the resulting carried box
            # can actually leave the pick area and reach its home zone.  In a
            # clustered layout the pick approach can be a pocket: the robot
            # picks the box, then the delivery plan fails and it has no way out.
            category = self.m.category(self.cargo)
            if category is None:
                continue
            zx, zy = HOME[category]
            home_goal = (zx - ARM_PLACE_STAND_OFFSET, zy - side * ARM_PLACE_SIDE_OFFSET)
            route = self.m.planner.plan(
                goal, home_goal, obstacles,
                clear_start=True, clear_goal=True,
            )
            if not route.ok:
                continue
            score = (plan.length + route.length * 0.15 + penalty
                     + (0.0 if side == self.primary_side else 0.20))
            if best is None or score < best[0]:
                best = (score, side, goal, plan)
        if best is None:
            return None
        _, side, goal, plan = best
        self.side = side
        self.heading_elapsed = 0.0
        self.heading_context = None
        self.parking_acquired=False
        self.calibration_after_frame=-1
        self.calibration_after_stamp=-1.
        perception=getattr(self.m,'perception',None)
        if perception is not None and hasattr(perception,'alignment'):
            perception.alignment.pending=None
        self.t.approach = goal
        self.t.points = plan.points
        self.follower.set(plan)
        return best

    def _fail(self, note: str) -> None:
        """Mark the task failed and get the cup out of the scene.

        A refused or timed-out grasp used to leave the arm pointing at the box
        in ``pick`` mode while the base drove off, so the extended cup and
        forearm swept the storage area and pushed boxes around.  Retract
        immediately; the joint slew takes a fraction of a second.
        """
        self.t.state = "failed"
        self.t.note = note
        if self.m.arms is not None:
            self.m.arms.retract(self.side)

    def _compute_approach(self):
        self.replans = 0
        if self._plan_best(self.m.pose) is None:
            self._fail("取箱点无可行路径")

    def _replan(self):
        self.replans += 1
        if self._plan_best(self.m.pose, extra_clearance=self.replans) is None:
            self._fail("取箱点无可行绕行路径")

    # -------------------------------------------------------------------- tick
    def tick(self, dt: float) -> np.ndarray:
        self.t.elapsed += dt
        if self.cargo.side != 0 and self.t.state not in ("lift","failed"):
            self.t.state = "done"
            return np.zeros(3, dtype=np.float32)
        if self.t.elapsed > self.t.timeout:
            self._fail("取箱超时")
            return np.zeros(3, dtype=np.float32)
        if self.t.state == "failed":
            return np.zeros(3, dtype=np.float32)
        if self.t.state == "idle":
            self.t.state = "approach"
            self.t.note = "前往箱体前方取货位"
            self.m.log(
                f"取箱 #{self.cargo.index} 接近点 {self.t.approach} · 机械臂侧 {self.side}",
                "info")
        if self.t.state == "approach":
            if self.t.elapsed - self._dbg_t > 4.0:
                self._dbg_t = self.t.elapsed
                self.m.log(
                    f"接近 #{self.cargo.index}: pos ({self.m.pose[0]:.2f},{self.m.pose[1]:.2f}) "
                    f"目标 {self.t.approach}", "info")
            cmd, target, remain = self.follower.command(
                self.m.pose, lookahead=0.62, speed=0.50, fine_distance=0.46, dt=dt)
            if self.follower.stuck:
                if self.replans >= 2:
                    self._fail("路径受阻，重规划失败")
                    return np.zeros(3, dtype=np.float32)
                self._replan()
                self.m.log(f"取箱 #{self.cargo.index} 路径停滞 · 扩大避障重规划 {self.replans}/2", "warn")
                return np.zeros(3, dtype=np.float32)
            plan=self.follower.plan
            if (plan is not None and plan.ok and plan.points and
                    self.follower.index==len(plan.points)-1 and remain<.18
                    and not self.follower.blocked and not self.follower.stuck):
                self.t.state = "orient"
                self.phase_elapsed = 0.0
                self.heading_elapsed = 0.0
                self.t.note = "导航完成 · 按估计航向准备地标校准"
                self.m.perception.alignment.pending=None
                return np.zeros(3,dtype=np.float32)
            return cmd
        if self.t.state in ('orient','acquire'):
            perception=self.m.perception
            now=float(self.m.sensor_time)
            context_valid=(perception.estimator_valid and
                valid_estimate(perception.estimated_pose) and valid_estimate(perception.context_pose) and
                perception.pose_source not in ('invalid','relocalizing') and
                0. <= now-perception.last_scan_time <= VISION_MAX_AGE)
            context=(perception.pose_source,perception.epoch)
            previous=getattr(self,'heading_context',None)
            if previous is None:
                self.heading_context=context
            elif previous!=context:
                # A newly anchored estimate must prepare its own heading and
                # acquire a subsequent camera frame before image alignment.
                self.heading_context=context
                self.parking_acquired=False
                self.t.state='orient'
                self.heading_elapsed=0.
                self.phase_elapsed=0.
                self.t.note='定位源或重置变化 · 停止并重新确认工作航向'
                return np.zeros(3,dtype=np.float32)
            if self.t.state=='orient':
                self.heading_elapsed+=dt
                if self.heading_elapsed>4.:
                    self._fail('工作航向准备超时，拒绝盲目接近')
                    return np.zeros(3,dtype=np.float32)
                if not context_valid:
                    self.t.note='航向估计失效 · 停止转向'
                    return np.zeros(3,dtype=np.float32)
                # Read the validated visual estimate, even in truth-nav debug
                # mode. This phase may rotate without a bbox, never translate.
                yaw_error=_wrap(-float(perception.estimated_pose[2]))
                if abs(yaw_error)>.12:
                    return np.array([0.,0.,np.clip(1.2*yaw_error,-.6,.6)],dtype=np.float32)
                if (getattr(perception,'debug_known_boxes',False)
                        and not perception.freeze_landmark(self.cargo,now=now)):
                    self._fail('箱体真值地标无效，拒绝校准')
                    return np.zeros(3,dtype=np.float32)
                self.parking_acquired=False
                self.t.state='acquire'
                self.phase_elapsed=0.
                self.orientation_stamp=now
                self.orientation_frame=perception.detector.frame_id
                self.t.note='工作航向就绪 · 等待转正后的新相机帧'
                return np.zeros(3,dtype=np.float32)
            self.phase_elapsed+=dt
            if (context_valid and perception.last_scan_time>self.orientation_stamp and
                    perception.detector.frame_id>self.orientation_frame):
                self.t.state='calibrate'
                self.phase_elapsed=0.
                self.calibration_after_stamp=now
                self.calibration_after_frame=perception.detector.frame_id
                perception.alignment.pending=None
                return np.zeros(3,dtype=np.float32)
            self.m.refresh_perception()
            if self.phase_elapsed>5.:
                self._fail('转正后缺少有效新相机帧，拒绝伸臂')
            return np.zeros(3,dtype=np.float32)
        if self.t.state in ('calibrate','final','align','settle'):
            self.phase_elapsed+=dt
            # Reentering a phase resets its stable samples, never its budget.
            budgets=getattr(self,'terminal_budgets',{})
            budget_phase='align' if self.t.state=='final' else self.t.state
            budgets[budget_phase]=budgets.get(budget_phase,0.)+dt
            self.terminal_budgets=budgets
            if budgets[budget_phase]>{'calibrate':5.,'align':5.,'settle':3.}[budget_phase]:
                self._fail('地标校准、坐标对位或停稳累计超时，拒绝伸臂')
                return np.zeros(3,dtype=np.float32)
            perception=self.m.perception
            now=float(self.m.sensor_time)
            pose=perception.context_pose
            context=perception.alignment.context
            valid=(perception.estimator_valid and valid_estimate(pose)
                   and valid_estimate(perception.estimated_pose)
                   and 0<=now-perception.raw_stamp<=VISION_MAX_AGE
                   and perception.pose_source not in ('invalid','relocalizing'))
            if not valid:
                self.settle_poses=[]
                self.parking_acquired=False
                self.t.state='orient';self.heading_context=None
                self.heading_elapsed=0.;self.phase_elapsed=0.
                return np.zeros(3,dtype=np.float32)
            alignment=perception.alignment
            if (not alignment.valid or alignment.large_pending
                    or alignment.accepted is None or alignment.accepted.target!=self.cargo.index
                    or alignment.accepted.frame_id<=getattr(self,'calibration_after_frame',-1)):
                self.parking_acquired=False
                self.t.state='calibrate'
                self.t.note='导航完成 · 已知箱心地标仅校准机器人XY'
                self.m.refresh_perception()
                if self.phase_elapsed>5.:
                    self._fail('缺少两帧一致地标定位证据，拒绝取箱')
                return np.zeros(3,dtype=np.float32)
            evidence=perception.landmark_evidence
            if (self.t.state!='calibrate' and evidence is not None
                    and 0<=now-evidence.stamp<=VISION_MAX_AGE
                    and (evidence.category!=alignment.accepted.category
                         or evidence.source!=alignment.accepted.source
                         or evidence.landmark_source!=alignment.accepted.landmark_source)):
                alignment.pending=None
                self.parking_acquired=False
                self.settle_poses=[]
                self.t.state='calibrate';self.phase_elapsed=0.
                self.t.note='新合格类别变化 · 停止并等待两幅新同类地标证据'
                return np.zeros(3,dtype=np.float32)
            if not alignment.authorized(self.cargo.index,now,evidence):
                self.parking_acquired=False
                self.settle_poses=[]
                self.t.state='calibrate';self.phase_elapsed=0.
                self.t.note='当前地标证据失鲜或不一致 · 停止并重新校准'
                self.m.refresh_perception()
                return np.zeros(3,dtype=np.float32)
            # Known world xyz stays fixed. Camera aligns XY only; the declared
            # standing calibration supplies the body-frame grasp height.
            landmark=perception.landmarks[self.cargo.index]
            center=pick_target_body(landmark,pose)
            _,inside_workspace=pick_coordinate_command(landmark,pose,perception.base_height,self.side)
            if getattr(self.m, 'debug_arm_truth', False) and inside_workspace:
                # Navigation and the first calibration have completed. The
                # original parking range is sufficient for the truth arm;
                # do not restart gait to chase its interior or a stable estimate.
                if (evidence is not None and evidence.context == context
                        and 0 <= now-evidence.stamp <= VISION_MAX_AGE):
                    self._begin_truth_pick(landmark, evidence, context)
                else:
                    self.t.note = '已进入抓取范围 · 等待本次校准证据'
                    self.m.refresh_perception()
                return np.zeros(3, dtype=np.float32)
            if inside_workspace:
                evidence = evidence if evidence is not None else alignment.accepted
                if (evidence is None or evidence.context != context
                        or not 0 <= now-evidence.stamp <= VISION_MAX_AGE
                        or not alignment.authorized(self.cargo.index,now,evidence)):
                    self.t.note='已进入抓取范围 · 等待首次校准授权'
                    self.m.refresh_perception()
                    return np.zeros(3,dtype=np.float32)
                if (not self.m.arms.body_path_feasible(self.side,center)
                        or (self.side == -1 and not self.m.arms.body_path_feasible(
                            self.side,center+np.array([.025,0.,0.])))):
                    self._fail('固定目标接触、悬停或原前向余量超出机械臂工作空间')
                    return np.zeros(3,dtype=np.float32)
                self.grasp_snapshot=dict(landmark=landmark.copy(),category=evidence.category,
                    revision=alignment.revision,context=context,frame_id=evidence.frame_id,stamp=evidence.stamp,
                    offset=alignment.offset.copy(),source=evidence.source,
                    category_source=evidence.category_source,landmark_source=evidence.landmark_source,
                    routing_category=self.m.category(self.cargo) if getattr(perception,'debug_known_boxes',False) else evidence.category,
                    control_source='estimated_body')
                self.parking_acquired=True
                self.settle_poses=[]
                self.t.state='reach'
                self.phase_elapsed=0.
                if self._command_pick(center):
                    perception.alignment_locked=True
                    perception.alignment_allow_commit=False
                    self.t.note='已进入抓取范围 · 停止校准并按冻结估计伸臂'
                return np.zeros(3,dtype=np.float32)
            if not inside_workspace:self.parking_acquired=False
            command,aligned=pick_coordinate_command(landmark,pose,perception.base_height,self.side,
                acquire_interior=not getattr(self,'parking_acquired',False))
            if aligned:
                if not self.m.arms.body_path_feasible(self.side,center):
                    self._fail('固定地标接触或悬停点超出标定工作空间')
                    return np.zeros(3,dtype=np.float32)
                margin=(self.side!=-1 or self.m.arms.body_path_feasible(self.side,center+np.array([.025,0.,0.])))
                if not margin:
                    self.parking_acquired=False
                    if center[0]<=ARM_PICK_STAND_OFFSET:
                        self._fail('当前停车点缺少原IK前向余量，拒绝伸臂')
                        return np.zeros(3,dtype=np.float32)
                    command,aligned=pick_coordinate_command(landmark,pose,perception.base_height,
                                                            self.side,forward_margin=False,
                                                            acquire_interior=not getattr(self,'parking_acquired',False))
            if self.t.state=='calibrate':
                self.t.state='align';self.phase_elapsed=0.
            if not aligned:
                if self.t.state=='settle':
                    self.settle_poses=[];self.phase_elapsed=0.
                self.t.state='align';self.t.note='按固定箱心坐标与校准机器人定位对位'
                if self.phase_elapsed>5.:
                    self._fail('坐标对位未完成，拒绝超时伸臂')
                    return np.zeros(3,dtype=np.float32)
                return command
            self.parking_acquired=True
            if self.t.state!='settle':
                self.t.state='settle';self.phase_elapsed=0.
                self.settle_poses=[];self.settle_context=context
            if context!=self.settle_context:
                self.parking_acquired=False
                self.settle_poses=[];self.t.state='calibrate';self.phase_elapsed=0.
                return np.zeros(3,dtype=np.float32)
            trial=self.settle_poses+[(now,pose.copy())]
            positions=np.array([v[1][:2] for v in trial]);headings=[_wrap(v[1][2]-trial[0][1][2]) for v in trial]
            spread=float(np.max(np.linalg.norm(positions[:,None]-positions[None,:],axis=2)))
            self.settle_poses=trial if spread<=.010 and np.ptp(headings)<=.02 else [(now,pose.copy())]
            self.t.note='坐标已对准 · 底盘零命令等待估计位姿停稳'
            if now-self.settle_poses[0][0]>=.4-1e-8:
                evidence=perception.landmark_evidence
                if (alignment.authorized(self.cargo.index,now,evidence) and self.m.observation(self.cargo) is not None and evidence is not None
                        and 0<=now-evidence.stamp<=VISION_MAX_AGE
                        and evidence.context==context and evidence.category==alignment.accepted.category):
                    if (not self.m.arms.body_path_feasible(self.side,center)
                            or (self.side==-1 and not self.m.arms.body_path_feasible(self.side,center+np.array([.025,0.,0.])))):
                        self._fail('冻结前固定地标接触或悬停点不再可达')
                        return np.zeros(3,dtype=np.float32)
                    self.grasp_snapshot=dict(landmark=landmark.copy(),category=evidence.category,
                        revision=alignment.revision,context=context,frame_id=evidence.frame_id,stamp=evidence.stamp,
                        offset=alignment.offset.copy(),source=evidence.source,
                        category_source=evidence.category_source,landmark_source=evidence.landmark_source,
                        routing_category=self.m.category(self.cargo) if getattr(perception,'debug_known_boxes',False) else evidence.category)
                    self.box_center=center
                    self.t.state='reach';self.phase_elapsed=0.
                    if not self._command_pick(center):
                        return np.zeros(3,dtype=np.float32)
                    self.t.note=('机械臂真值抓取 · 真实箱心/机身高度与姿态' if getattr(self.m,'debug_arm_truth',False)
                                 else '已知坐标与地标定位授权 · 机械臂伸出')
                    return np.zeros(3,dtype=np.float32)
                self.m.refresh_perception()
            if self.phase_elapsed>3.:
                self._fail('停稳或新鲜地标授权不足，拒绝伸臂')
            return np.zeros(3,dtype=np.float32)
        if self.t.state == "reach":
            self.phase_elapsed += dt
            from .landmark_localization import qualified_measurement_source
            perception=self.m.perception;alignment=perception.alignment
            snapshot=getattr(self,'grasp_snapshot',None)
            now=float(self.m.sensor_time);pose=perception.context_pose
            truth_active=(getattr(self.m, 'debug_arm_truth', False)
                          and getattr(self, 'truth_grasp_started', False))
            if not truth_active and (snapshot is None or not perception.estimator_valid or not valid_estimate(pose)
                    or not 0<=now-perception.raw_stamp<=VISION_MAX_AGE
                    or alignment.context!=snapshot['context'] or alignment.revision!=snapshot['revision']
                    or not alignment.valid or alignment.large_pending):
                self._fail('地标动作定位上下文失效，停止取箱')
                return np.zeros(3,dtype=np.float32)
            if not self.m.cargo.side_available(self.side):
                self._fail("目标机械臂已被占用")
                return np.zeros(3, dtype=np.float32)
            if not self._command_pick(None if truth_active else self.box_center):
                return np.zeros(3,dtype=np.float32)
            if self.m.arms.is_reached(self.side, ARM_REACH_TOLERANCE):
                box_quat = None
                if self.m.m_robot is not None:
                    box_quat = self.m.m_robot.data.xquat[self.cargo.body_id]
                # Coverage is a physical contact check against the actual box
                # top, not the arm's control target.  A cup overhanging an edge
                # must not attach.
                if self.m.arms.grasp_coverage(
                    self.side, self.m.cargo.position(self.cargo), box_quat
                ):
                    if truth_active:
                        self.lift_initial_z = float(self.m.cargo.position(self.cargo)[2])
                        self.lift_relative = self._truth_relative_position()
                        self.lift_hold_since = None
                        self.lift_max_slip = 0.
                    self.m.cargo.attach(self.cargo, self.side)
                    self.m.perception.retired_landmarks.add(self.cargo.index)
                else:
                    # Retain the physical retry window. Normal control keeps
                    # its frozen map target; explicit debug control tracks truth.
                    self.coverage_wait += dt
                    if self.coverage_wait < 0.9:
                        return np.zeros(3,dtype=np.float32)
                    self._fail("吸盘未完全覆盖箱顶")
                    self.m.log(
                        f"吸盘未完全覆盖 #{self.cargo.index} 箱顶 · 不吸附",
                        "warn",
                    )
                    return np.zeros(3, dtype=np.float32)
                self.m.arms.carry(self.side)
                self.t.state = "lift"
                self.phase_elapsed = 0.0
                self.t.note = "吸盘吸附 · 举升到高位"
                self.m.log(
                    f"吸盘吸附 #{self.cargo.index} · 举升到高位",
                    "pickup")
            elif self.phase_elapsed > 3.4:
                self._fail("吸盘未到达箱顶")
                self.m.log(f"吸盘取箱失败 #{self.cargo.index} · 超出工作空间", "warn")
            return np.zeros(3, dtype=np.float32)
        if self.t.state == "lift":
            self.phase_elapsed += dt
            if getattr(self.m, 'debug_arm_truth', False) and getattr(self, 'truth_grasp_started', False):
                self.m.arms.carry(self.side)
                if self._truth_lift_complete():
                    self.t.state = "done"
                return np.zeros(3, dtype=np.float32)
            if not self._normal_pick_context_valid():
                self._fail('举升估计定位上下文失效，停止任务并保留吸附')
                return np.zeros(3,dtype=np.float32)
            self.m.arms.carry(self.side)
            from .arms import arm_body_fk
            arm=self.m.arms.arms[self.side]
            carry_cup=arm_body_fk(arm.target_joints,self.side)
            if (self.phase_elapsed > .40 and
                    np.linalg.norm(self.m.arms.cup_body(self.side)-carry_cup)<=ARM_REACH_TOLERANCE):
                self.t.state = "done"
            return np.zeros(3, dtype=np.float32)
        return np.zeros(3, dtype=np.float32)

    def _normal_pick_context_valid(self):
        p=self.m.perception
        snapshot=getattr(self,'grasp_snapshot',None)
        return (snapshot is not None and p.estimator_valid and valid_estimate(p.context_pose)
                and 0 <= self.m.sensor_time-p.raw_stamp <= VISION_MAX_AGE
                and p.alignment.context == snapshot['context']
                and p.alignment.revision == snapshot['revision']
                and p.alignment.valid and not p.alignment.large_pending)

    def _truth_relative_position(self):
        from .arms import quat_rotate_inv
        cargo = self.m.cargo
        wrist = cargo.wrist_body[self.side]
        return quat_rotate_inv(cargo.data.xquat[wrist],
                               cargo.position(self.cargo)-cargo.data.xpos[wrist])

    def _truth_lift_complete(self):
        cargo = self.m.cargo
        eq = cargo.grasp_eq[(self.side, self.cargo.index)]
        slip = float(np.linalg.norm(self._truth_relative_position()-self.lift_relative))
        self.lift_max_slip = max(self.lift_max_slip, slip)
        if (self.cargo.side != self.side or cargo.grasp_active.get(self.cargo.index) != eq
                or not cargo.data.eq_active[eq] or self.lift_max_slip >= DEBUG_LIFT_MAX_SLIP):
            self._fail('真实举升吸附丢失或腕部相对滑移超过4mm')
            return False
        if float(cargo.position(self.cargo)[2])-self.lift_initial_z < DEBUG_LIFT_MIN_RISE:
            self.lift_hold_since = None
            return False
        if self.lift_hold_since is None:
            self.lift_hold_since = self.m.sensor_time
        return self.m.sensor_time-self.lift_hold_since >= DEBUG_LIFT_HOLD-1e-8

    def on_stuck(self, mission) -> None:
        """Back off once and replan; fail the target on the second block."""
        self.stuck_recoveries += 1
        if self.t.state in ("approach", "orient", "acquire", "final", "align") and self.stuck_recoveries < 2:
            self._replan()
            if self.t.state != "failed":
                self.t.state = "approach"
                self.t.note = "底盘卡死后重新规划"
                self.phase_elapsed = 0.0
                return
        self._fail("底盘反复卡死")

    @property
    def done(self):
        return self.t.state in ("done", "failed")


class DeliverTask:
    """Lower one box per arm into the matching home zone, then stack if needed."""

    def __init__(self, mission, category: str):
        self.m = mission
        self.category = category
        self.t = TaskState("deliver", timeout=30.0)
        self.follower = ScanPathFollower(self.m.planner)
        self.phase_elapsed = 0.0
        self.replans = 0
        self.stuck_recoveries = 0
        self.side = 0
        self.placed = 0
        self.target_level = 0
        self.released_cargo=None
        self.placement_since=None
        self.placement_samples=[]
        self.placement_verified=False
        self.place_anchor = None
        self.patch_proof = None
        self.observe_after_frame = -1
        self.observe_after_stamp = -1.
        self.patch_ever_captured = False
        self.place_observation_context = None
        self.place_body_center = None
        zx, zy = HOME[category]
        self.zone = (zx, zy)
        self.target_xy = (zx, zy)
        self._begin_side(self._next_side())

    def _carried(self):
        return [c for c in self.m.cargo.carried if self.m.category(c)==self.category]

    def _next_side(self) -> int:
        remaining = self._carried()
        if not remaining:
            return 0
        # Alternate flanks so both arms can place in the same zone.
        return remaining[0].side

    def _begin_side(self, side: int):
        self.side = side
        if side == 0:
            self.t.state = "done"
            return
        zx, zy = self.zone
        goal = (zx - ZONE_OBSERVE_STAND_OFFSET, zy - side * ARM_PLACE_SIDE_OFFSET)
        self.t.approach = (float(goal[0]), float(goal[1]))
        obstacles = []
        for o in self.m.cargo.cargo:
            if o.side != 0:
                continue
            p = self.m._pos(o)
            # The box already in the target zone is the stack base; keep it
            # passable enough to reach the placement point, but protect every
            # other box with the robot's full footprint.
            if math.hypot(p[0] - self.zone[0], p[1] - self.zone[1]) < 0.55:
                radius = 0.26
            elif any(math.hypot(p[0] - hx, p[1] - hy) < 0.65 for hx, hy in HOME.values()):
                radius = 0.10 + ROBOT_RADIUS + 0.08
            else:
                radius = 0.10 + ROBOT_RADIUS
            obstacles.append((p[0], p[1], radius))
        plan = self.m.planner.plan(
            self.m.pose, self.t.approach, obstacles,
            clear_start=True, clear_goal=True)
        self.t.points = plan.points
        self.follower.set(plan)
        self.target_level = None
        if not plan.ok:
            self._abort("归位区无可行路径")

    def _abort(self, note: str) -> None:
        """Failed delivery: keep the already grasped box high, not on the floor.

        If the base gives up mid-placement, the cup may still hold a box at
        ground level.  Driving to the next task like that drags the box through
        the field, so bring every carried box back to the carry pose first.
        """
        self.t.state = "failed"
        self.t.note = note
        if self.m.arms is not None:
            for cargo in self.m.cargo.carried:
                self.m.arms.carry(cargo.side)

    def _replan(self):
        self.replans += 1
        obstacles = []
        for o in self.m.cargo.cargo:
            if o.side != 0:
                continue
            p = self.m._pos(o)
            if math.hypot(p[0] - self.zone[0], p[1] - self.zone[1]) < 0.55:
                radius = 0.26
            elif any(math.hypot(p[0] - hx, p[1] - hy) < 0.65 for hx, hy in HOME.values()):
                radius = 0.10 + ROBOT_RADIUS + 0.08
            else:
                radius = 0.10 + ROBOT_RADIUS
            obstacles.append((p[0], p[1], radius))
        plan = self.m.planner.plan(
            self.m.pose, self.t.approach, obstacles,
            clear_start=True, clear_goal=True, extra_clearance=self.replans)
        self.t.points = plan.points
        self.follower.set(plan)
        if not plan.ok:
            self._abort("归位区无可行绕行路径")

    def _place_context(self):
        p = self.m.perception
        return (p.pose_source, p.raw_generation, p.epoch, p.alignment.revision)

    def _place_base(self):
        p = getattr(self.m, 'perception', None)
        if (p is None or getattr(self,'place_anchor',None) is None or not p.estimator_valid or not valid_estimate(self.m.pose)
                or not 0 <= self.m.sensor_time-p.raw_stamp <= VISION_MAX_AGE):
            return None
        return self.place_anchor.pose(self.m.pose, self._place_context())

    def _place_patch(self):
        p = self.m.perception
        if (not p.estimator_valid or not valid_estimate(self.m.pose)
                or not valid_estimate(p.estimated_pose)
                or not 0 <= self.m.sensor_time-p.last_scan_time <= VISION_MAX_AGE
                or not 0 <= self.m.sensor_time-p.raw_stamp <= VISION_MAX_AGE
                or p.detector.frame_id <= self.observe_after_frame
                or p.last_scan_time <= getattr(self,'observe_after_stamp',-1.)):
            return None
        return detect_place_patch(p.detector.last_rgb, p.detector.last_depth,
            self.category, self.side, frame_id=p.detector.frame_id,
            stamp=p.last_scan_time, context=self._place_context(),estimated_pose=p.estimated_pose)

    def _zone_observation(self):
        if self.m.perception is None:
            return None
        pose = self._place_base()
        if pose is None:
            return None
        capture_pose=self.place_anchor.pose(self.m.perception.estimated_pose,self._place_context())
        if capture_pose is None:
            return None
        observation=self.m.perception.approach_zone(self.category,self.m.sensor_time,
            estimated_pose=capture_pose, current_pose=pose, frame_identity=self.place_anchor.identity)
        return observation if observation.level is not None else None

    def _place_in_range(self, pose, observation):
        if observation.level not in (0,1):
            return False
        xy=self.zone if observation.level==0 else observation.support_center
        if xy is None:
            return False
        body=placement_body_center(np.array([*xy[:2],.101 if observation.level==0 else .301]),pose)
        return (self.side==-1 and .455 < body[0] < .505 and -.20 <= body[1] <= -.05
                and abs(_wrap(float(pose[2]))) < .12)

    def _start_place(self, observation):
        pose = self._place_base()
        if pose is None:
            self._abort('放置定位锚点失效，保持载荷')
            return False
        self.target_level = observation.level
        self.target_xy = self._stack_target_xy()
        if self.target_xy is None or observation.level not in (0, 1):
            self._abort('缺少有效支撑中心，拒绝下放')
            return False
        self.target_z = .101 if observation.level == 0 else .301
        center = np.array([*self.target_xy, self.target_z])
        body_center=placement_body_center(center,pose)
        body_center[0]-=ARM_PLACE_FORWARD_BACKOFF
        if not self.m.arms.body_path_feasible(self.side, body_center):
            self._abort('放置接触或悬停点超出机械臂工作空间')
            return False
        self.support = observation
        self.place_body_center=body_center.copy()
        # Store the same shifted target for release bookkeeping, once at handoff.
        from .place_calibration import rotation
        self.target_xy=tuple(np.asarray(self.target_xy)-rotation(pose[2])@np.array([ARM_PLACE_FORWARD_BACKOFF,0.]))
        self.t.state = 'lower'
        self.phase_elapsed = 0.
        self.m.arms.place_body(self.side,self.place_body_center)
        self.t.note = '色块XY校准后 · 固定高度吸盘下放'
        return True

    def _stack_target_xy(self):
        observation=self._zone_observation()
        if observation is None or observation.level is None:
            return None
        if observation.level==0:
            return self.zone
        if observation.support_center is None:
            return None
        return tuple(float(v) for v in observation.support_center[:2])

    def tick(self, dt: float) -> np.ndarray:
        self.t.elapsed += dt
        if self.m.cargo.carried_count == 0 and self.t.state not in ("raise","retreat","verify_place","failed"):
            self.t.state = "done"
            return np.zeros(3, dtype=np.float32)
        if (getattr(getattr(self.m,'perception',None),'debug_known_boxes',False) and getattr(self,'released_cargo',None) is not None):
            supported=self.m.perception.placement_supported(self.released_cargo,self.category,self.target_z,self.m.sensor_time)
            if supported:
                position=self.m.perception.observation(self.released_cargo,self.m.sensor_time).position
                samples=getattr(self,'placement_samples',[])+[position.copy()]
                spread=float(np.max(np.linalg.norm(np.asarray(samples)[:,None]-np.asarray(samples)[None,:],axis=2)))
                if spread>.010:
                    samples=[position.copy()];self.placement_since=None
                self.placement_samples=samples
                if self.placement_since is None:self.placement_since=self.m.sensor_time
                self.placement_verified=self.m.sensor_time-self.placement_since>=1.6-1e-8
            else:
                self.placement_since=None;self.placement_samples=[];self.placement_verified=False
        if self.t.elapsed > self.t.timeout:
            self._abort("投放超时")
            return np.zeros(3, dtype=np.float32)
        if self.t.state == "failed":
            return np.zeros(3, dtype=np.float32)
        if self.t.state == "idle":
            self.t.state = "approach"
            self.t.note = "前往归位区"
        if self.t.state == "approach":
            cmd, target, remain = self.follower.command(
                self.m.pose, lookahead=0.62, speed=0.48, fine_distance=0.46, dt=dt)
            if self.follower.stuck:
                if self.replans >= 2:
                    self._abort("归位路径受阻，重规划失败")
                    return np.zeros(3, dtype=np.float32)
                self._replan()
                self.m.log(f"投放路径停滞 · 扩大避障重规划 {self.replans}/2", "warn")
                return np.zeros(3, dtype=np.float32)
            if remain < .30:
                self.t.state='prepare_place_heading'
                self.phase_elapsed=0.
                self.place_anchor=None
                self.patch_proof=None
                self.patch_ever_captured=False
                self.place_observation_context=self._place_context()
                self.observe_after_frame=self.m.perception.detector.frame_id
                self.t.note='导航完成 · 按估计航向转正后观察色块'
                return np.zeros(3,dtype=np.float32)
            return cmd
        if self.t.state=='prepare_place_heading':
            self.phase_elapsed += dt
            p=self.m.perception
            if self._place_context() != self.place_observation_context:
                self._abort('放置观察估计来源或上下文变化，保持载荷')
                return np.zeros(3,dtype=np.float32)
            if (not p.estimator_valid or not valid_estimate(self.m.pose)
                    or not 0 <= self.m.sensor_time-p.raw_stamp <= VISION_MAX_AGE):
                self._abort('放置观察航向准备估计失效，保持载荷')
                return np.zeros(3,dtype=np.float32)
            if self.phase_elapsed > 5.:
                self._abort('放置观察航向准备超时，保持载荷')
                return np.zeros(3,dtype=np.float32)
            yaw=_wrap(float(self.m.pose[2]))
            if abs(yaw) <= PLACE_HEADING_TOLERANCE:
                self.t.state='observe_zone'
                self.phase_elapsed=0.
                self.observe_after_frame=p.detector.frame_id
                self.observe_after_stamp=float(self.m.sensor_time)
                self.patch_proof=None
                self.t.note='航向就绪 · 等待之后的两幅新RGB-D色块证据'
                return np.zeros(3,dtype=np.float32)
            return _place_motion(np.array([0.,0.,np.clip(-2*yaw,-PLACE_HEADING_RATE_LIMIT,PLACE_HEADING_RATE_LIMIT)],dtype=np.float32))
        if self.t.state=='observe_zone':
            self.phase_elapsed += dt
            command = np.zeros(3, dtype=np.float32)
            if self.phase_elapsed > PLACE_PATCH_TIMEOUT:
                self._abort('观察位色块或支撑校准超时，保持载荷')
                return command
            p=self.m.perception
            if self._place_context() != self.place_observation_context:
                self._abort('放置观察估计来源或上下文变化，保持载荷')
                return np.zeros(3,dtype=np.float32)
            if (not p.estimator_valid or not valid_estimate(self.m.pose)
                    or not 0 <= self.m.sensor_time-p.raw_stamp <= VISION_MAX_AGE):
                self._abort('观察位估计失效，保持载荷')
                return command
            yaw = self.m.pose[2]
            if abs(yaw) > PLACE_HEADING_TOLERANCE:
                self.patch_proof = None
                command[2] = np.clip(-2*yaw, -PLACE_HEADING_RATE_LIMIT, PLACE_HEADING_RATE_LIMIT)
                return command
            self.m.refresh_perception()
            if self._place_context() != self.place_observation_context:
                self._abort('放置观察估计来源或上下文变化，保持载荷')
                return np.zeros(3,dtype=np.float32)
            patch = self._place_patch()
            if patch is None:
                self.patch_proof = None
                self.t.note='等待期望类别完整地面色块'
                if not self.patch_ever_captured:
                    delta=np.asarray(self.t.approach)-np.asarray(self.m.pose[:2])
                    if np.linalg.norm(delta) >= .035:
                        from .place_calibration import rotation
                        command[:2]=np.clip(rotation(yaw).T@delta,-.12,.12)
                return _place_motion(command)
            self.patch_ever_captured=True
            if not valid_estimate(patch.capture_pose):
                self.patch_proof=None
                return command
            trial_anchor=PlacementAnchor.from_patch(self.zone,patch.capture_pose,patch)
            final_pose=np.array([self.zone[0]-ARM_PLACE_STAND_OFFSET,
                                 self.zone[1]-self.side*ARM_PLACE_SIDE_OFFSET,0.])
            travel=float(np.linalg.norm(final_pose[:2]-trial_anchor.anchor_xy))
            if travel > .25 or abs(_wrap(float(patch.capture_pose[2]))) > .15:
                self.patch_proof=None
                # A qualified measured patch may guide inward entry; no blind fallback.
                residual=patch.error_body(self.side)
                command[:2]=np.clip(1.15*residual,-.12,.12)
                return _place_motion(command)
            previous = self.patch_proof
            self.patch_proof = patch
            if (previous is None or patch.frame_id <= previous.frame_id or patch.stamp <= previous.stamp
                    or patch.context != previous.context
                    or not valid_estimate(previous.capture_pose)
                    or abs(_wrap(patch.capture_pose[2]-previous.capture_pose[2])) > .020
                    or np.any(abs(patch.body_xyz[:2]-previous.body_xyz[:2]) > PLACE_PATCH_CONSISTENCY)):
                return command
            self.place_anchor = trial_anchor
            pose = self._place_base()
            if pose is None or not self.m.perception.remember_zone(self.category,self.m.sensor_time,
                    estimated_pose=self.place_anchor.pose(self.m.perception.estimated_pose,self._place_context()),
                    frame_identity=self.place_anchor.identity):
                self.place_anchor = None
                self.t.note='色块已确认 · 支撑深度不足'
                return command
            self.t.approach=(self.zone[0]-ARM_PLACE_STAND_OFFSET,
                             self.zone[1]-self.side*ARM_PLACE_SIDE_OFFSET)
            self.t.state='final'
            self.phase_elapsed=0.
            self.t.note='冻结色块XY定位 · 同一估计坐标系接近'
            return command
        if self.t.state in ('final', 'align', 'lower'):
            place_pose = self._place_base()
            if place_pose is None:
                self._abort('放置估计来源或校准上下文失效，保持载荷')
                return np.zeros(3,dtype=np.float32)
        if self.t.state in ('final','align'):
            observation=self._zone_observation()
            if observation is not None and self._place_in_range(place_pose,observation):
                self._start_place(observation)
                return np.zeros(3,dtype=np.float32)
        if self.t.state == "final":
            if self._zone_observation() is None:
                self._abort('短距离接近支撑证据失效，停止投放')
                return np.zeros(3,dtype=np.float32)
            dx = self.t.approach[0] - place_pose[0]
            dy = self.t.approach[1] - place_pose[1]
            yaw = place_pose[2]
            ex = math.cos(yaw) * dx + math.sin(yaw) * dy
            ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
            self.phase_elapsed += dt
            cmd = np.array([
                float(np.clip(1.15 * ex, -0.20, 0.20)),
                float(np.clip(1.15 * ey, -0.20, 0.20)),
                float(np.clip(-1.6 * yaw, -0.35, 0.35)),
            ], dtype=np.float32)
            if math.hypot(dx, dy) < 0.05 or self.phase_elapsed > 2.4:
                self.t.state = "align"
                self.phase_elapsed = 0.0
                self.t.note = "对准归位区"
            return _place_motion(cmd)
        if self.t.state == "align":
            if self._zone_observation() is None:
                self._abort('投放对位支撑证据失效，停止投放')
                return np.zeros(3,dtype=np.float32)
            dx = self.t.approach[0] - place_pose[0]
            dy = self.t.approach[1] - place_pose[1]
            yaw = place_pose[2]
            ex = math.cos(yaw) * dx + math.sin(yaw) * dy
            ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
            err = _wrap(0.0 - yaw)
            self.phase_elapsed += dt
            cmd = np.array([
                float(np.clip(0.9 * ex, -0.15, 0.15)),
                float(np.clip(0.9 * ey, -0.15, 0.15)),
                float(np.clip(3.0 * err, -1.0, 1.0)),
            ], dtype=np.float32)
            if self.phase_elapsed>6.:
                self._abort('投放对位失败，拒绝超时下放')
                return np.zeros(3,dtype=np.float32)
            return _place_motion(cmd)
        if self.t.state=='lower':
            self.phase_elapsed+=dt
            # The pre-lowering observation must still be recent. Do not infer
            # support from our just-commanded box or a physical cargo list.
            if self._zone_observation() is None or not self.support.fresh(self.m.sensor_time,3.):
                self._abort('下放支撑观测过期，保持载荷并重新观察')
                return np.zeros(3,dtype=np.float32)
            z=self.target_z
            center=np.array([*self.target_xy,z])
            if not self.m.arms.body_path_feasible(self.side,self.place_body_center):
                self._abort('下放路径已不可达，保持载荷')
                return np.zeros(3,dtype=np.float32)
            self.m.arms.place_body(self.side,self.place_body_center)
            if self.m.arms.is_reached(self.side,.008):
                cargo=self.m.cargo.release(self.category,self.side)
                self.m.perception.invalidate_zone(self.category)
                if cargo is not None:
                    self.released_cargo=cargo
                    self.placed+=1  # bookkeeping only, never an occupancy measurement
                    if self.m.perception is not None:
                        self.m.perception.set_position(cargo,np.array([*self.target_xy,z]))
                self.m.arms.retract(self.side)
                self.t.state='raise'
                self.phase_elapsed=0.
                self.m.log(f'释放持箱侧 {self.side} · 目标区 {CATEGORY_ZH[self.category]}，等待视觉复核','info')
            elif self.phase_elapsed>4.:
                self._abort('吸盘未到达放箱点，拒绝超时释放')
            return np.zeros(3,dtype=np.float32)
        if self.t.state == "raise":
            self.phase_elapsed += dt
            # Keep the base still until the suction has finished its vertical
            # retract.  The retract target is a world point; driving away while
            # it is still active makes the arm chase a point behind the robot
            # and produces a fully-stretched / yaw-limit "wrong" solution.
            arm_mode = self.m.arms.arms[self.side].mode if self.side else "stow"
            if arm_mode == "stow" and self.phase_elapsed > 0.45:
                nxt = self._next_side()
                if nxt == 0:
                    self.t.state = "retreat"
                    self.phase_elapsed = 0.0
                else:
                    self.replans = 0
                    self._begin_side(nxt)
                    self.t.state = "approach"
                    self.t.note = "换另一侧吸盘投放"
                    self.m.log("换另一侧吸盘 · 继续投放", "info")
            if self.phase_elapsed>1.5 and arm_mode!='stow':
                self._abort('吸盘未完成收回，拒绝底盘撤离')
            return np.zeros(3, dtype=np.float32)
        if self.t.state == "retreat":
            self.phase_elapsed += dt
            if self.phase_elapsed > 1.6:
                if (getattr(getattr(self.m,'perception',None),'debug_known_boxes',False) and not self.placement_verified):
                    self._abort('释放箱未持续稳定支撑，拒绝推进序列')
                    return np.zeros(3,dtype=np.float32)
                self.t.state = "done"
                return np.zeros(3, dtype=np.float32)
            if self.phase_elapsed < PLACE_RETREAT_SECONDS:
                return np.array([-0.30, 0.0, 0.0], dtype=np.float32)
            return np.zeros(3,dtype=np.float32)
        return np.zeros(3, dtype=np.float32)

    def on_stuck(self, mission) -> None:
        self.stuck_recoveries += 1
        if self.t.state in ("approach", "final", "align") and self.stuck_recoveries < 2:
            self._replan()
            if self.t.state != "failed":
                self.t.state = "approach"
                self.t.note = "底盘卡死后重新规划"
                self.phase_elapsed = 0.0
                return
        self.t.state = "failed"
        self.t.note = "底盘反复卡死"

    @property
    def done(self):
        return self.t.state in ("done", "failed")
    @property
    def done_legacy(self):  # pragma: no cover - compatibility marker
        return self.done


