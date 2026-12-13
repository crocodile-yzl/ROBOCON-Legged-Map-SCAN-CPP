"""仿真里验证归位区视觉校准：无载、持箱、色块被箱压住、站位偏移。

只用于离线实验。检测器只吃 RGB-D；HOME 真值只用于最后算误差。
不会修改任务代码或仿真场景。

    MUJOCO_GL=egl ./scripts/with_project_env.sh \
        python tests/check_place_vision.py --all
"""
from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.arms import ArmController, quat_from_yaw, quat_rotate, solve_arm_ik
from sim.cargo import CARGO_Z, CargoManager
from sim.config import (ARM_CARRY_BOX, ARM_PLACE_SIDE_OFFSET,
                        ARM_PLACE_STAND_OFFSET, CAMERA_FOV_Y, CAMERA_HEIGHT,
                        CAMERA_OFFSET, CAMERA_WIDTH, HOME, HOME_ORDER,
                        MISSION_ARM_SIDE, POLICY, SCENE,
                        VISION_NOMINAL_BASE_HEIGHT, ZONE_OBSERVE_STAND_OFFSET)
from sim.robot import SdogPolicy
from sim.zone_patch_detector import (PATCH_SIZE, annotate, camera_basis,
                                     camera_to_world, detect_patches)


def set_base(policy, xy, yaw, z=VISION_NOMINAL_BASE_HEIGHT):
    q = policy.qpos_adr
    policy.data.qpos[q:q + 3] = [xy[0], xy[1], z]
    policy.data.qpos[q + 3:q + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    mujoco.mj_forward(policy.model, policy.data)


def set_carry(policy, arms, cargo_manager, side, box_index):
    """把一条臂摆到 carry 姿态，并把一只箱焊在吸盘上。"""
    base_pos = policy.data.qpos[policy.qpos_adr:policy.qpos_adr + 3].copy()
    base_quat = policy.data.qpos[policy.qpos_adr + 3:policy.qpos_adr + 7].copy()
    local = np.array([ARM_CARRY_BOX[0], side * ARM_CARRY_BOX[1], ARM_CARRY_BOX[2]])
    cup_local = local + np.array([0., 0., 0.10])
    cup_world = base_pos + quat_rotate(base_quat, cup_local)
    arm = arms.arms[side]
    joints = solve_arm_ik(base_pos, base_quat, cup_world, side, arm.limits)
    for qa, qd, value in zip(arm.qpos_adrs, arm.dof_adrs, joints):
        policy.data.qpos[qa] = value
        policy.data.qvel[qd] = 0.0
    arm.cmd_joints = joints.copy()
    arm.target_joints = joints.copy()
    arm.mode = "carry"
    mujoco.mj_forward(policy.model, policy.data)
    cargo = cargo_manager.cargo[box_index]
    policy.data.qpos[cargo.qpos_adr:cargo.qpos_adr + 3] = base_pos + quat_rotate(base_quat, local)
    policy.data.qpos[cargo.qpos_adr + 3:cargo.qpos_adr + 7] = base_quat
    mujoco.mj_forward(policy.model, policy.data)
    cargo_manager.attach(cargo, side)
    mujoco.mj_forward(policy.model, policy.data)
    return cargo


def place_stack_base(policy, cargo_manager, index, xyz):
    cargo = cargo_manager.cargo[index]
    policy.data.qpos[cargo.qpos_adr:cargo.qpos_adr + 3] = xyz
    policy.data.qpos[cargo.qpos_adr + 3:cargo.qpos_adr + 7] = [1., 0., 0., 0.]
    mujoco.mj_forward(policy.model, policy.data)


def render(model, data, base_xy, yaw):
    from sim.zone_patch_detector import _quat_rotate

    quat = np.array([math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)])
    fwd, _right, up = camera_basis(quat)
    origin = (np.array([base_xy[0], base_xy[1], VISION_NOMINAL_BASE_HEIGHT]) +
              _quat_rotate(quat, np.asarray(CAMERA_OFFSET, dtype=np.float64)))
    renderer = mujoco.Renderer(model, height=CAMERA_HEIGHT, width=CAMERA_WIDTH)
    renderer.update_scene(data)
    renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
    renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
    near = model.vis.map.znear * model.stat.extent
    far = model.vis.map.zfar * model.stat.extent
    for camera in renderer.scene.camera:
        camera.pos[:] = origin
        camera.forward[:] = fwd
        camera.up[:] = up
        camera.frustum_near = near
        camera.frustum_far = far
        camera.frustum_top = near * math.tan(CAMERA_FOV_Y / 2)
        camera.frustum_bottom = -camera.frustum_top
        camera.frustum_center = 0
        camera.frustum_width = 0
        camera.orthographic = 0
    renderer.disable_depth_rendering()
    rgb = renderer.render().copy()
    renderer.enable_depth_rendering()
    try:
        depth = renderer.render().copy()
    finally:
        renderer.disable_depth_rendering()
    renderer.close()
    depth[~np.isfinite(depth) | (depth <= 0) | (depth > 3.0)] = np.nan
    return rgb, depth


def target_body(category, side):
    zx, zy = HOME[category]
    base = (zx - ZONE_OBSERVE_STAND_OFFSET, zy - side * ARM_PLACE_SIDE_OFFSET)
    # 观察站位下，色块中心在机身系的期望位置；只用于误差展示。
    return np.array([ZONE_OBSERVE_STAND_OFFSET, side * ARM_PLACE_SIDE_OFFSET, -0.337])


def detect_one(model, data, base, yaw, category):
    rgb, depth = render(model, data, base, yaw)
    detections = detect_patches(rgb, depth, [base[0], base[1], yaw])
    wanted = next((d for d in detections if d.category == category), None)
    return rgb, detections, wanted


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true")
    parser.add_argument("--save-dir", type=Path, default=Path("/tmp/place_vision_check"))
    args = parser.parse_args()
    args.save_dir.mkdir(parents=True, exist_ok=True)
    categories = HOME_ORDER if args.all else ("food",)

    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    policy = SdogPolicy(model, data, POLICY)
    cargo = CargoManager(model, data)
    arms = ArmController(model, data)
    side = MISSION_ARM_SIDE

    failures = 0
    for category in categories:
        zx, zy = HOME[category]
        for label, stand_off, loaded, stack in (
            ("无载-观察位", ZONE_OBSERVE_STAND_OFFSET, False, False),
            ("持箱-观察位", ZONE_OBSERVE_STAND_OFFSET, True, False),
            ("持箱-终站位", ARM_PLACE_STAND_OFFSET, True, False),
            ("持箱-压箱", ZONE_OBSERVE_STAND_OFFSET, True, True),
        ):
            policy.reset((zx - stand_off, zy - side * ARM_PLACE_SIDE_OFFSET, VISION_NOMINAL_BASE_HEIGHT), 0.)
            cargo.reset()
            arms.reset(policy.data.qpos[policy.qpos_adr:policy.qpos_adr + 3].copy(),
                       policy.data.qpos[policy.qpos_adr + 3:policy.qpos_adr + 7].copy())
            if stack:
                place_stack_base(policy, cargo, 4, (zx, zy, CARGO_Z))
            if loaded:
                set_carry(policy, arms, cargo, side, 0)
            base = (zx - stand_off, zy - side * ARM_PLACE_SIDE_OFFSET)
            rgb, detections, wanted = detect_one(model, data, base, 0., category)
            stem = f"{category}_{label.replace('-', '_')}"
            np.save(args.save_dir / f"{stem}_depth.npy", render(model, data, base, 0.)[1])
            from PIL import Image
            Image.fromarray(rgb).save(args.save_dir / f"{stem}.png")
            annotate(rgb, detections, args.save_dir / f"{stem}_annotated.png")
            if wanted is None:
                expected_unavailable = label in ("持箱-终站位", "持箱-压箱")
                tag = "预期不可用" if expected_unavailable else "FAIL"
                print(f"{category:10s} {label:10s} 未识别到目标色块 [{tag}]")
                failures += int(not expected_unavailable)
                continue
            expected = np.array([zx, zy, 0.0])
            world_error = float(np.linalg.norm(np.asarray(wanted.world_xyz) - expected))
            body_error = float(np.linalg.norm(np.asarray(wanted.body_xyz)[:2] -
                                              target_body(category, side)[:2]))
            ok = world_error < .05 and not wanted.clipped
            expected_unavailable = label in ("持箱-终站位", "持箱-压箱")
            failures += int(not ok and not expected_unavailable)
            print(f"{category:10s} {label:10s} "
                  f"body=({wanted.body_xyz[0]:+.3f},{wanted.body_xyz[1]:+.3f}) "
                  f"world_err={world_error * 100:5.1f}cm "
                  f"body_err={body_error * 100:5.1f}cm "
                  f"cov={wanted.coverage:.2f} cl={wanted.clipped} "
                  f"{'OK' if ok else ('预期不可用' if expected_unavailable else 'FAIL')}")

    # 站位偏移闭环：无载，观察位，迭代用检测出的机身系偏差修正 base。
    print("\n=== 偏移闭环（food，无载，观察位） ===")
    category = "food"
    zx, zy = HOME[category]
    ideal = np.array([zx - ZONE_OBSERVE_STAND_OFFSET, zy - side * ARM_PLACE_SIDE_OFFSET])
    for start in ((ideal[0] - .07, ideal[1] + .05, .04), (ideal[0] + .08, ideal[1] - .06, -.05)):
        policy.reset((start[0], start[1], VISION_NOMINAL_BASE_HEIGHT), start[2])
        cargo.reset()
        arms.reset(policy.data.qpos[policy.qpos_adr:policy.qpos_adr + 3].copy(),
                   policy.data.qpos[policy.qpos_adr + 3:policy.qpos_adr + 7].copy())
        base = np.array(start[:2], dtype=np.float64)
        yaw = start[2]
        print(f"start base=({base[0]:.3f},{base[1]:.3f}) yaw={yaw:+.2f}")
        for it in range(4):
            _rgb, _dets, obs = detect_one(model, data, base, yaw, category)
            if obs is None:
                print(f"  iter {it}: 未识别，停止")
                break
            desired = target_body(category, side)[:2]
            e = np.asarray(obs.body_xyz)[:2] - desired
            world_err = float(np.linalg.norm(np.asarray(obs.world_xyz)[:2] - [zx, zy]))
            print(f"  iter {it}: body_err=({e[0]*100:+.1f},{e[1]*100:+.1f})cm "
                  f"world_err={world_err*100:.1f}cm")
            if np.linalg.norm(e) < .01:
                break
            R = np.array([[math.cos(yaw), -math.sin(yaw)],
                          [math.sin(yaw), math.cos(yaw)]])
            base += R @ e
            yaw = 0.
            policy.reset((base[0], base[1], VISION_NOMINAL_BASE_HEIGHT), 0.)
            cargo.reset()
            arms.reset(policy.data.qpos[policy.qpos_adr:policy.qpos_adr + 3].copy(),
                       policy.data.qpos[policy.qpos_adr + 3:policy.qpos_adr + 7].copy())

    # 持箱偏移：只测一帧，确认载箱不会把目标色块挡掉或让检测偏出可用范围。
    print("\n=== 持箱偏移单帧（food，观察位） ===")
    category = "food"
    zx, zy = HOME[category]
    ideal = np.array([zx - ZONE_OBSERVE_STAND_OFFSET, zy - side * ARM_PLACE_SIDE_OFFSET])
    for offset, yaw in (((-.08, .06), 0.), ((.08, -.06), 0.),
                        ((-.08, .06), .12), ((.08, -.06), -.12)):
        base = ideal + np.asarray(offset)
        policy.reset((base[0], base[1], VISION_NOMINAL_BASE_HEIGHT), yaw)
        cargo.reset()
        arms.reset(policy.data.qpos[policy.qpos_adr:policy.qpos_adr + 3].copy(),
                   policy.data.qpos[policy.qpos_adr + 3:policy.qpos_adr + 7].copy())
        set_carry(policy, arms, cargo, side, 0)
        _rgb, dets, obs = detect_one(model, data, base, yaw, category)
        if obs is None:
            print(f"offset=({offset[0]*100:+.0f},{offset[1]*100:+.0f})cm yaw={yaw:+.2f} "
                  f"未识别目标（总检测 {len(dets)}）")
        else:
            e = np.asarray(obs.body_xyz)[:2] - target_body(category, side)[:2]
            print(f"offset=({offset[0]*100:+.0f},{offset[1]*100:+.0f})cm yaw={yaw:+.2f} "
                  f"body_err=({e[0]*100:+.1f},{e[1]*100:+.1f})cm "
                  f"cov={obs.coverage:.2f} cl={obs.clipped} 总检测={len(dets)}")

    print(f"\n失败 {failures} 项；图像在 {args.save_dir}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
