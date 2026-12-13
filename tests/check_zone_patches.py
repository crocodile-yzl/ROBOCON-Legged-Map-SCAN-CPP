"""渲染一帧归位区视角，跑色块检测并报告中心误差。

    MUJOCO_GL=egl ./scripts/with_project_env.sh \
        python tests/check_zone_patches.py --all

只用于离线验证：本脚本读 HOME 真值仅用来算误差，检测器本身只吃 RGB-D。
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

from sim.config import (CAMERA_FOV_Y, CAMERA_HEIGHT, CAMERA_OFFSET, CAMERA_WIDTH,
                       HOME, HOME_ORDER, SCENE, VISION_NOMINAL_BASE_HEIGHT,
                       ZONE_OBSERVE_STAND_OFFSET)
from sim.zone_patch_detector import (PATCH_SPECS, annotate, camera_basis,
                                     camera_to_world, detect_patches)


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--category", choices=HOME_ORDER,
                        help="只测一个归位区；默认配合 --all")
    parser.add_argument("--all", action="store_true", help="四个归位区都跑")
    parser.add_argument("--stand-off", type=float, default=ZONE_OBSERVE_STAND_OFFSET)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--save-dir", type=Path, default=Path("/tmp/zone_patch_check"))
    args = parser.parse_args()

    targets = list(HOME_ORDER) if args.all or not args.category else [args.category]
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    args.save_dir.mkdir(parents=True, exist_ok=True)

    failures = 0
    for category in targets:
        zx, zy = HOME[category]
        base = (zx - args.stand_off, zy)
        rgb, depth = render(model, data, base, args.yaw)
        detections = detect_patches(rgb, depth, [base[0], base[1], args.yaw])
        stem = f"{category}_rgb"
        np.save(args.save_dir / f"{stem}_depth.npy", depth)
        from PIL import Image
        Image.fromarray(rgb).save(args.save_dir / f"{stem}.png")
        annotate(rgb, detections, args.save_dir / f"{category}_annotated.png")

        print(f"\n=== {category} (base {base[0]:.3f},{base[1]:.3f}) ===")
        for det in detections:
            print(f"  {det.color:5s}->{det.category:10s} "
                  f"body=({det.body_xyz[0]:+.3f},{det.body_xyz[1]:+.3f},{det.body_xyz[2]:+.3f}) "
                  f"px=({det.pixel[0]},{det.pixel[1]}) area={det.area_px} "
                  f"cov={det.coverage:.2f} conf={det.confidence:.2f}")
        wanted = next((d for d in detections if d.category == category), None)
        if wanted is None:
            print(f"  [FAIL] 未识别到 {category} 色块")
            failures += 1
            continue
        expected = np.array([zx, zy, 0.0])
        error = float(np.linalg.norm(np.asarray(wanted.world_xyz) - expected))
        print(f"  [{'ok' if error < .05 else 'FAIL'}] 中心误差 {error * 100:.1f} cm, "
              f"覆盖 {wanted.coverage:.2f}")
        failures += int(error >= .05)

    print(f"\n{failures} 个归位区未通过；图像保存在 {args.save_dir}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
