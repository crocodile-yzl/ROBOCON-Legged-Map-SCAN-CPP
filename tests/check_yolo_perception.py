"""Exercise the actual obb7 ONNX model against rendered RGB-D and pixel interventions.

MUJOCO_GL=egl ./scripts/with_project_env.sh python tests/check_yolo_perception.py
This test intentionally reads simulator truth only to evaluate localization error.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import mujoco
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.config import SCENE, STORAGE, ARM_PICK_STAND_OFFSET, ARM_PICK_SIDE_OFFSET
from sim.perception import DepthBoxDetector, _camera_basis, _quat_rotate, CAMERA_OFFSET, camera_to_world, PerceptionWorld
from sim.yolo_detector import DEFAULT_MODEL


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    provenance = json.loads(DEFAULT_MODEL.with_suffix('.provenance.json').read_text())
    assert hashlib.sha256(DEFAULT_MODEL.read_bytes()).hexdigest() == provenance['onnx_sha256']
    detector = DepthBoxDetector(model, data)
    quat = np.array([1., 0., 0., 0.])
    frames = []
    times = []
    try:
        # The right front-flank workspace is a physical pick viewpoint.
        # The mirrored medicine view is a documented low-confidence case.
        for index, (x, y, category) in enumerate(STORAGE):
            base = np.array([x - ARM_PICK_STAND_OFFSET, y + ARM_PICK_SIDE_OFFSET, .34])
            started = time.perf_counter()
            detections = detector.scan(base, quat)
            times.append(time.perf_counter() - started)
            for d in detections:
                d.position = camera_to_world(d.position, [base[0],base[1],0.])
            matching = [d for d in detections if d.category == category]
            assert matching, f'box {index}: {category} was not recognized: {detections}'
            best = min(matching, key=lambda d: np.linalg.norm(d.position - [x, y, .101]))
            error = float(np.linalg.norm(best.position - [x, y, .101]))
            assert error < .06, f'box {index}: center error {error:.3f} m'
            assert sum(np.linalg.norm(d.position - best.position) < .14 for d in detections) == 1
            # No inference fallback: blanking the input must not yield categories.
            assert detector.yolo.predict(np.full_like(detector.last_rgb, 255)) == []
            panel = Image.fromarray(detector.last_rgb)
            draw = ImageDraw.Draw(panel)
            for box in detector.last_obbs:
                draw.line([tuple(p) for p in box.corners()] + [tuple(box.corners()[0])], fill='red', width=2)
                draw.text((box.cx, box.cy), f'{box.category} {box.confidence:.2f}', fill='red')
            frames.append(panel)
            print(f'[ok] box {index} {category}: confidence={best.confidence:.3f}, error={error:.3f}m')
        # Frozen sensor output is independent of whichever truth pose was
        # used to request image capture; only the explicit estimate transforms it.
        frozen_rgb,frozen_depth=detector.last_rgb.copy(),detector.last_depth.copy()
        render=detector._render
        detector._render=lambda *unused:(frozen_rgb.copy(),frozen_depth.copy())
        try:
            first=detector.scan(np.array([1.,2.,.34]),quat)
            second=detector.scan(np.array([100.,-100.,4.]),np.array([0.,0.,0.,1.]))
            assert len(first)==len(second)>0
            for a,b in zip(first,second):
                np.testing.assert_allclose(a.position,b.position)
        finally:
            detector._render=render
        print('[ok] frozen RGB-D -> unchanged camera detections despite changed capture truth pose')
        # Change actual label pixels while retaining geom/material/texture names.
        # A new renderer uploads the edited texture contents; geometry is unchanged.
        detector.close()
        food_tid = model.texture('box_label_food').id
        medicine_tid = model.texture('box_label_medicine').id
        def pixels(tid):
            begin = int(model.tex_adr[tid])
            size = int(model.tex_width[tid] * model.tex_height[tid] * model.tex_nchannel[tid])
            return model.tex_data[begin:begin + size]
        original = pixels(food_tid).copy()
        pixels(food_tid)[:] = pixels(medicine_tid)
        x, y, _ = STORAGE[0]
        swapped = detector.scan(np.array([x - ARM_PICK_STAND_OFFSET, y + ARM_PICK_SIDE_OFFSET, .34]), quat)
        # Physical scoring categories remain unchanged while geometric tracks
        # and mission destinations follow the newly observed medicine pixels.
        from sim.mission import MissionController
        manager=SimpleNamespace(cargo=[SimpleNamespace(index=i,initial=(sx,sy,.101),side=0,
                    category=category,deposited_zone=None) for i,(sx,sy,category) in enumerate(STORAGE)],
                    carried=[],carried_count=0)
        world=PerceptionWorld(None,None,manager,detector)
        world.ingest(swapped,[x-ARM_PICK_STAND_OFFSET,y+ARM_PICK_SIDE_OFFSET,0.],float(data.time))
        mission=MissionController(manager,None,None);mission.perception=world
        assert manager.cargo[0].category=='food'
        assert world.category(manager.cargo[0])=='medicine'
        assert mission._choose_category()[1]=='medicine'
        for d in swapped:
            d.position=camera_to_world(d.position,[x-ARM_PICK_STAND_OFFSET,y+ARM_PICK_SIDE_OFFSET,0.])
        assert any(d.category == 'medicine' and np.linalg.norm(d.position - [x, y, .101]) < .06
                   for d in swapped), f'swapped pixels did not change classification: {swapped}'
        assert not any(d.category == 'food' and np.linalg.norm(d.position - [x, y, .101]) < .14 for d in swapped)
        detector.close()
        pixels(food_tid)[:] = 255
        blanked = detector.scan(np.array([x - ARM_PICK_STAND_OFFSET, y + ARM_PICK_SIDE_OFFSET, .34]), quat)
        assert not any(np.linalg.norm(camera_to_world(d.position,[x-ARM_PICK_STAND_OFFSET,y+ARM_PICK_SIDE_OFFSET,0.]) - [x, y, .101]) < .14 for d in blanked), 'blank label produced a cargo detection'
        pixels(food_tid)[:] = original
        print('[ok] actual rendered food->medicine pixels changed category; blank label suppressed detection; metadata unchanged')
        # Axial depth must reproject to the known ground z=0, across the image.
        fwd, right, up = _camera_basis(quat)
        origin = np.array([0., 0., 1.]) + _quat_rotate(quat, CAMERA_OFFSET)
        rgb, depth = detector._render(origin, fwd, up)
        from sim.perception import camera_intrinsics
        fx, fy, cx, cy = camera_intrinsics()
        for v, u in ((340, 320), (320, 230), (320, 410)):
            d = depth[v, u]
            world = origin + d * (fwd + (u - cx) / fx * right + (cy - v) / fy * up)
            assert abs(world[2]) < .01, f'axial depth projection mismatch: {world}'
        print(f'[ok] aligned axial depth projection; mean rendered+inference scan {np.mean(times):.3f}s')
        if args.output_dir:
            args.output_dir.mkdir(parents=True, exist_ok=True)
            contact = Image.new('RGB', (1280, 720))
            for i, frame in enumerate(frames[:4]):
                contact.paste(frame, ((i % 2) * 640, (i // 2) * 360))
            contact.save(args.output_dir / 'yolo-four-classes.png')
    finally:
        detector.close()


if __name__ == '__main__':
    main()
