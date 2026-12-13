"""Check cargo labels with the native MuJoCo renderer.

Run with MUJOCO_GL=egl ./scripts/with_project_env.sh python tests/check_box_labels.py.
The renderer needs a working OpenGL backend; no viewer window is opened.
"""
from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sim.config import SCENE, STORAGE  # noqa: E402


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # Even lighting makes the label's white paper independent of field lights.
    model.vis.headlight.ambient[:] = 1.0
    model.vis.headlight.diffuse[:] = 0.0
    model.vis.headlight.specular[:] = 0.0
    camera = mujoco.MjvCamera()
    camera.distance = 0.40
    camera.elevation = -90
    camera.azimuth = 90
    with mujoco.Renderer(model, height=256, width=256) as renderer:
        for index, (x, y, category) in enumerate(STORAGE):
            source = SCENE.parent / "labels" / f"{category}.png"
            assert source.is_file(), f"original icon label missing: {source}"
            expected = np.asarray(Image.open(source).convert("RGB"))
            gid = model.geom(f"block_{index}_geom").id
            matid = int(model.geom_matid[gid])
            assert matid >= 0, f"box {index}: label material missing"
            tid = int(model.mat_texid[matid, mujoco.mjtTextureRole.mjTEXROLE_RGB])
            assert tid >= 0, f"box {index}: RGB label texture missing"
            shape = (int(model.tex_height[tid]), int(model.tex_width[tid]),
                     int(model.tex_nchannel[tid]))
            start = int(model.tex_adr[tid])
            actual = model.tex_data[start:start + int(np.prod(shape))].reshape(shape)
            assert np.array_equal(actual, expected), (
                f"box {index}: loaded texture differs from original {source.name}"
            )
            camera.lookat[:] = [x, y, 0.10]
            renderer.update_scene(data, camera=camera)
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            rgb = renderer.render()
            white = np.all(rgb > 220, axis=2)
            assert white.sum() > 2000, (
                f"box {index} ({category}): white label border missing/tinted "
                f"({white.sum()} white pixels)"
            )
            print(f"[ok] box {index}: {category}, original PNG and white label")
    print("[check] 8/8 cargo label assets rendered; model inference: tests/check_yolo_perception.py")


if __name__ == "__main__":
    main()
