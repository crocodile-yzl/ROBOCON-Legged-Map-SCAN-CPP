"""从 RGB-D 帧里识别归位区的四块地面色块，并输出色块中心坐标。

四个归位区色块（`sim/assets/scene.xml` 里的 `extra_home_*`）都是 0.30 m ×
0.30 m 的平面方块，颜色与类别一一对应：

    green -> food        gray  -> tool
    blue  -> instrument  red   -> medicine

检测只用像素颜色和同一帧的深度，不读 geom 名、body id 或 `data.xpos`。
流程是：颜色分割 -> 连通域 -> 地面平面拟合 -> 像素质心射线与平面求交，
得到色块中心的光学坐标，再按固定外参换到机身系（+x 前、+y 左、+z 上）。
给了 `estimated_pose` 才额外输出世界坐标，且只用传入的估计位姿，不读真值。

典型用法（离线图片）::

    python -m sim.zone_patch_detector --image rgb.png --depth depth.npy \
        --pose 12.1 -1.35 0.0 --annotate /tmp/patches.png

仿真内渲染一帧并检测::

    MUJOCO_GL=egl ./scripts/with_project_env.sh \
        python tests/check_zone_patches.py --category food
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass

import numpy as np
from scipy import ndimage

from .config import (CAMERA_FOV_Y, CAMERA_HEIGHT, CAMERA_OFFSET, CAMERA_PITCH,
                     CAMERA_WIDTH, CATEGORY_ZH, VISION_NOMINAL_BASE_HEIGHT)

# 色块边长（m）。与 scene.xml 中 extra_home_* 的 size=0.15（半边长）一致。
PATCH_SIZE = 0.30

# 颜色 -> 类别。顺序与 HOME 的 y 向排列一致（南 -> 北）。
PATCH_SPECS = {
    "green": {"category": "food", "rgb": (0.00, 1.00, 0.00)},
    "gray": {"category": "tool", "rgb": (0.50, 0.50, 0.50)},
    "blue": {"category": "instrument", "rgb": (0.00, 0.00, 1.00)},
    "red": {"category": "medicine", "rgb": (1.00, 0.00, 0.00)},
}


@dataclass
class PatchDetection:
    """一块色块的观测结果；坐标单位为米。"""

    category: str
    color: str
    pixel: tuple[int, int]              # 色块中心像素 (u, v)
    bbox: tuple[int, int, int, int]     # x0, y0, x1, y1
    camera_xyz: np.ndarray              # 光学系：x 右, y 下, z 前
    body_xyz: np.ndarray                # 机身系：x 前, y 左, z 上
    world_xyz: np.ndarray | None       # 世界系，仅在给定估计位姿时
    area_px: int
    coverage: float                     # 可见面积 / 理论投影面积
    tilt_deg: float                     # 拟合平面法向与竖直方向夹角
    extent_m: tuple[float, float]       # 平面上两个方向的可见边长
    clipped: bool                       # 连通域是否贴到图像边界（可能被截断）
    confidence: float
    source: str = "rgbd"

    def as_dict(self) -> dict:
        out = asdict(self)
        for key in ("camera_xyz", "body_xyz", "world_xyz"):
            value = out[key]
            out[key] = None if value is None else [round(float(v), 4) for v in value]
        out["pixel"] = [int(v) for v in self.pixel]
        out["bbox"] = [int(v) for v in self.bbox]
        out["extent_m"] = [round(float(v), 3) for v in self.extent_m]
        out["category_zh"] = CATEGORY_ZH.get(self.category, self.category)
        return out


def camera_intrinsics(width: int = CAMERA_WIDTH, height: int = CAMERA_HEIGHT):
    """与 sim.perception 相同的针孔内参；不引入感知模块以免拉起 ONNX。"""
    focal = height / (2.0 * math.tan(CAMERA_FOV_Y / 2.0))
    return focal, focal, (width - 1) / 2.0, (height - 1) / 2.0


def _quat_rotate(q, v):
    qw, qx, qy, qz = q
    xyz = np.array([qx, qy, qz], dtype=np.float64)
    v = np.asarray(v, dtype=np.float64)
    return v + 2.0 * qw * np.cross(xyz, v) + 2.0 * np.cross(xyz, np.cross(xyz, v))


def camera_basis(base_quat=None):
    """返回机体坐标系下的 (前, 右, 上) 单位向量。"""
    q = np.array([1.0, 0.0, 0.0, 0.0]) if base_quat is None else np.asarray(base_quat, float)
    fwd_local = np.array([math.cos(CAMERA_PITCH), 0.0, -math.sin(CAMERA_PITCH)])
    right_local = np.array([0.0, -1.0, 0.0])
    up_local = np.cross(right_local, fwd_local)
    return tuple(_quat_rotate(q, v) for v in (fwd_local, right_local, up_local))


def camera_matrix(base_quat=None):
    """光学系 -> 机身系的 3×3 旋转矩阵（列是各光学轴在机体里的方向）。"""
    fwd, right, up = camera_basis(base_quat)
    return np.column_stack((right, -up, fwd))


def camera_to_body(point, base_quat=None):
    """光学坐标 -> 机身坐标（固定安装外参，不含底盘位姿）。"""
    return np.asarray(point, float) @ camera_matrix(base_quat).T + np.asarray(CAMERA_OFFSET)


def camera_to_world(point, estimated_pose):
    """光学坐标 -> 世界坐标。只接受外部传入的估计位姿，绝不读真值。"""
    x, y, yaw = np.asarray(estimated_pose, float)
    q = np.array([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)])
    fwd, right, up = camera_basis(q)
    origin = (np.array([x, y, VISION_NOMINAL_BASE_HEIGHT]) +
              _quat_rotate(q, np.asarray(CAMERA_OFFSET, dtype=np.float64)))
    rotation = np.column_stack((right, -up, fwd))
    return np.asarray(point, float) @ rotation.T + origin


def optical_cloud(depth, width: int | None = None, height: int | None = None):
    """轴向深度图 -> 光学系点云（x 右, y 下, z 前）。"""
    depth = np.asarray(depth, dtype=np.float64)
    h, w = depth.shape
    fx, fy, cx, cy = camera_intrinsics(w if width is None else width,
                                       h if height is None else height)
    v, u = np.mgrid[:h, :w]
    return np.stack(((u - cx) / fx * depth, (v - cy) / fy * depth, depth), axis=-1)


def classify_pixels(rgb):
    """按颜色通道次序和色度分割像素，返回 {颜色: 布尔掩码}。

    用通道比值而不是绝对 RGB，平光下亮度变化不影响判别；灰色用低色度判定。
    """
    f = np.asarray(rgb, dtype=np.float32) / 255.0
    if f.ndim != 3 or f.shape[2] < 3:
        raise ValueError("rgb must be H×W×3")
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    mx = f[..., :3].max(axis=-1)
    mn = f[..., :3].min(axis=-1)
    diff = mx - mn
    eps = 1e-6
    # 色相按 0..360 计算；地面是黄褐色（约 39°），不会落进红色区间。
    hue = np.zeros_like(mx)
    rmax = (mx == r) & (diff > eps)
    gmax = (mx == g) & (diff > eps) & ~rmax
    bmax = (mx == b) & (diff > eps) & ~rmax & ~gmax
    hue[rmax] = (60.0 * ((g[rmax] - b[rmax]) / diff[rmax])) % 360.0
    hue[gmax] = 60.0 * ((b[gmax] - r[gmax]) / diff[gmax] + 2.0)
    hue[bmax] = 60.0 * ((r[bmax] - g[bmax]) / diff[bmax] + 4.0)
    sat = diff / np.maximum(mx, eps)
    value = mx
    colorful = (sat > 0.55) & (value > 0.10)
    red = colorful & ((hue < 12.0) | (hue > 348.0))
    green = colorful & (hue > 100.0) & (hue < 140.0)
    blue = colorful & (hue > 210.0) & (hue < 250.0)
    # 灰色：几乎无彩度，且不是纯黑/纯白；地面彩度高，不会命中。
    gray = (sat < 0.10) & (value > 0.12) & (value < 0.85)
    return {"red": red, "green": green, "blue": blue, "gray": gray}


def _fit_plane(points: np.ndarray, iterations: int = 3):
    """SVD 平面拟合 + 残差裁剪；返回 (法向, 平面上一点, rms)。"""
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) < 12:
        return None
    if len(pts) > 4000:
        pts = pts[:: int(math.ceil(len(pts) / 4000.0))]
    center = np.median(pts, axis=0)
    for _ in range(iterations):
        _, singular, vh = np.linalg.svd(pts - center, full_matrices=False)
        if singular[1] < 1e-6:
            return None
        normal = vh[-1]
        residual = np.abs((pts - center) @ normal)
        keep = residual < max(0.003, float(np.median(residual)) * 2.5)
        if keep.sum() < 12:
            return None
        if keep.all():
            break
        pts = pts[keep]
        center = np.median(pts, axis=0)
    rms = float(np.sqrt(np.mean(((pts - center) @ normal) ** 2)))
    return normal, center, rms


def _plane_center(points: np.ndarray, normal: np.ndarray, view_dir=None):
    """平面上可见区域的包围盒中心（对透视投影的面积偏置不敏感）。

    像素质心在斜视地面上会向近端偏（远端像素少），直接用质心射线求交会
    系统性偏 3~5 cm。改在拟合平面内取两个正交方向，用 2/98 分位数的
    包围盒中点作为色块中心；被箱子遮住中间时，环形可见区域的包围盒
    中心仍接近真实中心。
    """
    pts = np.asarray(points, dtype=np.float64)
    n = np.asarray(normal, dtype=np.float64)
    n /= max(float(np.linalg.norm(n)), 1e-9)
    ref = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e1 = np.cross(n, ref)
    e1 /= max(float(np.linalg.norm(e1)), 1e-9)
    e2 = np.cross(n, e1)
    center = np.median(pts, axis=0)
    uv = np.column_stack(((pts - center) @ e1, (pts - center) @ e2))
    lo, hi = np.percentile(uv, [2.0, 98.0], axis=0)
    mid = 0.5 * (lo + hi)
    extent = hi - lo

    if view_dir is not None:
        # 箱子压在色块上时，远端边缘被挡住，包围盒中心会向相机偏。
        # 只要近端边缘还在、横向完整，就用"近边 + 半个边长"反推中心。
        view = np.asarray(view_dir, dtype=np.float64)
        view = view - n * float(np.dot(view, n))
        if np.linalg.norm(view) > 1e-6:
            e_long = view / np.linalg.norm(view)
            e_lat = np.cross(n, e_long)
            along = (pts - center) @ e_long
            lat = (pts - center) @ e_lat
            lo_long, hi_long = np.percentile(along, [2.0, 98.0])
            lo_lat, hi_lat = np.percentile(lat, [2.0, 98.0])
            if (hi_long - lo_long) < 0.85 * PATCH_SIZE and (hi_lat - lo_lat) > 0.80 * PATCH_SIZE:
                offset = (lo_long + PATCH_SIZE * 0.5) * e_long + 0.5 * (lo_lat + hi_lat) * e_lat
                return center + offset, extent

    return center + mid[0] * e1 + mid[1] * e2, extent


def _component_candidate(mask, depth, cloud, color, body_rotation, ground_z):
    """把一个连通域变成 PatchDetection；不合格返回 None。"""
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    area = int(len(xs))
    x0, x1 = int(xs.min()), int(xs.max()) + 1
    y0, y1 = int(ys.min()), int(ys.max()) + 1
    bw, bh = x1 - x0, y1 - y0
    if bw < 6 or bh < 4:
        return None
    fill = area / float(bw * bh)
    if fill < 0.35:
        return None
    aspect = min(bw, bh) / float(max(bw, bh))
    if aspect < 0.18:
        return None

    pts = cloud[ys, xs]
    pts = pts[np.isfinite(pts).all(axis=1) & (pts[:, 2] > 0.05)]
    if len(pts) < 40:
        return None
    plane = _fit_plane(pts)
    if plane is None:
        return None
    normal, plane_point, rms = plane
    if rms > 0.02:
        return None

    body = pts @ body_rotation.T + np.asarray(CAMERA_OFFSET)
    # 必须是近地面的水平面：排除墙面、箱顶、机身/机械臂上的同色块。
    if not (ground_z[0] <= float(np.median(body[:, 2])) <= ground_z[1]):
        return None
    body_normal = body_rotation @ normal  # 只用于夹角，符号无关
    tilt = math.degrees(math.acos(min(1.0, abs(float(body_normal[2]) /
                                                 max(np.linalg.norm(body_normal), 1e-9)))))
    if tilt > 25.0:
        return None

    delta = np.median(body, axis=0) - np.asarray(CAMERA_OFFSET)
    view_dir = body_rotation.T @ np.array([delta[0], delta[1], 0.0])
    center, extent = _plane_center(pts, normal, view_dir)
    u = float(xs.mean())
    v = float(ys.mean())

    # 理论投影面积（正对视作方形，只用于拒绝噪点和误检，不参与定位）。
    z = float(np.median(pts[:, 2]))
    fx, fy, _, _ = camera_intrinsics(depth.shape[1], depth.shape[0])
    expected = (fx * PATCH_SIZE / max(z, 1e-3)) * (fy * PATCH_SIZE / max(z, 1e-3))
    coverage = min(1.0, area / max(expected, 1.0))
    if coverage < 0.06 or area > 8.0 * expected:
        return None

    clipped = x0 <= 1 or y0 <= 1 or x1 >= depth.shape[1] - 1 or y1 >= depth.shape[0] - 1
    return dict(color=color, pixel=(int(round(u)), int(round(v))), bbox=(x0, y0, x1, y1),
                camera_xyz=center, area_px=area, coverage=coverage, tilt_deg=tilt,
                extent_m=(float(extent[0]), float(extent[1]),), clipped=bool(clipped),
                confidence=min(1.0, coverage) * min(1.0, fill / 0.75))


def detect_patches(rgb, depth, estimated_pose=None, min_area_px: int = 120,
                   ground_z: tuple[float, float] = (-0.55, -0.12),
                   best_per_color: bool = True):
    """识别归位区色块。

    Args:
        rgb: uint8 H×W×3 图像。
        depth: float H×W 轴向深度（米），无效值为 NaN。
        estimated_pose: 可选 [x, y, yaw] 估计位姿；给了才输出 world_xyz。
        min_area_px: 连通域最小面积。
        ground_z: 机身系下允许的色块高度范围（地面约 -0.34 m）。
        best_per_color: 每种颜色只返回置信度最高的一个连通域。

    Returns:
        list[PatchDetection]，按类别顺序排列。
    """
    rgb = np.asarray(rgb)
    depth = np.asarray(depth, dtype=np.float64)
    if rgb.shape[:2] != depth.shape:
        raise ValueError(f"rgb {rgb.shape[:2]} 与 depth {depth.shape} 尺寸不一致")
    masks = classify_pixels(rgb)
    cloud = optical_cloud(depth)
    rotation = camera_matrix()

    results = []
    for color in ("green", "gray", "blue", "red"):
        mask = masks[color]
        mask = ndimage.binary_closing(mask, structure=np.ones((5, 5)))
        mask = ndimage.binary_opening(mask, structure=np.ones((3, 3)))
        labels, count = ndimage.label(mask)
        candidates = []
        for index in range(1, int(count) + 1):
            component = labels == index
            if int(component.sum()) < min_area_px:
                continue
            candidate = _component_candidate(component, depth, cloud, color,
                                             rotation, ground_z)
            if candidate is not None:
                candidates.append(candidate)
        if not candidates:
            continue
        if best_per_color:
            candidates = [max(candidates, key=lambda c: (c["confidence"], c["area_px"]))]
        for c in candidates:
            body = c["camera_xyz"] @ rotation.T + np.asarray(CAMERA_OFFSET)
            world = None
            if estimated_pose is not None:
                world = camera_to_world(c["camera_xyz"], estimated_pose)
            results.append(PatchDetection(
                category=PATCH_SPECS[color]["category"], color=color,
                pixel=c["pixel"], bbox=c["bbox"], camera_xyz=c["camera_xyz"],
                body_xyz=body, world_xyz=world, area_px=c["area_px"],
                coverage=round(float(c["coverage"]), 3),
                tilt_deg=round(float(c["tilt_deg"]), 2),
                extent_m=c["extent_m"], clipped=c["clipped"],
                confidence=round(float(c["confidence"]), 3)))

    order = {spec["category"]: i for i, spec in enumerate(PATCH_SPECS.values())}
    return sorted(results, key=lambda d: order.get(d.category, 99))


def annotate(rgb, detections, path, scale: float = 1.0):
    """在图像上画出色块框和中心点，便于调参。"""
    from PIL import Image, ImageDraw, ImageFont

    image = Image.fromarray(np.asarray(rgb, dtype=np.uint8)).convert("RGB")
    if scale != 1.0:
        image = image.resize((int(image.width * scale), int(image.height * scale)),
                             Image.BILINEAR)
    draw = ImageDraw.Draw(image)
    try:
        font = ImageFont.load_default(size=max(10, int(12 * scale)))
    except TypeError:
        font = ImageFont.load_default()
    colors = {"green": (0, 230, 90), "gray": (210, 210, 210),
              "blue": (80, 140, 255), "red": (255, 80, 80)}
    for det in detections:
        x0, y0, x1, y1 = [int(v * scale) for v in det.bbox]
        u, v = det.pixel
        u, v = int(u * scale), int(v * scale)
        color = colors[det.color]
        draw.rectangle((x0, y0, x1, y1), outline=color, width=2)
        draw.line((u - 9, v, u + 9, v), fill=color, width=2)
        draw.line((u, v - 9, u, v + 9), fill=color, width=2)
        draw.text((x0, max(0, y0 - 14 * scale)),
                  f"{det.color}/{det.category} ({det.body_xyz[0]:.3f},{det.body_xyz[1]:.3f})",
                  fill=color, font=font)
    image.save(path)


def _main():
    parser = argparse.ArgumentParser(description="识别归位区色块并输出中心坐标")
    parser.add_argument("--image", required=True, help="RGB 图片（png/jpg）")
    parser.add_argument("--depth", required=True, help="深度 .npy（轴向，米）")
    parser.add_argument("--pose", nargs=3, type=float, metavar=("X", "Y", "YAW"),
                        help="估计位姿；给出才输出世界坐标")
    parser.add_argument("--annotate", help="输出标注图路径")
    parser.add_argument("--json", action="store_true", help="只打印 JSON")
    args = parser.parse_args()

    from PIL import Image
    rgb = np.asarray(Image.open(args.image).convert("RGB"))
    depth = np.load(args.depth)
    detections = detect_patches(rgb, depth, args.pose)
    if args.annotate:
        annotate(rgb, detections, args.annotate)

    payload = [d.as_dict() for d in detections]
    if args.json:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    else:
        for d in detections:
            print(f"[{d.color:5s} -> {d.category:10s}] "
                  f"body=({d.body_xyz[0]:+.3f}, {d.body_xyz[1]:+.3f}, {d.body_xyz[2]:+.3f}) m  "
                  f"pixel=({d.pixel[0]}, {d.pixel[1]})  area={d.area_px}px  "
                  f"extent=({d.extent_m[0]:.2f},{d.extent_m[1]:.2f})m  "
                  f"{'CLIPPED ' if d.clipped else ''}conf={d.confidence:.2f}")
        if not payload:
            print("未识别到色块（检查曝光、遮挡或 ground_z 范围）")


if __name__ == "__main__":
    _main()
