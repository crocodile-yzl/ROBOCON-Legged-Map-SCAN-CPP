"""Acceptance check for the SCAN-Planner navigation stack.

Builds the field map exactly like the simulator does, plans a set of
representative routes (storage area, obstacle course, bar gate, return to the
start zone) and re-validates every planned pose with the continuous
twin-cylinder footprint.  A route passes when

* A* returns a plan,
* every sampled pose along the smoothed path is collision free at the
  continuous heading (not only at the 8 yaw bins used by the search),
* the path stays inside the arena bounds.
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sim.config import SCENE, START_LOGISTICS, STORAGE, OBSTACLE_ROUTE, HOME  # noqa: E402
from sim.scan_planner import ScanPlanner  # noqa: E402


def footprint_clear(planner: ScanPlanner, plan) -> tuple[bool, str]:
    points = plan.points
    for a, b in zip(points, points[1:]):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0]) if dist > 1e-6 else 0.0
        n = max(2, int(math.ceil(dist / 0.10)))
        for k in range(n + 1):
            t = k / n
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            if not planner.free_pose(x, y, yaw):
                return False, f"poses collide at ({x:.2f}, {y:.2f}) yaw={math.degrees(yaw):.0f}"
    return True, ""


def main() -> int:
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    t0 = time.perf_counter()
    planner = ScanPlanner(model, data)
    print(f"[check] voxel map {planner.map.nx}×{planner.map.ny}×{planner.map.nz} "
          f"@ {planner.map.res:.2f} m, blocked cells {int(planner.map.blocked_body.sum())}, "
          f"build {1000 * (time.perf_counter() - t0):.0f} ms")

    cases = [
        ("起点 → 仓储 0 号位", START_LOGISTICS[:2], (8.88, -1.22)),
        ("仓储 箱间横移", (8.88, -1.22), (8.88, 0.78)),
        ("仓储 → 归位区", (8.88, 0.78), (12.41, -0.73)),
        ("越障 起点 → 高墙", START_LOGISTICS[:2], (0.0, 1.1)),
        ("越障 高墙 → 单木桥", (1.2, 1.1), (-2.0, 1.2)),
        ("越障 砖木坑 → 沟壑", (-4.4, 1.2), (-4.4, -1.2)),
        ("越障 终点 → 横杆门", (6.0, -0.4), (11.2, 0.0)),
        ("横杆门穿越", (11.2, 0.0), (12.0, 0.0)),
        ("归位区 → 起点", (12.41, -0.73), START_LOGISTICS[:2]),
    ]
    failures = 0
    for name, start, goal in cases:
        t = time.perf_counter()
        plan = planner.plan((start[0], start[1], 0.0), goal, clear_start=True, clear_goal=True)
        ms = 1000 * (time.perf_counter() - t)
        if not plan.ok:
            failures += 1
            print(f"[fail] {name:18s} no path — {getattr(planner, 'last_failure', '')}")
            continue
        clear, why = footprint_clear(planner, plan)
        inside = all(planner.map.x0 <= p[0] <= planner.map.x1 and
                     planner.map.y0 <= p[1] <= planner.map.y1 for p in plan.points)
        state = "ok  " if (clear and inside) else "fail"
        if not (clear and inside):
            failures += 1
        print(f"[{state}] {name:18s} {plan.length:5.2f} m  {len(plan.points):3d} pts  "
              f"A* {planner.stats['last_expanded']:5d} nodes  {ms:5.0f} ms  "
              f"{'footprint clear' if clear else why}")
    print(f"[check] {len(cases) - failures}/{len(cases)} routes accepted")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
