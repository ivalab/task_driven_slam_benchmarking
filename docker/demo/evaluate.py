#!/usr/bin/env python3
"""Evaluate one closed-loop navigation run with the repository's own cl_sim evaluation code.

Usage: evaluate.py <data_dir> <env_name> <slam_method> <loops> [min_completeness]

<data_dir>/localization/<env_name>/<slam_method>/<path>/trial0 must hold the files written by
waypoints_navigator.py (planned_waypoints.txt, visited_waypoints.txt, act_poses.txt,
est_slam_poses.txt, ...). The paper's "map-based" protocol is used: one trial with several
loops over the same waypoint sequence; loop k is treated as round k (cl_sim "localization"
mode), and per-waypoint accuracy / precision are computed across the rounds by
cl_sim.utils.datatypes.RobotNavigationData.
"""

import logging
import sys
from pathlib import Path

import numpy as np

EVAL_ROOT = Path(__file__).resolve().parent
for candidate in (
    EVAL_ROOT.parent.parent / "scripts" / "evaluation" / "closedloop_nav_slam",
    Path("/ws/src/closedloop_nav_slam/scripts/evaluation/closedloop_nav_slam"),
):
    if (candidate / "cl_sim").is_dir():
        sys.path.insert(0, str(candidate))
        break

from cl_sim.evaluation import Evaluation  # noqa: E402  pylint: disable=wrong-import-position


def main():
    if len(sys.argv) < 5:
        print(__doc__)
        return 2
    data_dir, env_name, method, loops = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
    min_completeness = float(sys.argv[5]) if len(sys.argv) > 5 else 0.8
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    params = {
        "data_dir": data_dir,
        "envs": [env_name],
        "methods": [method],
        "mode": "localization",
        "rounds": 1,
        "loops": loops,
    }
    eval_data = Evaluation(params).run()
    nav = eval_data[env_name][method]

    ok = True
    for exp in nav.data:
        print(f"\n[eval] env={env_name} method={method} path={exp['path_name']} "
              f"waypoints={exp['waypoints'].shape[0]} rounds(loops)={len(exp['rounds'])}")
        for rnd in exp["rounds"]:
            err = rnd["nav_err"]
            if err is None:
                print(f"[eval]   round {rnd['round']}: no data")
                continue
            print(f"[eval]   round {rnd['round']}: reached {rnd['nav_data'].act_wpts.shape[0]}"
                  f"/{exp['waypoints'].shape[0]} waypoints, SLAM APE rmse {err.est_rmse:.3f} m, "
                  f"traj {rnd['nav_data'].traj_length:.1f} m")
        print("[eval]   wpt  visits  accuracy_xy[cm]  accuracy_theta[deg]  precision_xy[cm]  precision_theta[deg]")
        for st in exp["wpts_stats"]:
            print(f"[eval]   {st.index:3d}  {st.visits:6d}  {st.accuracy.pos * 100:15.1f}  "
                  f"{np.degrees(st.accuracy.theta):19.1f}  {st.precision.pos * 100:16.1f}  "
                  f"{np.degrees(st.precision.theta):20.1f}")
        completeness = float(np.mean(exp["completeness"]))
        acc = np.nanmean(exp["accuracy"], axis=0)
        prec = np.nanmean(exp["precision"], axis=0)
        print(f"[eval] SUMMARY completeness {completeness:.2f}  mean accuracy {acc[0] * 100:.1f} cm / "
              f"{np.degrees(acc[1]):.1f} deg  mean precision {prec[0] * 100:.1f} cm / {np.degrees(prec[1]):.1f} deg")
        if completeness < min_completeness or not np.all(np.isfinite(prec)):
            ok = False
    if not nav.data:
        ok = False
    print(f"[eval] {'PASS' if ok else 'FAIL'} (min completeness {min_completeness})")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
