"""Run one of the authors' dual-arm DMP scripts headless and save its trajectories.

Usage: python3 docker/run_variant.py <script.py> <output.npz>

The upstream scripts were written for interactive use (pdb breakpoints,
PyBullet GUI, plt.show, real-time sleeps, a GIF written next to the repo).
This wrapper neutralises those calls without editing the scripts, runs the
script as __main__ with runpy, and stores the reference and executed
end-effector trajectories for evaluation.
"""
import os
import pdb
import runpy
import sys
import tempfile
import time

import imageio
import matplotlib
import numpy as np
import pybullet as pb

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402  (backend must be chosen first)


def _no_op(*_args, **_kwargs):
    return None


def main():
    script = os.path.abspath(sys.argv[1])
    out_file = os.path.abspath(sys.argv[2])
    repo_root = os.path.dirname(os.path.dirname(script))

    scratch = tempfile.mkdtemp(prefix="oncol_dmp_")
    real_get_writer = imageio.get_writer
    real_connect = pb.connect

    # Interactive calls -> no-ops; GUI -> DIRECT; GIF -> scratch directory.
    pdb.set_trace = _no_op
    time.sleep = _no_op
    plt.show = _no_op
    plt.ion = _no_op
    pb.connect = lambda *_a, **_k: real_connect(pb.DIRECT)
    imageio.get_writer = lambda name, *a, **k: real_get_writer(
        os.path.join(scratch, os.path.basename(name)), *a, **k)

    # Paths inside the scripts are relative to the repository root
    # (Robot_Sim/urdf/...), and `dmp`, `GlobalPose`, ... live in DMP/.
    os.chdir(repo_root)
    sys.path.insert(0, os.path.dirname(script))

    start = time.perf_counter()
    g = runpy.run_path(script, run_name="__main__")
    wall = time.perf_counter() - start

    # Unperturbed DMP rollouts (normalised space) mapped back to the world frame:
    # the timed reference each arm would follow without any obstacle.
    inv = g["tra_map_inverse"]
    rollout1 = inv(g["gamma_"], g["alpha1"], g["T1"], g["R1"])
    rollout2 = inv(g["gamma2_"], g["alpha2"], g["T2"], g["R2"])

    np.savez(
        out_file,
        rollout1=rollout1, rollout2=rollout2,
        gamma=g["gamma"], gamma2=g["gamma2"],
        gamma_tra=g["gamma_tra"], gamma2_tra=g["gamma2_tra"],
        desired=np.array([np.column_stack([g["desired_x"][k], g["desired_y"][k],
                                           g["desired_z"][k]])
                          for k in range(2)], dtype=object),
        measured=np.array([np.column_stack([g["measured_x"][k], g["measured_y"][k],
                                            g["measured_z"][k]])
                           for k in range(2)], dtype=object),
        wall_time=wall,
    )
    pb.disconnect()


if __name__ == "__main__":
    main()
