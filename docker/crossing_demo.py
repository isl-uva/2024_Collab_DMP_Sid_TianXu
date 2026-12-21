"""Cross-trajectory experiment of ONCol-DMP (paper Sec. IV-A, Table I), headless.

Runs the authors' two crossing-arm scripts in PyBullet DIRECT mode:
  * DMP baseline : DMP/DualArm_DMP_PyB_v7_semi_dynamic.py  (both arms plain DMP)
  * ONCol-DMP    : DMP/DualArm_DMP_PyB_v7_semi_dynamic_.py (arm 2 with the
                   collaborative phase control alpha_s = a(1 - exp(-d)), r_s = 0.25)
Both use the dynamic volumetric potential field with the authors' optimised
parameters. The static-potential pair DualArm_DMP_PyB_v7_stat.py /
_stat_.py (r_s = 0.2), whose start poses match the paper's Fig. 4 and the
repository's Cross_path_alpha_*.png, is run as well (DEMO_PAIRS=dynamic to
skip it).

Metric: maximum geometric deviation of each end-effector path (DMP output and
measured end-effector after IK) from its straight-line reference, i.e. the
largest point-to-segment distance. Table I of the paper reports the
"max. deviation" per arm: DMP 0.12 / 0.14 m, ONCol-DMP 0.01 / 0.13 m.

Pass criterion (fixed before the first run, on the dynamic pair): every one
of the four DMP-output path deviations within 0.05 m of Table I, and ONCol-DMP
reduces the arm-1 deviation relative to the DMP baseline. A second, timed
deviation (step i of the execution vs step i of the unperturbed DMP rollout)
is printed for information only.

Outputs (npz trajectories, logs, plot) go to $DEMO_OUT or a temporary folder.
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PAPER = {"DMP": (0.12, 0.14), "ONCol-DMP": (0.01, 0.13)}
TOL = 0.05
TIMEOUT_S = int(os.environ.get("DEMO_TIMEOUT", "1200"))

PAIRS = {
    "dynamic": {"DMP": "DMP/DualArm_DMP_PyB_v7_semi_dynamic.py",
                "ONCol-DMP": "DMP/DualArm_DMP_PyB_v7_semi_dynamic_.py"},
    "static": {"DMP": "DMP/DualArm_DMP_PyB_v7_stat.py",
               "ONCol-DMP": "DMP/DualArm_DMP_PyB_v7_stat_.py"},
}


def max_dev_from_segment(points, a, b):
    """Largest distance of `points` (N x 3) to the segment a-b."""
    ab = b - a
    t = np.clip((points - a) @ ab / (ab @ ab), 0.0, 1.0)
    proj = a + t[:, None] * ab
    return float(np.max(np.linalg.norm(points - proj, axis=1)))


def max_dev_timed(points, rollout):
    """Largest distance between step i of the execution and step i of the
    unperturbed DMP rollout (held at its last sample once it has ended)."""
    idx = np.minimum(np.arange(len(points)), len(rollout) - 1)
    return float(np.max(np.linalg.norm(points - rollout[idx], axis=1)))


def run_variant(script, out_dir, tag):
    npz = os.path.join(out_dir, tag + ".npz")
    log = os.path.join(out_dir, tag + ".log")
    with open(log, "w", encoding="utf-8") as fh:
        proc = subprocess.run(
            [sys.executable, os.path.join(HERE, "run_variant.py"),
             os.path.join(REPO, script), npz],
            stdout=fh, stderr=subprocess.STDOUT, timeout=TIMEOUT_S, check=False)
    if proc.returncode != 0 or not os.path.exists(npz):
        with open(log, encoding="utf-8") as fh:
            tail = fh.readlines()[-15:]
        print("".join(tail))
        raise RuntimeError(f"{script} failed (exit {proc.returncode}), see {log}")
    return np.load(npz, allow_pickle=True)


def evaluate(d):
    res = {}
    for k, (ref, tra) in enumerate([("gamma", "gamma_tra"), ("gamma2", "gamma2_tra")]):
        a, b = d[ref][0], d[ref][-1]
        res[f"arm{k + 1}_dmp"] = max_dev_from_segment(d[tra], a, b)
        res[f"arm{k + 1}_meas"] = max_dev_from_segment(d["measured"][k].astype(float), a, b)
        res[f"arm{k + 1}_timed"] = max_dev_timed(d[tra], d[f"rollout{k + 1}"])
        res[f"arm{k + 1}_steps"] = len(d[tra]) - 1
        res[f"arm{k + 1}_goal_err"] = float(np.linalg.norm(d["measured"][k][-1].astype(float) - b))
    res["wall"] = float(d["wall_time"])
    return res


def plot(results, data, out_dir, pair):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(12, 5))
    for i, name in enumerate(["DMP", "ONCol-DMP"]):
        ax = fig.add_subplot(1, 2, i + 1, projection="3d")
        d = data[name]
        for ref, tra, col in [("gamma", "gamma_tra", "r"), ("gamma2", "gamma2_tra", "b")]:
            ax.plot(*d[ref].T, "--k", lw=1)
            ax.plot(*d[tra].T, col, lw=1.5)
        r = results[name]
        ax.set_title(f"{name}: max dev arm1 {r['arm1_dmp']:.3f} m, arm2 {r['arm2_dmp']:.3f} m")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_zlabel("z [m]")
    fig.tight_layout()
    path = os.path.join(out_dir, f"crossing_{pair}.png")
    fig.savefig(path, dpi=100)
    return path


def run_pair(pair, out_dir):
    results, data = {}, {}
    for name, script in PAIRS[pair].items():
        print(f"[demo] running {name:9s} ({pair} potential): {script}", flush=True)
        data[name] = run_variant(script, out_dir, f"{pair}_{name}")
        results[name] = evaluate(data[name])
        r = results[name]
        print(f"[demo]   {r['arm1_steps']} / {r['arm2_steps']} DMP steps (arm1/arm2), "
              f"final EE-goal error {r['arm1_goal_err']:.3f} / {r['arm2_goal_err']:.3f} m, "
              f"wall {r['wall']:.0f} s", flush=True)
    print(f"[demo] plot: {plot(results, data, out_dir, pair)}")
    print(f"[demo] Max. deviation from the straight reference path ({pair} potential), metres")
    print("[demo]   method      arm   path(DMP out)  path(measured EE)  timed(DMP out)  paper Table I")
    for name in ["DMP", "ONCol-DMP"]:
        for k in (1, 2):
            r = results[name]
            print(f"[demo]   {name:10s}  {k}     {r[f'arm{k}_dmp']:.3f}          "
                  f"{r[f'arm{k}_meas']:.3f}              {r[f'arm{k}_timed']:.3f}           "
                  f"{PAPER[name][k - 1]:.2f}")
    return results


def criterion(res):
    close = all(abs(res[n][f"arm{k}_dmp"] - PAPER[n][k - 1]) <= TOL
                for n in PAPER for k in (1, 2))
    better = res["ONCol-DMP"]["arm1_dmp"] < res["DMP"]["arm1_dmp"]
    return close, better


def main():
    out_dir = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="oncol_demo_")
    os.makedirs(out_dir, exist_ok=True)
    print(f"[demo] outputs in {out_dir}")

    pairs = os.environ.get("DEMO_PAIRS", "dynamic,static").split(",")
    all_res = {p: run_pair(p, out_dir) for p in pairs}
    for pair, res in all_res.items():
        close, better = criterion(res)
        print(f"[demo] {pair}: all four path deviations within {TOL} m of Table I: {close}; "
              f"ONCol-DMP reduces arm-1 deviation: {better}")

    # The pass criterion was fixed on the dynamic-potential pair before the
    # first run; the static pair is reported alongside.
    main_pair = "dynamic" if "dynamic" in all_res else pairs[0]
    res = all_res[main_pair]
    verdict = "PASS" if all(criterion(res)) else "FAIL"
    print(f"[demo] RESULT: {verdict} ({main_pair} pair: DMP {res['DMP']['arm1_dmp']:.3f}/"
          f"{res['DMP']['arm2_dmp']:.3f} m, ONCol-DMP {res['ONCol-DMP']['arm1_dmp']:.3f}/"
          f"{res['ONCol-DMP']['arm2_dmp']:.3f} m; paper 0.12/0.14 and 0.01/0.13 m)")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
