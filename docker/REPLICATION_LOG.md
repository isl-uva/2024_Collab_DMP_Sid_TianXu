---
venue: ICRA
year: 2025
repo: isl-uva__2024_Collab_DMP_Sid_TianXu
url: https://github.com/isl-uva/2024_Collab_DMP_Sid_TianXu
commit: 32960fc
paper: Collaborative Motion Planning for Multi-Manipulator Systems Through Reinforcement Learning and Dynamic Movement Primitives
languages: Python, Jupyter Notebook
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_variant.py, docker/crossing_demo.py
base_image: python:3.9-slim-bookworm
gpu_required: "no"
data: bundled (scripted crossing-task start/goal poses, URDFs); no download
demo: "Cross-trajectory task (Sec. IV-A, Table I): two UR5 arms in PyBullet DIRECT, plain DMP vs ONCol-DMP phase control, dynamic- and static-potential script pairs; max end-effector deviation from the straight reference vs Table I"
run_command: docker build -t osrr/isl-uva__2024_collab_dmp_sid_tianxu:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/isl-uva__2024_collab_dmp_sid_tianxu:demo
result: partial
result_detail: "Authors' crossing scripts run headless, deterministic over 3 runs; ONCol-DMP cuts arm-1 max deviation (dynamic 0.077->0.035 m, static 0.056->0.009 m vs paper 0.12->0.01 m) and slows arm 2 (98->152 / 99->163 steps), but absolute deviations miss Table I (DMP 0.077/0.069, ONCol 0.035/0.020 m vs 0.12/0.14, 0.01/0.13 m): criterion FAIL; DQN level not in repo; 4/5 notebooks run clean; stacking script runs (arm 2 5.92 s vs arm 1 3.05 s)"
fixes: headless wrapper (pdb.set_trace, time.sleep, plt.show/ion no-ops, pb.GUI->DIRECT, GIF to temp dir) via runpy, no upstream edits; Python 3.9 for attrdict; BulletArm pinned to dbe0a42d and installed --no-deps; notebook 20240822 needs kernel override (doemaddpg -> python3)
image_size: 1.24 GB
build_minutes: 2
work_minutes: 55
date: "2026-12-21"
---

## Summary

ONCol-DMP couples per-arm Cartesian DMPs with a volumetric potential field around the other arm's links and a collaborative phase control (`alpha_s = alpha_hat (1 - e^-d)`) that slows arm 2 when the end-effectors approach. The repository holds the DMP/potential-field code, PyBullet UR5 wrappers and many iterations of the experiment scripts; the higher-level DQN skill selector of the paper is not included (only its YAML hyper-parameters), so only the lower level was replicated, which needs no training.

The crossing-arms experiment of Sec. IV-A (Fig. 3/4, Table I) was run headless with the authors' own baseline/ONCol script pairs. The qualitative result reproduces: with ONCol-DMP arm 2 is slowed (≈ 1.5× more steps) and arm 1 stays close to its straight path (static pair: 0.009 m vs paper 0.01 m). The absolute deviations of the baseline and of ONCol arm 2 do not match Table I, so the pre-registered criterion fails → **partial**.

## Repository

- `DMP/dmp/` — Ginesi et al. DMP library; `dmp_.py` adds `step(distance=…)` (collaborative phase, `update_alphas`, dmp_.py:314–318).
- `DMP/DualArm_DMP_PyB_v7_semi_dynamic.py` / `_semi_dynamic_.py` — crossing task, dynamic potential (λ, η, β = 6.749, 1.148, 0.550; semi_dynamic_.py:365), baseline / ONCol with `r_s = 0.25` (semi_dynamic_.py:497). Paper text gives r_s = 0.25 and the dynamic potential (Eq. 13).
- `DMP/DualArm_DMP_PyB_v7_stat.py` / `_stat_.py` — same task, static potential (A, η = 0.922, 0.286), ONCol with `r_s = 0.2` (stat_.py:667). Its start poses (arm 1 at (0.18, 0.30, 0.47), arm 2 at (0.55, 0.38, 0.47)) match the axes of paper Fig. 4 and the repo's `Cross_path_alpha_imp.png` / `Cross_path_alpha_wo.png`, which are the panels of Fig. 4.
- `DMP/DualArm_DMP_PyB_Final_v2.py` — two-arm stacking sequence (Fig. 6): three segments per arm (to block, to stack point, back home), ONCol on arm 2 with `r_s = 0.5`; stops at `pdb.set_trace()` before every segment and opens the GUI. Run once as a side check (step 7).
- Interactive scripts throughout: `pdb.set_trace()`, `pb.connect(pb.GUI)`, `plt.show()`, `time.sleep(0.01)`.

## Steps

1. Read README, DMP/README, the scripts and the paper (arXiv 2410.00757v2). Triage: the RL part (DQN) is absent → not trained, not run; the DMP level is classical (no network) → in scope.
2. **Target and pass criterion (written before the first run):** Table I, "Max. deviation of arms in crossing task": DMP arm-1 0.12 m, arm-2 0.14 m; ONCol-DMP arm-1 0.01 m, arm-2 0.13 m. Run the pair matching the paper text (dynamic potential, r_s = 0.25: `v7_semi_dynamic.py` vs `v7_semi_dynamic_.py`). Metric: max point-to-segment distance of the DMP output (and of the measured end-effector after IK) from the straight reference. PASS if all four values are within 0.05 m of Table I **and** ONCol-DMP lowers the arm-1 deviation.
3. `Dockerfile`: `python:3.9-slim-bookworm` (attrdict, imported by `Robot_Sim/robots/ur5_robotiq.py:7`, fails on Python ≥ 3.10), README versions numpy 1.26.0 / matplotlib 3.8.2 / pybullet 3.2.5 (cp39 wheel, no compile), scipy 1.11.4, sympy 1.12, pyquaternion, imageio, pyyaml; BulletArm `@dbe0a42d` with `--no-deps` (its opencv/scikit-image/GitPython are not imported on this path). `MAKEFLAGS=-j3`, all containers `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`. Non-root user `demo`; the demo runs as that user. Build ≈ 100 s, first try, no errors.
4. `docker/run_variant.py`: runs an upstream script with `runpy.run_path(..., run_name="__main__")` after replacing `pdb.set_trace`, `time.sleep`, `plt.show`, `plt.ion` with no-ops, forcing `pb.DIRECT` and redirecting `imageio.get_writer` to a temp dir (the scripts would otherwise overwrite tracked GIFs such as `Kinematic_DMP_cross3.gif`). It saves reference lines, DMP output, measured EE and the unperturbed DMP rollouts. `docker/crossing_demo.py` runs the pairs as subprocesses and evaluates.
5. Run 1 (dynamic pair only): DMP 0.077/0.069 m, ONCol 0.035/0.020 m → FAIL. Run 2 (adding the static pair): identical dynamic numbers (deterministic). Looked at paper Fig. 4 (page 5) and found it matches the static pair's geometry, not the dynamic one; the static pair was added to the default demo and is reported beside, **the criterion was not changed and still decides the RESULT line**. A timed deviation (step i of the execution vs step i of the unperturbed rollout) was added after run 2 as an exploratory metric only. Run 3 = final image, all numbers below.
6. Notebooks (side check, headless `jupyter nbconvert --execute --allow-errors`, nbconvert 7.16.4 installed in a throw-away container, PYTHONPATH=DMP): `Trial.ipynb` 4 cells 0 errors; `DMP20240826` 31/0; `DMP20240829` 34/0; `DMP20240906LinkUpdate` 45/0; `DMP/20240822.ipynb` declares kernel `doemaddpg` (NoSuchKernel) → rerun with `kernel_name=python3`: 9 cells, 1 SyntaxError in cell 6 whose source is the bare expression `[0::2]` (an authors' typo). These are scratch notebooks (sparse derivative matrices, ellipsoid/potential plotting); no network training anywhere.
7. Stacking side check: `DMP/DualArm_DMP_PyB_Final_v2.py` run once through the same wrapper (`python3 docker/run_variant.py DMP/DualArm_DMP_PyB_Final_v2.py final_v2.npz`). Both arms complete their three segments ("agent1 achieve goal", "agent2 achieve goal"); arm 2 (ONCol, `r_s = 0.5`) takes 592 DMP steps (5.92 s at `dt = 0.01`) against 305 (3.05 s) for arm 1; wall time 3.7 s. Qualitative only (no number in the paper to compare).

## Result

Run 3 (console output of the final image):

```
[demo] running DMP       (dynamic potential): DMP/DualArm_DMP_PyB_v7_semi_dynamic.py
[demo]   99 / 98 DMP steps (arm1/arm2), final EE-goal error 0.016 / 0.014 m, wall 3 s
[demo] running ONCol-DMP (dynamic potential): DMP/DualArm_DMP_PyB_v7_semi_dynamic_.py
[demo]   98 / 152 DMP steps (arm1/arm2), final EE-goal error 0.023 / 0.017 m, wall 3 s
[demo] Max. deviation from the straight reference path (dynamic potential), metres
[demo]   method      arm   path(DMP out)  path(measured EE)  timed(DMP out)  paper Table I
[demo]   DMP         1     0.077          0.078              0.078           0.12
[demo]   DMP         2     0.069          0.069              0.085           0.14
[demo]   ONCol-DMP   1     0.035          0.035              0.038           0.01
[demo]   ONCol-DMP   2     0.020          0.020              0.270           0.13
[demo] running DMP       (static potential): DMP/DualArm_DMP_PyB_v7_stat.py
[demo]   99 / 99 DMP steps (arm1/arm2), final EE-goal error 0.012 / 0.017 m, wall 2 s
[demo] running ONCol-DMP (static potential): DMP/DualArm_DMP_PyB_v7_stat_.py
[demo]   99 / 163 DMP steps (arm1/arm2), final EE-goal error 0.012 / 0.020 m, wall 2 s
[demo] Max. deviation from the straight reference path (static potential), metres
[demo]   method      arm   path(DMP out)  path(measured EE)  timed(DMP out)  paper Table I
[demo]   DMP         1     0.056          0.073              0.057           0.12
[demo]   DMP         2     0.051          0.051              0.055           0.14
[demo]   ONCol-DMP   1     0.009          0.073              0.010           0.01
[demo]   ONCol-DMP   2     0.057          0.057              0.361           0.13
[demo] dynamic: all four path deviations within 0.05 m of Table I: False; ONCol-DMP reduces arm-1 deviation: True
[demo] static: all four path deviations within 0.05 m of Table I: False; ONCol-DMP reduces arm-1 deviation: True
[demo] RESULT: FAIL (dynamic pair: DMP 0.077/0.069 m, ONCol-DMP 0.035/0.020 m; paper 0.12/0.14 and 0.01/0.13 m)
```

| Max. deviation (m), Table I | Paper | Ours, dynamic pair (pre-registered) | Ours, static pair (Fig. 4 geometry) |
| --- | --- | --- | --- |
| DMP, arm 1 | 0.12 | 0.077 | 0.056 |
| DMP, arm 2 | 0.14 | 0.069 | 0.051 |
| ONCol-DMP, arm 1 | 0.01 | 0.035 | **0.009** |
| ONCol-DMP, arm 2 | 0.13 | 0.020 | 0.057 |
| ONCol arm-2 slow-down (steps, DMP → ONCol) | "reduces execution speed of arm-2" | 98 → 152 | 99 → 163 |

The three runs gave identical numbers (the simulation is deterministic: kinematic `resetJointState` + IK). The plots (`crossing_static.png`) reproduce the shapes of Fig. 4: without phase control arm 1 dips by ≈ 5 cm around the crossing and arm 2 loops; with it arm 1 stays on its line and arm 2 loops while waiting.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/isl-uva__2024_Collab_DMP_Sid_TianXu.git
cd isl-uva__2024_Collab_DMP_Sid_TianXu
docker build -t osrr/isl-uva__2024_collab_dmp_sid_tianxu:demo .
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
  -e DEMO_OUT=/out -v "$PWD/out:/out" osrr/isl-uva__2024_collab_dmp_sid_tianxu:demo
# out/ holds <pair>_<method>.npz trajectories, per-script logs and crossing_<pair>.png
# DEMO_PAIRS=dynamic runs only the pre-registered pair
```

## Limitations / notes

- **DQN higher level not available**: no code for the Q-learning / DQN skill selector (Sec. III-A) is in the repository (only `Robot_Sim/Block_stacking_DQN.yaml`); it would be RL training anyway and was not attempted. Reference trajectories are the scripts' straight lines.
- **Which script produced Table I is not stated.** The paper text (dynamic potential, r_s = 0.25) points to the `semi_dynamic` pair; Fig. 4's axes point to the `stat` pair (r_s = 0.2). Both are reported; neither meets the criterion.
- **Metric definition unknown.** The paper does not say how "max. deviation" is measured. We used the geometric distance to the straight reference (and, post hoc, a timed distance to the unperturbed rollout). Under the timed metric ONCol arm 2 has a large deviation (0.27 / 0.36 m) because it lags; the paper's 0.13 m might be a timed metric, but that is a guess, not confirmed.
- **Parameters differ from the paper text**: the scripts use `K = 1050`, `alpha_s = 4.0` (all v7 and Final scripts), while Sec. IV states α̂ = 25/3, α_z = 25, β_z = 25/4 (K = α_z β_z = 156.25). We ran the code as published.
- Execution is kinematic (`_resetJointState` with IK each step, no dynamics), as in the authors' scripts; the measured-EE deviation of arm 1 in the static pair (0.073 m) comes from the first IK steps from the home pose, not from the crossing.
- `dmp_.py`: `step()` defaults to `distance=0.0`, which sets `alpha_s = 0` (frozen phase); the scripts always pass a value, so this does not affect the demo.
- Of the long-sequence tasks (Sec. IV-B/C) only the two-arm stacking script (`Final_v2`) was run (qualitatively, step 7); no scripts for table cleaning, water pouring or the three-arm setup are identifiable. Hardware experiments (UR5e + Kinova) are out of scope.
- CPU only; no GPU path is needed. Each script runs in ≈ 3 s on 3 CPUs.

## Reviewer note (2026-12-21)

Checked: the console logs of runs 1–3 all print `[demo] RESULT: FAIL (… DMP 0.077/0.069 m, ONCol-DMP 0.035/0.020 m; paper 0.12/0.14 and 0.01/0.13 m)`, with "ONCol-DMP reduces arm-1 deviation: True" for both the dynamic and the static pair; the runs are deterministic.

The result stays `partial`: the authors' crossing scripts run unchanged and show the qualitative effect (arm 2 slows down, arm 1 stays near its line), but the absolute deviations miss Table I, the paper does not say which script or metric produced the table, the DQN high level is not in the repo, and the other tasks have no scripts. The timed-deviation metric was added after run 2 and is information only.
