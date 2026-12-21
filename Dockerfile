# Headless replication image for ONCol-DMP
# ("Collaborative Motion Planning for Multi-Manipulator Systems Through
#  Reinforcement Learning and Dynamic Movement Primitives", ICRA 2025).
#
# Runs the authors' cross-trajectory experiment (paper Sec. IV-A, Fig. 3/4,
# Table I) in PyBullet DIRECT mode, CPU only: two UR5 arms whose straight-line
# reference trajectories cross, executed once with plain DMPs + dynamic
# potential field (DMP/DualArm_DMP_PyB_v7_semi_dynamic.py) and once with the
# collaborative phase control of ONCol-DMP on arm 2
# (DMP/DualArm_DMP_PyB_v7_semi_dynamic_.py). The demo reports the maximum
# deviation of each end-effector from its reference path and compares it with
# Table I. The DQN higher level is not in the repository and is not run.
#
# Build:
#   docker build -t osrr/isl-uva__2024_collab_dmp_sid_tianxu:demo .
# Run (CPU only):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     osrr/isl-uva__2024_collab_dmp_sid_tianxu:demo
# Keep the trajectories and plots:
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     -e DEMO_OUT=/out -v "$PWD/out:/out" \
#     osrr/isl-uva__2024_collab_dmp_sid_tianxu:demo
FROM python:3.9-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    MPLBACKEND=Agg \
    MAKEFLAGS=-j3

RUN apt-get update \
 && apt-get install -y --no-install-recommends git build-essential \
 && rm -rf /var/lib/apt/lists/*

# Versions from the README (python 3.9, numpy 1.26.0, matplotlib 3.8.2,
# pybullet 3.2.5); attrdict is imported by Robot_Sim/robots/ur5_robotiq.py
# and only works on Python <= 3.9.
RUN pip install --no-cache-dir \
      numpy==1.26.0 matplotlib==3.8.2 pybullet==3.2.5 scipy==1.11.4 \
      sympy==1.12 pyquaternion==0.9.9 attrdict==2.0.1 imageio==2.33.1 \
      pyyaml==6.0.1

# BulletArm provides the RobotBase class used by the UR5 wrapper; pinned to the
# last commit before the paper's code (2023-11-17). Installed without its
# training dependencies (opencv, scikit-image, GitPython are not imported by
# the code paths used here).
RUN pip install --no-cache-dir --no-deps \
      "git+https://github.com/ColinKohler/BulletArm.git@dbe0a42d"

RUN useradd -m -u 1000 demo
COPY --chown=demo:demo . /workspace
WORKDIR /workspace

USER demo
CMD ["python3", "docker/crossing_demo.py"]
