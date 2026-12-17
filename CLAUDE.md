# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

`mujoco-wrench-estimator` estimates the external wrench `[fx, fy, fz, tx, ty, tz]` at a robot
arm's end-effector from joint positions, velocities and measured joint torques, using a MuJoCo
model of the arm (no F/T sensor). It is the force-estimation component released with the paper
"FILIC: Dual-Loop Force-Guided Imitation Learning with Impedance Torque Control for
Contact-Rich Manipulation Tasks" (IROS 2026). The imitation-learning policy and impedance
controller of the paper are not in this repository.

Method: `tau_measured = tau_model(q, dq) + J^T w`, with `tau_model` from `mj_inverse` at
`qacc = 0` and `J` the 6xn end-effector Jacobian (`mj_jac` at the ee body origin, world frame);
`w = pinv(J^T) (tau_measured - tau_model)`. `w` is the wrench the arm exerts on the environment
(minus the wrench acting on the arm).

## Build / install

```bash
pip install -e .            # Python 3.10-3.12, numpy, mujoco>=2.3.7
python examples/estimate_in_simulation.py
```

## Architecture

- `wrench_estimator/wrench_estimator.py`: the whole library, class `WrenchEstimator(mj_model, ndof, ee_body_name)` with
  `update_state(q, dq, tau)` (sets qpos/qvel of the first `ndof` DoFs, runs `mj_forward`) and
  `get_ext_wrench()` (inverse dynamics at zero acceleration, Jacobian, pseudo-inverse).
- `examples/estimate_in_simulation.py`: inline 6-DoF arm; synthesizes torques with the same
  formula and checks the round trip.

Notes: the model passed to the estimator should contain only the robot. If it also contains
environment geoms in contact with the arm, `mj_inverse` includes the contact constraint forces
in `tau_model` and the estimate goes to ~0. Accelerations are ignored (qacc = 0), so estimates
on a fast-moving arm contain inertial errors.

## Docker (replication)

```bash
docker build -t mujoco-wrench-estimator:demo .
docker run --rm mujoco-wrench-estimator:demo     # prints "[demo] RESULT: PASS|FAIL"
```

- `Dockerfile`: `python:3.12-slim-bookworm`, numpy 2.2.6, mujoco 3.3.7, package installed with
  pip, non-root user `demo`. CPU only, ~10 s.
- `docker/demo/run_demo.sh`: runs the upstream example, then `docker/demo/physics_check.py`.
- `docker/demo/physics_check.py`: torques come from a MuJoCo simulation (PD + gravity
  compensation, settled to rest) instead of the estimator's formula: constant applied wrench
  on the ee, ee pushed against a wall (reference = solver contact force), torque noise with
  averaging, and an informational moving-arm case.
