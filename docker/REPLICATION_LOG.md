---
venue: RAL
year: 2021
repo: jhavl__neo
url: https://github.com/jhavl/neo
commit: ce5c769
paper: "NEO: A Novel Expeditious Optimisation Algorithm for Reactive Motion Control of Manipulators"
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/neo_benchmark.py, docker/run_demo.sh
base_image: python:3.10-slim
gpu_required: "no"
data: bundled (5 PR2 benchmark scene scripts in examples/)
demo: "NEO QP controller (re-implemented from the paper on roboticstoolbox 1.1.1) drives the PR2 right arm through all 198 problems qs[i]->qs[j] of the five upstream scenes (Experiment 2), headless; per-scene success counts"
run_command: "docker build -t osrr/jhavl__neo:demo . && docker run --rm --cpus=3 osrr/jhavl__neo:demo"
result: partial
result_detail: "134/198 = 67.7% success (paper NEO 74.2%); Bookshelf 34/45 (paper 45/45), Industrial A 55/66 (paper 61/66), Counter 18/36, Industrial B 27/45, Tunnel 0/6; 1.8-6 ms per control step (paper 9.8 ms); repo has only the scene files, controller re-implemented"
fixes: "headless Swift stub; sm.Cuboid -> spatialgeometry.Cuboid; 45-joint 2021 PR2 vector mapped to 31-joint model; rtb-data 1.0.1 (2.x drops pr2_description) and spatialgeometry 1.1.0 (newer breaks URDF loading) pinned; NEO QP, collision/joint-limit dampers, retreat heuristic written in docker/neo_benchmark.py; manipulability term off by default (steady-state error with PR2); 2 cm penetration tolerance"
image_size: 1.48 GB
build_minutes: 2
work_minutes: 95
date: "2026-12-14"
---

## Summary

The repository holds **only the benchmark scenes** of the paper's Experiment 2: five
scripts (`examples/{bookshelf,counter,industrial_a,industrial_b,tunnel}.py`). Each one
defines PR2 right-arm joint configurations `qs`, cuboid obstacles and the PR2 base pose,
then opens the Swift browser simulator for 5 s. The NEO controller is not in the repo.
It lives in the authors' Robotics Toolbox for Python (`examples/neo.py`, written for a
Panda).

The replication runs the upstream scene scripts unchanged (through `runpy`, with
compatibility shims) in a CPU-only Docker image. It re-implements NEO exactly as in the
paper (Sec. V-VII: QP over joint velocities plus slack, collision and joint-limit
velocity dampers, the given gains, the quadprog solver, plus a re-implementation of the
"retreat heuristic") and solves all **198 problems** (every pair i<j per scene; the
counts 45 and 66 match the paper's Bookshelf and Industrial A totals). Result:
**134/198 = 67.7 %** against the paper's **74.2 %**. Bookshelf gave 34/45 (paper 45/45)
and Industrial A 55/66 (paper 61/66). Each control step takes about 2-6 ms (paper
9.8 ms). The result is `partial`: the paper's controller code for this benchmark is not
released, so the numbers come from my re-implementation and a newer PR2 model.

## Repository

- 5 Python files, about 660 lines, all scene definitions. Last commit 2023-07-28
  (README only). No license issues (MIT).
- The scripts use the 2021 toolbox API: `sm.Cuboid` (since moved to
  `spatialgeometry.Cuboid`; `bookshelf.py` already uses `sg.Cuboid`), and a PR2 with a
  45-element joint vector (today's `rtb.models.PR2` has 31 joints and no gripper joints).
- Paper (arXiv 2010.08686) parameters used: xi=1, di=0.3 m, ds=0.05 m, eta=1,
  rho_i=50 deg, rho_s=2 deg, beta=1, lambda_q=0.01, lambda_delta=1/e. The goal is the
  end-effector pose `fkine(qs[j])`, not the joint configuration.

## Steps

1. Read the repo and the paper. There is no controller code, so the demo has to bring
   NEO itself.
2. `pip install roboticstoolbox-python==1.1.1` on `python:3.10-slim` failed with
   `No such file or directory: 'gcc'`. Fixed by adding build-essential
   (MAKEFLAGS=-j3).
3. `rtb.models.PR2()` failed with `No such file or directory:
   .../rtbdata/xacro/pr2_description/robots/pr2.urdf.xacro`: rtb-data 2.0.0 dropped the
   PR2. Pinned rtb-data 1.0.1. That gave `SceneNode.__init__() got multiple values for
   keyword argument 'scene_children'` (spatialgeometry 1.4.2). Pinned
   spatialgeometry 1.1.0.
4. Mapped the old 45-joint vector to the new model: 0-22 base, torso, head and right arm
   are kept; 30-36 are the left arm; the grippers are dropped. Checked that `r.q[16:23]`
   equals `qs[0]` in every script, so `qs` are right-arm configurations. Most `qs` are
   1-16 cm from the obstacles, which confirms the scenes load correctly. A few penetrate
   by up to 2.6 cm with the toolbox meshes (counter q2 -1.6 cm, industrial_b q0 -2.6 cm),
   so collisions are counted only beyond 2 cm (`NEO_COLL_TOL`).
5. Wrote `docker/neo_benchmark.py`:
   - A `runpy` scene loader with a headless Swift stub.
   - The NEO QP, using full-robot `jacobe`/`jacob0` with the torso column dropped. The
     Jacobians were checked against finite differences of `fkine`.
   - Collision dampers built from pybullet closest points of the 9 right-arm collision
     meshes against every cuboid.
   - Joint-limit dampers, skipped for the continuous forearm/wrist roll joints.
   - Termination on success (p_servo error sum < 0.01), a collision deeper than 2 cm, an
     infeasible QP, no progress for 5 s (local minimum), or 30 s.
6. First run: 0/6. The damper row sign was inverted (n.J must be positive for a link
   approaching the obstacle). After fixing it, everything stopped in local minima, even
   without obstacles. Cause: the manipulability gradient term. toolbox `jacobm` includes
   the torso column. Even with the 7-joint arm gradient, it balances the slack cost near
   the goal, leaving a steady-state error of about 0.08 (free space: with the term
   0.079 error, without it success in 122 steps).
7. The paper reports the same 74.2 % with and without manipulability optimisation, so
   the default is `NEO_MANIP=0`; `NEO_MANIP=1` remains available. Re-implemented the
   retreat heuristic: if the straight end-effector-to-goal segment crosses a cuboid and
   an obstacle is within di, bias the desired velocity's x-y towards the base at
   0.3 m/s.
8. Full runs (one container each, `--cpus=3`, `OMP_NUM_THREADS=1`):
   - no retreat, no manipulability: 132/198 (66.7 %)
   - with manipulability (stopped after Bookshelf): 15/45 on Bookshelf
   - final default (retreat on, no manipulability): **134/198 (67.7 %)** in 2 min 48 s

## Result

```
[neo] bookshelf    q0->q1: success       steps=  71 err=0.0099 2.3 ms/step
...
[neo] SCENE bookshelf: 34/45 succeeded (6 obstacles; paper: 45/45)
[neo] SCENE counter: 18/36 succeeded (52 obstacles; paper: -)
[neo] SCENE industrial_a: 55/66 succeeded (17 obstacles; paper: 61/66)
[neo] SCENE industrial_b: 27/45 succeeded (17 obstacles; paper: -)
[neo] SCENE tunnel: 0/6 succeeded (3 obstacles; paper: -)
[neo] TOTAL: 134/198 = 67.7% (paper NEO: 74.2% of 198); per-problem results in /out/results.csv
[demo] RESULT: PASS
```
Failure modes: 58 local minima, 6 infeasible QPs, and 0 collisions. The 6 infeasible
QPs are all three Tunnel problems that start at q1 or q2, which already touch the walls
(d ≈ 0 < ds). Mean computation is 5.6 ms per step (3 CPUs, single-threaded BLAS).
`[demo] RESULT: PASS` means all problems ran and at least one succeeded. It is not a
check against the paper's number.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jhavl__neo.git
cd jhavl__neo
docker build -t osrr/jhavl__neo:demo .
docker run --rm --cpus=3 osrr/jhavl__neo:demo                       # all 198 problems, ~3 min
docker run --rm -e NEO_SCENES=bookshelf osrr/jhavl__neo:demo        # one scene
docker run --rm -e NEO_OUT=/out -v <out>:/out osrr/jhavl__neo:demo  # keep results.csv
```
On hosts whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`.
Options: `NEO_MANIP=1` (manipulability term), `NEO_RETREAT=0` (no retreat heuristic),
`NEO_DT`, `NEO_TMAX`, `NEO_COLL_TOL`, `NEO_MAX_PROBLEMS`.

## Limitations / notes

- The controller is my re-implementation from the paper, not the authors' benchmark
  code. The retreat heuristic is described in only one sentence, so the bias speed and
  the blocked-path test are guesses. The gap to 74.2 % (and 34 vs 45 on Bookshelf) is
  probably due to these details and to the kinematic model.
- The model is today's toolbox PR2 (rtb-data 1.0.1). It has no gripper, so the
  end-effector is `r_wrist_roll_link` and the gripper is not collision-checked. Its
  meshes differ slightly from the benchmark's: some start/goal configurations already
  penetrate by up to 2.6 cm.
- The Trajopt/OMPL/CHOMP comparison columns of Table II are not reproduced. The
  physical Panda experiment (Experiment 1) needs hardware.
- The time per step is not comparable to the paper's 9.8 ms (different machine; fewer
  obstacles inside di).
- Docker runs as non-root user `neo`; builds used MAKEFLAGS=-j3 and runs used `--cpus=3`.
  The image is CPU only; no GPU is needed.

## Reviewer note (main session, 2026-12-14)

Partial is right. The controller is a re-implementation from the paper, because the benchmark controller is not in this repo. Two settings were chosen after seeing results: the manipulability term was turned off (Bookshelf dropped to 15/45 with it on), and collisions count only beyond 2 cm penetration. The 67.7 % vs 74.2 % comparison depends on both, so it is indicative only. The demo's PASS line does not compare against the paper.
