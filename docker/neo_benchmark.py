#!/usr/bin/env python3
"""Headless NEO motion-planning benchmark on the scenes shipped in examples/.

Each upstream script in examples/ defines one PR2 scene (cuboid obstacles,
robot base pose and a list ``qs`` of right-arm joint configurations) and then
opens the Swift browser simulator. This runner executes those scripts
unchanged through ``runpy`` with three compatibility shims (a headless Swift
stub, ``spatialmath.Cuboid`` -> ``spatialgeometry.Cuboid`` and a PR2 model that
accepts the 45-joint configuration vector of the 2021 toolbox), then runs the
NEO controller (Haviland & Corke, RA-L 2021, Sec. VI) for every problem
``qs[i] -> qs[j]`` (i < j) of each scene, as in Experiment 2 of the paper:
the robot starts at ``qs[i]`` and is driven to the end-effector pose
``fkine(qs[j])`` while avoiding the obstacles. A problem succeeds when the
pose error drops below the threshold without any arm link penetrating an
obstacle.

Environment variables (defaults in brackets):
  NEO_EXAMPLES [examples dir next to docker/]  NEO_SCENES [all five]
  NEO_DT [0.05] control period in s   NEO_TMAX [30] time limit per problem in s
  NEO_COLL_TOL [0.02] penetration depth in m counted as a collision (some
    benchmark configurations already penetrate the obstacles by up to ~2 cm
    with the toolbox's PR2 collision meshes)
  NEO_MANIP [0] 1 = add the manipulability-maximisation term to the QP cost
    (paper default). With the PR2 model it creates a steady-state equilibrium
    ~0.08 short of the goal, so the default is 0; the paper reports the same
    benchmark score with and without it.
  NEO_RETREAT [0.3] speed (m/s) of the retreat bias towards the robot base
    applied when the straight path to the goal is blocked and an obstacle is
    within di (the paper's heuristic, Sec. VI, re-implemented; 0 = off)
  NEO_MAX_PROBLEMS [0 = all]  NEO_OUT [new tempfile dir] where results.csv goes
"""

import csv
import os
import runpy
import sys
import tempfile
import time

import numpy as np
import qpsolvers
import roboticstoolbox as rtb
import spatialgeometry as sg
import spatialmath as sm
import swift

PAPER = {  # Table II / Sec. VII-B of the paper (NEO column)
    "bookshelf": "45/45", "industrial_a": "61/66", "total": "74.2% of 198",
}
SCENES = ["bookshelf", "counter", "industrial_a", "industrial_b", "tunnel"]

# Controller parameters from Sec. VII of the paper
XI, DI, DS = 1.0, 0.3, 0.05           # collision velocity damper
ETA, RHO_I, RHO_S = 1.0, np.deg2rad(50), np.deg2rad(2)  # joint-limit damper
BETA, LAMBDA_Q = 1.0, 0.01            # servo gain, joint-velocity cost
ARRIVED = 0.01                        # p_servo threshold (sum |error|)
ARM = list(range(16, 23))             # right-arm joint indices in rtb PR2
CONTINUOUS = {4, 6}                   # r_forearm_roll, r_wrist_roll


class HeadlessSwift:
    """Stand-in for swift.Swift: records what the scene script adds."""

    def __init__(self, *args, **kwargs):
        self.objects = []

    def launch(self, *args, **kwargs):
        return None

    def add(self, obj, *args, **kwargs):
        self.objects.append(obj)
        return len(self.objects) - 1

    def step(self, *args, **kwargs):
        return None

    def hold(self):
        return None

    def close(self):
        return None


_PR2 = rtb.models.PR2


class PR2Compat(_PR2):
    """PR2 that maps the 45-joint vector of the 2021 model to today's 31."""

    @property
    def q(self):
        return _PR2.q.fget(self)

    @q.setter
    def q(self, value):
        value = np.asarray(value, dtype=float)
        if value.size == 45:
            # 2021 model: 0-22 base/torso/head/right arm, 23-29 right gripper,
            # 30-36 left arm, 37-44 left gripper.
            value = np.r_[value[:23], value[30:37], 0.0]
        _PR2.q.fset(self, value)


def load_scene(path):
    """Run an upstream scene script headlessly; return robot, configs, obstacles."""
    patches = [(swift, "Swift", HeadlessSwift), (sm, "Cuboid", sg.Cuboid),
               (rtb.models, "PR2", PR2Compat), (time, "sleep", lambda s: None)]
    saved = [(mod, name, getattr(mod, name, None)) for mod, name, _ in patches]
    for mod, name, val in patches:
        setattr(mod, name, val)
    try:
        g = runpy.run_path(path, run_name="__neo_scene__")
    finally:
        for mod, name, val in saved:
            if val is None:
                delattr(mod, name)
            else:
                setattr(mod, name, val)
    return g["r"], [np.array(q, dtype=float) for q in g["qs"]], list(g["s"])


class Neo:
    def __init__(self, robot, obstacles):
        self.r = robot
        self.obstacles = obstacles
        self.ee = robot.link_dict["r_wrist_roll_link"]
        first = robot.link_dict["r_shoulder_pan_link"]
        # arm links (with collision geometry) from shoulder to wrist and the
        # number of arm joints that move each of them
        self.links = []
        link, k = self.ee, None
        chain = []
        while link is not None:
            chain.append(link)
            if link is first:
                break
            link = link.parent
        chain.reverse()
        k = 0
        for link in chain:
            if link.isjoint:
                k += 1
            if link.collision:
                self.links.append((link, k))
        self.qlim = robot.qlim[:, ARM]
        self.qdlim = robot.qdlim[ARM]
        self.Rb = robot.base.R
        self.coll_tol = float(os.environ.get("NEO_COLL_TOL", "0.02"))
        self.manip = os.environ.get("NEO_MANIP", "0") == "1"
        self.retreat = float(os.environ.get("NEO_RETREAT", "0.3"))

    def set_arm(self, qa):
        q = self.r.q.copy()
        q[ARM] = qa
        self.r.q = q
        self.r._update_link_tf(q)
        self.r._propogate_scene_tree()
        return q

    def distances(self):
        """Yield (link, k, collision shape, obstacle, d, p_link, p_obs)."""
        for link, k in self.links:
            for col in link.collision:
                for ob in self.obstacles:
                    d, plink, pob = col.closest_point(ob, DI)
                    if d is not None:
                        yield link, k, d, plink, pob

    def min_distance(self):
        best = np.inf
        for link, _ in self.links:
            for col in link.collision:
                for ob in self.obstacles:
                    d, _, _ = col.closest_point(ob, 10.0)
                    if d is not None:
                        best = min(best, d)
        return best

    def path_blocked(self, p0, p1):
        """True if the segment p0-p1 crosses any (cuboid) obstacle."""
        for ob in self.obstacles:
            T = np.linalg.inv(ob.T)
            a = T[:3, :3] @ p0 + T[:3, 3]
            d = T[:3, :3] @ p1 + T[:3, 3] - a
            half = np.asarray(ob.scale) / 2.0
            t0, t1 = 0.0, 1.0
            for ax in range(3):
                if abs(d[ax]) < 1e-12:
                    if abs(a[ax]) > half[ax]:
                        break
                    continue
                ta = (-half[ax] - a[ax]) / d[ax]
                tb = (half[ax] - a[ax]) / d[ax]
                t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
                if t0 > t1:
                    break
            else:
                return True
        return False

    def manipulability(self, q):
        """Yoshikawa manipulability of the 7-joint arm Jacobian (torso excluded)."""
        J = self.r.jacob0(q, end=self.ee)[:, 1:]
        return np.sqrt(max(np.linalg.det(J @ J.T), 0.0))

    def manipulability_gradient(self, q, h=1e-5):
        m0 = self.manipulability(q)
        grad = np.zeros(7)
        for i, ji in enumerate(ARM):
            dq = q.copy()
            dq[ji] += h
            grad[i] = (self.manipulability(dq) - m0) / h
        return grad

    def step(self, q, Tep):
        n = 7
        Te = self.r.fkine(q, end=self.ee)
        v, arrived = rtb.p_servo(Te, Tep, BETA, ARRIVED)
        e = np.sum(np.abs(np.r_[(Te.inv() * Tep).t, (Te.inv() * Tep).rpy()]))
        Q = np.eye(n + 6)
        Q[:n, :n] *= LAMBDA_Q
        Q[n:, n:] *= 1.0 / max(e, 1e-6)
        Je = self.r.jacobe(q, end=self.ee)[:, 1:]  # drop torso column
        Aeq = np.c_[Je, np.eye(6)]
        beq = v.reshape(6)
        A, b = [], []
        qa = q[ARM]
        for i in range(n):  # joint position limit dampers, eq. (28)-(29)
            if i in CONTINUOUS:
                continue
            for sign, rho in ((-1.0, qa[i] - self.qlim[0, i]),
                              (1.0, self.qlim[1, i] - qa[i])):
                if rho < RHO_I:
                    row = np.zeros(n + 6)
                    row[i] = sign
                    A.append(row)
                    b.append(ETA * (rho - RHO_S) / (RHO_I - RHO_S))
        mind = np.inf
        Rw = np.zeros((6, 6))
        Rw[:3, :3] = self.Rb
        Rw[3:, 3:] = self.Rb
        for link, k, d, plink, pob in self.distances():  # eq. (13)-(26)
            mind = min(mind, d)
            nrm = (pob - plink) / max(np.linalg.norm(pob - plink), 1e-9)
            if d < 0:
                nrm = -nrm
            tool = self.r.fkine(q, end=link).inv() * sm.SE3(plink)
            J0 = Rw @ self.r.jacob0(q, end=link, tool=tool)
            row = np.zeros(n + 6)
            row[:k] = nrm @ J0[:3, 1:1 + k]  # approach speed of the link point
            A.append(row)
            b.append(XI * (d - DS) / (DI - DS))
        if self.retreat > 0 and mind < DI and self.path_blocked(Te.t, Tep.t):
            # Retreat heuristic (Sec. VI): bias the x-y components of the
            # desired end-effector velocity towards the robot base.
            to_base = self.r.base.t - Te.t
            to_base[2] = 0.0
            nb_ = np.linalg.norm(to_base)
            if nb_ > 1e-6:
                beq = beq.copy()
                beq[:3] += Te.R.T @ (self.retreat * to_base / nb_)
        c = np.zeros(n + 6)
        if self.manip:
            c[:n] = -self.manipulability_gradient(q)
        lb = -np.r_[self.qdlim, 10 * np.ones(6)]
        ub = np.r_[self.qdlim, 10 * np.ones(6)]
        Ain = np.array(A) if A else None
        bin_ = np.array(b) if b else None
        qd = qpsolvers.solve_qp(Q, c, Ain, bin_, Aeq, beq, lb=lb, ub=ub,
                                solver="quadprog")
        return qd, arrived, e, mind

    def run(self, qa0, qa1, dt, tmax):
        q = self.set_arm(qa1)
        Tep = self.r.fkine(q, end=self.ee)
        q = self.set_arm(qa0)
        t0 = time.perf_counter()
        steps, status, e = 0, "timeout", np.nan
        best_e, best_step = np.inf, 0
        while steps * dt < tmax:
            qd, arrived, e, _ = self.step(q, Tep)
            if arrived:
                status = "success"
                break
            if qd is None:
                status = "qp_infeasible"
                break
            q = self.set_arm(q[ARM] + qd[:7] * dt)
            steps += 1
            if self.min_distance() < -self.coll_tol:
                status = "collision"
                break
            if e < best_e - 1e-3:
                best_e, best_step = e, steps
            elif steps - best_step > int(5.0 / dt):
                status = "local_minimum"
                break
        ms = 1000.0 * (time.perf_counter() - t0) / max(steps, 1)
        return status, steps, e, ms


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ex_dir = os.environ.get("NEO_EXAMPLES", os.path.join(here, "..", "examples"))
    scenes = os.environ.get("NEO_SCENES", ",".join(SCENES)).split(",")
    dt = float(os.environ.get("NEO_DT", "0.05"))
    tmax = float(os.environ.get("NEO_TMAX", "30"))
    max_problems = int(os.environ.get("NEO_MAX_PROBLEMS", "0"))
    out_dir = os.environ.get("NEO_OUT") or tempfile.mkdtemp(prefix="neo_")
    os.makedirs(out_dir, exist_ok=True)
    out_csv = os.path.join(out_dir, "results.csv")

    rows, total_ok, total = [], 0, 0
    for scene in scenes:
        robot, qs, obstacles = load_scene(os.path.join(ex_dir, scene + ".py"))
        neo = Neo(robot, obstacles)
        pairs = [(i, j) for i in range(len(qs)) for j in range(i + 1, len(qs))]
        if max_problems > 0:
            pairs = pairs[:max_problems]
        ok = 0
        for i, j in pairs:
            status, steps, e, ms = neo.run(qs[i], qs[j], dt, tmax)
            ok += status == "success"
            rows.append([scene, i, j, status, steps, f"{e:.4f}", f"{ms:.2f}"])
            print(f"[neo] {scene:12s} q{i}->q{j}: {status:13s} steps={steps:4d}"
                  f" err={e:.4f} {ms:.1f} ms/step", flush=True)
        print(f"[neo] SCENE {scene}: {ok}/{len(pairs)} succeeded"
              f" ({len(obstacles)} obstacles; paper: {PAPER.get(scene, '-')})",
              flush=True)
        total_ok += ok
        total += len(pairs)

    with open(out_csv, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["scene", "i", "j", "status", "steps", "final_err", "ms_per_step"])
        w.writerows(rows)
    rate = 100.0 * total_ok / max(total, 1)
    print(f"[neo] TOTAL: {total_ok}/{total} = {rate:.1f}% "
          f"(paper NEO: {PAPER['total']}); per-problem results in {out_csv}")
    passed = total > 0 and total_ok > 0
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
