#!/usr/bin/env python3
"""Train/evaluate the T3 feedback policy with headless MuJoCo rollouts.

No demonstration or simulator truth enters the policy. Truth is used only by
the offline environment for reward and metrics. Training is a rank-weighted,
diagonal evolution strategy for episodic reinforcement learning.
"""

import argparse
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys

for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
    os.environ[name] = '1'

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src' / 'go1_locomotion'), str(ROOT / 'go1_safety')]
from go1_locomotion.policy import (CONTROL_PERIOD, N_WEIGHTS, WEIGHT_SPEC,
                                   WalkingPolicy, decode, load_weights, orientation, wrap_angle)
from go1_safety.collision import CollisionChecker
from go1_safety.safety import SafetyFilter

MODEL_DIR = ROOT / 'go1_safety' / 'models' / 'unitree_go1'
CHECKPOINT = ROOT / 'src/go1_locomotion/policy/t3_weights.json'
SIM_STEP = 0.002
WARMUP = 1.5
TARGET = 3.0
TRAIN_SPEEDS = (0.25, 0.4, 0.55)
DEFAULT_SPEED = 0.4


class LimitsOnly:
    """Keep safety joint limits and slew, skip expensive collision queries in search."""

    def is_free(self, q):
        return True

    def safe_fraction(self, q0, q1):
        return 1.


class Environment:
    def __init__(self, full_safety=False, stress=False):
        self.model = model = mujoco.MjModel.from_xml_path(str(MODEL_DIR / 'scene.xml'))
        self.data = mujoco.MjData(model)
        model.opt.timestep = SIM_STEP
        # Use the scene's original force limits, but drive the transmissions
        # with low-level torque: tau_ff + kp*(q_ref-q) + kd*(dq_ref-dq).
        model.actuator_gaintype[:] = mujoco.mjtGain.mjGAIN_FIXED
        model.actuator_gainprm[:, 0] = 1
        model.actuator_biastype[:] = mujoco.mjtBias.mjBIAS_NONE
        model.actuator_biasprm[:] = 0
        model.actuator_ctrllimited[:] = False
        joint = model.actuator_trnid[:, 0]
        self.q_slice = model.jnt_qposadr[joint]
        self.dq_slice = model.jnt_dofadr[joint]
        self.feet = [model.geom(s).id for s in ('FR', 'FL', 'RR', 'RL')]
        self.mass = model.body_mass.copy()
        self.inertia = model.body_inertia.copy()
        self.damping = model.dof_damping.copy()
        self.safety_checker = CollisionChecker(str(MODEL_DIR)) if full_safety else LimitsOnly()
        self.stress = stress
        self.trunk = model.body('trunk').id

    def rollout(self, weights, seed, speed, seconds, stop_at_target=False):
        rng = np.random.default_rng(seed)
        m, d = self.model, self.data
        mass_scale = rng.uniform(*(0.75, 1.28) if self.stress else (0.85, 1.18))
        m.body_mass[self.trunk] = self.mass[self.trunk] * mass_scale
        m.body_inertia[self.trunk] = self.inertia[self.trunk] * mass_scale
        m.dof_damping[:] = self.damping * rng.uniform(*(0.15, 1.35) if self.stress else (0.45, 1.25))
        m.geom_friction[self.feet, 0] = rng.uniform(*(0.45, 1.15) if self.stress else (0.57, 1.05))
        mujoco.mj_setConst(m, d)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        roll0, pitch0 = rng.uniform(-0.055, 0.055, 2)
        yaw0 = rng.uniform(-math.pi, math.pi)
        q_yaw, q_roll, q_pitch = np.empty(4), np.empty(4), np.empty(4)
        mujoco.mju_axisAngle2Quat(q_yaw, (0., 0., 1.), yaw0)
        mujoco.mju_axisAngle2Quat(q_roll, (1., 0., 0.), roll0)
        mujoco.mju_axisAngle2Quat(q_pitch, (0., 1., 0.), pitch0)
        mujoco.mju_mulQuat(d.qpos[3:7], q_yaw, q_pitch)
        mujoco.mju_mulQuat(d.qpos[3:7], d.qpos[3:7].copy(), q_roll)
        d.qpos[2] += rng.uniform(-0.013, 0.05)
        d.qpos[self.q_slice] += rng.normal(0, 0.035, 12)
        if self.stress and seed % 4 == 0:
            # Bent-knee initial state, before the Safety Block pulls toward home.
            d.qpos[2] = rng.uniform(0.145, 0.205)
            d.qpos[self.q_slice] += np.tile((0., 0.28, -0.58), 4)
        mujoco.mj_forward(m, d)
        policy = WalkingPolicy(weights)
        safety = SafetyFilter(self.safety_checker)
        cmd = np.array([speed, 0., 0.])
        stand = np.zeros(3)
        direction = np.array([math.cos(yaw0), math.sin(yaw0)])
        side = np.array([-direction[1], direction[0]])
        start = d.qpos[:2].copy()
        warm_pos = start.copy()
        warm_direction = direction.copy()
        sample_steps = round(CONTROL_PERIOD / SIM_STEP)
        cmd_delay = int(rng.uniform(0.1, 0.75) / SIM_STEP)
        if self.stress:
            cmd_delay = int(rng.uniform(0.0, 1.62) / SIM_STEP)
        torque_scale = rng.uniform(0.8, 1.05) if self.stress else 1.
        warmup_steps = round(WARMUP / SIM_STEP)
        tilt_total = track_total = energy_total = 0.
        bad_steps = 0
        fallen = False
        scored = False
        max_bad_steps = 0
        min_height = float('inf')
        max_tilt = 0.

        for step in range(round((seconds + WARMUP) / SIM_STEP)):
            if step % sample_steps == 0:
                q, dq, quat, gyro = d.qpos[self.q_slice], d.qvel[self.dq_slice], d.qpos[3:7], d.qvel[3:6]
                if self.stress:
                    q = q + rng.normal(0., 0.002, 12)
                    dq = dq + rng.normal(0., 0.03, 12)
                    gyro = gyro + rng.normal(0., 0.02, 3)
                out = policy.step(CONTROL_PERIOD, q, dq, quat, gyro, cmd if step >= cmd_delay else stand)
                safety.command(out.q, out.dq, out.tau, np.full(12, out.kp), np.full(12, out.kd))
            safety.tick()
            q_ref, dq_ref, tau, kp, kd = safety.output()
            d.ctrl[:] = torque_scale * (tau + kp * (q_ref - d.qpos[self.q_slice]) + kd * (dq_ref - d.qvel[self.dq_slice]))
            mujoco.mj_step(m, d)
            if step % sample_steps != sample_steps - 1:
                continue
            roll, pitch, yaw = orientation(d.qpos[3:7])
            tilt = max(abs(roll), abs(pitch))
            height = float(d.qpos[2])
            min_height = min(min_height, height)
            max_tilt = max(max_tilt, tilt)
            bad_steps = bad_steps + sample_steps if height < 0.16 or tilt > math.radians(50) else 0
            max_bad_steps = max(bad_steps, max_bad_steps)
            if bad_steps * SIM_STEP > 0.5:
                fallen = True
                break
            if step + 1 <= warmup_steps:
                warm_pos = d.qpos[:2].copy()
                warm_direction[:] = (math.cos(yaw), math.sin(yaw))
                continue
            v = d.qvel[:2] @ direction
            track_total += abs(v - speed) * CONTROL_PERIOD
            tilt_total += (roll*roll + pitch*pitch + 0.15*wrap_angle(yaw - yaw0)**2) * CONTROL_PERIOD
            energy_total += np.mean(np.abs(d.actuator_force * d.qvel[self.dq_slice])) * CONTROL_PERIOD
            if (d.qpos[:2] - warm_pos) @ warm_direction >= TARGET:
                scored = True
                if stop_at_target:
                    break

        delta = d.qpos[:2] - start
        elapsed = (step + 1) * SIM_STEP
        scored_distance = float((d.qpos[:2] - warm_pos) @ warm_direction)
        # Dense reward encourages commanded forward velocity and penalizes
        # drift, tilt, energy and early termination. It is not a runtime input.
        reward = (float(delta @ direction) - 0.9*abs(delta @ side) - 0.9*track_total
                  - 2.0*tilt_total - 0.012*energy_total - (4.0 + seconds + WARMUP - elapsed if fallen else 0.0))
        return dict(seed=seed, speed_mps=speed, reward=float(reward), sim_s=elapsed,
                    forward_m=scored_distance, lateral_m=float(delta @ side), min_height_m=min_height,
                    max_tilt_deg=math.degrees(max_tilt), max_violation_s=max_bad_steps * SIM_STEP,
                    fallen=fallen, success=bool(scored and not fallen))


def write_checkpoint(path, weights):
    data = dict(format='go1-structured-policy-v1', parameters=[s[0] for s in WEIGHT_SPEC],
                weights=weights.tolist(), decoded=dict(zip((s[0] for s in WEIGHT_SPEC), decode(weights).tolist())))
    with path.open('w', encoding='utf-8') as file:
        print(json.dumps(data, indent=2), file=file)


def log(data):
    print(json.dumps(data, sort_keys=True), flush=True)


_ENV = None


def init_worker(full_safety, stress):
    global _ENV
    _ENV = Environment(full_safety, stress)


def run_candidate(args):
    weights, episodes, seconds, stop = args
    return [_ENV.rollout(weights, seed, speed, seconds, stop) for seed, speed in episodes]


def score(results):
    rewards = np.array([r['reward'] for r in results])
    return float(0.7 * rewards.mean() + 0.3 * rewards.min())


def train(args):
    rng = np.random.default_rng(args.seed)
    center = load_weights(args.initial) if args.initial else np.zeros(N_WEIGHTS)
    sigma = np.full(N_WEIGHTS, args.sigma)
    best = center.copy()
    training_seeds = rng.integers(0, 1 << 31, args.generations * len(TRAIN_SPEEDS)).reshape(-1, len(TRAIN_SPEEDS))
    validation = [(40001 + 7*i, s) for i, s in enumerate(TRAIN_SPEEDS * 2)]
    log(dict(event='config', algorithm='rank-weighted diagonal evolution strategy', seed=args.seed,
             generations=args.generations, population=args.population, sigma=args.sigma,
             seconds=args.seconds, train_speeds_mps=TRAIN_SPEEDS, validation=validation,
             full_safety=args.full_safety, stress=args.stress,
             initial_weights=center.tolist(), mujoco=mujoco.__version__))
    with ProcessPoolExecutor(max_workers=args.workers, initializer=init_worker,
                             initargs=(args.full_safety, args.stress)) as pool:
        prior = next(pool.map(run_candidate, [(center, validation, args.seconds, False)]))
        best_score = score(prior)
        log(dict(event='prior', score=best_score, episodes=prior))
        for gen, seeds in enumerate(training_seeds, 1):
            trials = list(zip(map(int, seeds), TRAIN_SPEEDS))
            pop = np.vstack((center, best, np.clip(center + rng.normal(size=(args.population-2, N_WEIGHTS)) * sigma, -1., 1.)))
            results = list(pool.map(run_candidate, [(w, trials, args.seconds, False) for w in pop]))
            scores = [score(r) for r in results]
            n_elite = max(2, len(pop) // 5)
            elite = pop[np.argsort(scores)[::-1][:n_elite]]
            rank = np.log(n_elite + 0.5) - np.log(np.arange(1, n_elite + 1))
            rank /= rank.sum()
            new_center = rank @ elite
            sigma = np.clip(0.82*sigma + 0.18*np.sqrt(rank @ (elite - new_center)**2), 0.075, 0.5)
            center = 0.30*center + 0.70*new_center
            validation_pop = [elite[0], center]
            validation_results = list(pool.map(run_candidate, [(w, validation, args.seconds, False) for w in validation_pop]))
            for w, runs in zip(validation_pop, validation_results):
                candidate_score = score(runs)
                if candidate_score > best_score:
                    best, best_score = w.copy(), candidate_score
                    write_checkpoint(args.checkpoint, best)
                    log(dict(event='checkpoint', generation=gen, score=best_score, weights=best.tolist(), episodes=runs))
            log(dict(event='generation', generation=gen, train_best=max(scores),
                     train_mean=float(np.mean(scores)), validation_best=best_score,
                     sigma_mean=float(sigma.mean()), batch=trials))
        write_checkpoint(args.checkpoint, best)


def evaluate(args):
    weights = load_weights(args.checkpoint) if not args.prior else np.zeros(N_WEIGHTS)
    episodes = [(args.seed + i, args.speed) for i in range(args.episodes)]
    with ProcessPoolExecutor(max_workers=args.workers, initializer=init_worker,
                             initargs=(args.full_safety, args.stress)) as pool:
        jobs = [(weights, [ep], args.seconds, not args.keep_walking) for ep in episodes]
        results = [r[0] for r in pool.map(run_candidate, jobs)]
    for run in results:
        log(run)
    log(dict(event='evaluation', success=sum(r['success'] for r in results), episodes=len(results),
             full_safety=args.full_safety, stress=args.stress, speed=args.speed, time_limit_s=args.seconds,
             stop_at_target=not args.keep_walking,
             prior=args.prior, weights=weights.tolist(), mujoco=mujoco.__version__))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    t = sub.add_parser('train')
    t.add_argument('--generations', type=int, default=22)
    t.add_argument('--population', type=int, default=24)
    t.add_argument('--sigma', type=float, default=0.35)
    t.add_argument('--initial', type=Path)
    t.set_defaults(func=train, seconds=5., seed=281126)
    e = sub.add_parser('eval')
    e.add_argument('--episodes', type=int, default=10)
    e.add_argument('--speed', type=float, default=DEFAULT_SPEED)
    e.add_argument('--prior', action='store_true')
    e.add_argument('--keep-walking', action='store_true', help='run to time limit even after reaching 3 m')
    e.set_defaults(func=evaluate, seconds=90., seed=50001)
    for p in (t, e):
        p.add_argument('--checkpoint', type=Path, default=CHECKPOINT)
        p.add_argument('--seed', type=int)
        p.add_argument('--seconds', type=float)
        p.add_argument('--workers', type=int, default=min(6, os.cpu_count() or 1))
        p.add_argument('--full-safety', action='store_true')
        p.add_argument('--stress', action='store_true', help='use wider dynamics and reset randomization')
    args = parser.parse_args()
    if args.workers < 1 or args.seconds <= 0:
        parser.error('positive workers and seconds required')
    if args.mode == 'train' and (args.population < 4 or args.generations < 1 or args.sigma <= 0):
        parser.error('population >= 4, generations >= 1 and sigma > 0 required')
    if args.mode == 'eval' and (args.episodes < 1 or not 0.1 <= args.speed <= 0.6):
        parser.error('positive episodes and speed in [0.1, 0.6] required')
    args.func(args)


if __name__ == '__main__':
    main()
