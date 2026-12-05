import io
from pathlib import Path
import subprocess
import sys

import numpy as np

PACKAGE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PACKAGE))

from go1_locomotion.policy import CONTROL_PERIOD, HOME, WalkingPolicy, decode, load_weights


def manoeuvres():
    for speed, steps in (
        ((0.0, 0.0, 0.0), 120),
        ((0.4, 0.0, 0.0), 180),
        ((0.0, 0.0, 0.5), 170),
        ((0.4, 0.0, 0.11), 200),
        ((0.0, 0.0, 0.0), 180),
    ):
        for _ in range(steps):
            yield CONTROL_PERIOD, HOME, np.zeros(12), (1, 0, 0, 0), (0, 0, 0), speed


def variable_observations():
    rng = np.random.default_rng(625)
    for index in range(480):
        if index in (160, 320):
            yield None
        yaw = 2.8 + index * 0.013
        values = np.array([np.cos(yaw / 2), 0.04, -0.02, np.sin(yaw / 2)])
        dt = (0.0007, 0.005, 0.007, 0.045)[index % 4]
        yield (
            dt, HOME + rng.uniform(-0.9, 0.9, 12), rng.uniform(-8, 8, 12),
            values, rng.uniform(-0.8, 0.8, 3), rng.uniform(-1.1, 1.1, 3),
        )


def compare(runner, weights, trajectory):
    policy = WalkingPolicy(weights)
    input_lines = [' '.join(map(str, decode(weights)))]
    expected = []
    for step in trajectory:
        if step is None:
            policy.reset()
            input_lines.append('reset')
            continue
        dt, q, dq, quaternion, gyro, velocity = step
        fields = (dt, *q, *dq, *quaternion, *gyro, *velocity)
        input_lines.append('step ' + ' '.join(map(str, fields)))
        targets = policy.step(*step)
        expected.append([*targets.q, *targets.dq, *targets.tau, targets.kp, targets.kd])

    completed = subprocess.run(
        runner, input='\n'.join(input_lines) + '\n', text=True, stdout=subprocess.PIPE,
        check=True, timeout=60,
    )
    actual = np.loadtxt(io.StringIO(completed.stdout))
    np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-10)
    print(f'{len(expected)} steps, max absolute error {np.max(np.abs(actual - expected)):.2e}')


if __name__ == '__main__':
    checkpoint = load_weights(PACKAGE / 'policy' / 't3_weights.json')
    compare(sys.argv[1:], checkpoint, manoeuvres())
    compare(sys.argv[1:], checkpoint, variable_observations())
