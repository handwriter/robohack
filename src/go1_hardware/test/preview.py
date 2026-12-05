from math import isfinite
from pathlib import Path
import signal
import subprocess
from time import monotonic, time_ns

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from unitree_go.msg import LowState


NAMESPACE = '/go1_t3_preview_test'
LOWSTATE = f'{NAMESPACE}/lowstate'
PREVIEW = f'{NAMESPACE}/go1_t3_preview'


class Fixture:
    def __init__(self, node):
        self.node = node
        self.status = None
        self.targets = []
        self.tick = 0
        recent = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = node.create_publisher(LowState, LOWSTATE, recent)
        self.command_pub = node.create_publisher(TwistStamped, f'{PREVIEW}/cmd_vel', recent)
        node.create_subscription(JointState, f'{PREVIEW}/targets', self.targets.append, recent)
        node.create_subscription(String, f'{PREVIEW}/status', self.set_status, latched)

    def set_status(self, message):
        self.status = message.data

    def send_state(self, *, duplicate=False):
        if not duplicate:
            self.tick += 1
        state = LowState()
        state.tick = self.tick
        state.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
        for motor, position in zip(state.motor_state, [0.0, 0.9, -1.8] * 4):
            motor.q = position
        self.state_pub.publish(state)

    def send_command(self, stamp=None, speed=0.4):
        command = TwistStamped()
        command.header.stamp.sec, command.header.stamp.nanosec = divmod(
            time_ns() if stamp is None else stamp, 1_000_000_000
        )
        command.twist.linear.x = speed
        self.command_pub.publish(command)

    def pump(self, seconds, *, state=False, duplicate=False, command=False, until=None):
        next_input = monotonic()
        deadline = next_input + seconds
        while monotonic() < deadline:
            if until and until():
                return True
            now = monotonic()
            if now >= next_input:
                if state:
                    self.send_state(duplicate=duplicate)
                if command:
                    self.send_command()
                next_input = now + 0.02
            rclpy.spin_once(self.node, timeout_sec=0.005)
        return bool(until and until())

    def wait_status(self, desired, **inputs):
        assert self.pump(2, until=lambda: self.status == desired, **inputs), (desired, self.status)

    def expect_silence(self, status, seconds, **inputs):
        self.pump(0.03, **inputs)
        assert self.status == status
        count = len(self.targets)
        self.pump(seconds, **inputs)
        assert self.status == status
        assert len(self.targets) == count


def verify(fixture):
    fixture.wait_status('waiting_for_lowstate')
    assert fixture.pump(
        3, until=lambda: fixture.state_pub.get_subscription_count() == 1
        and fixture.command_pub.get_subscription_count() == 1,
    )
    fixture.wait_status('waiting_for_cmd_vel', state=True)

    fixture.send_command(time_ns() - 2_000_000_000)
    fixture.expect_silence('waiting_for_cmd_vel', 0.08, state=True)
    fixture.send_command(time_ns() + 2_000_000_000)
    fixture.expect_silence('waiting_for_cmd_vel', 0.12, state=True)
    assert not fixture.targets

    fixture.send_command(time_ns() - 170_000_000)
    fixture.wait_status('preview', state=True)
    assert fixture.pump(0.08, state=True, until=lambda: bool(fixture.targets))
    sample = fixture.targets[-1]
    assert sample.name[0] == 'FR_hip_joint' and sample.name[-1] == 'RL_calf_joint'
    assert len(sample.name) == len(sample.position) == len(sample.velocity) == 12
    assert all(map(isfinite, [*sample.position, *sample.velocity]))
    fixture.pump(0.22, state=True)
    fixture.expect_silence('waiting_for_cmd_vel', 0.1, state=True)

    fixture.wait_status('preview', state=True, command=True)
    fixture.pump(0.05, state=True, duplicate=True, command=True)
    fixture.wait_status('waiting_for_lowstate', command=True)
    fixture.expect_silence('waiting_for_lowstate', 0.14, state=True, duplicate=True, command=True)

    queued_before_recovery = time_ns()
    fixture.wait_status('waiting_for_cmd_vel', state=True)
    fixture.send_command(queued_before_recovery)
    fixture.expect_silence('waiting_for_cmd_vel', 0.12, state=True)

    fixture.wait_status('preview', state=True, command=True)
    latest = time_ns()
    fixture.send_command(latest)
    fixture.pump(0.03, state=True)
    fixture.send_command(latest - 20_000_000, speed=float('nan'))
    fixture.pump(0.06, state=True)
    assert fixture.status == 'preview', 'an older command displaced a valid command'
    fixture.send_command(speed=float('nan'))
    assert fixture.pump(
        0.1, state=True, until=lambda: fixture.status == 'waiting_for_cmd_vel'
    ), 'invalid newest command did not stop the preview'
    fixture.expect_silence('waiting_for_cmd_vel', 0.08, state=True)

    publishers = fixture.node.get_publisher_names_and_types_by_node('go1_t3_preview', NAMESPACE)
    assert (f'{PREVIEW}/targets', ['sensor_msgs/msg/JointState']) in publishers, publishers
    assert all('unitree_go/msg/LowCmd' not in types for _, types in publishers), publishers


def main():
    prefix = Path(get_package_prefix('go1_hardware'))
    executable = prefix / 'lib/go1_hardware/go1_t3_preview'
    rclpy.init()
    node = rclpy.create_node('t3_preview_test', namespace=NAMESPACE)
    try:
        fixture = Fixture(node)
        with subprocess.Popen([
            str(executable), '--ros-args', '-r', f'__ns:={NAMESPACE}', '-r', f'/lowstate:={LOWSTATE}',
            '-p', 'state_timeout_ms:=140', '-p', 'command_timeout_ms:=320',
        ]) as process:
            try:
                verify(fixture)
            finally:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    raise
            assert process.returncode == 0, process.returncode
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print('PASS: stale/future commands, telemetry loss, duplicate ticks, recovery and preview output')


if __name__ == '__main__':
    main()
