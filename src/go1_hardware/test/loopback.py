"""Verify the C++ receiver inside a Docker container with --network none."""

import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
from time import monotonic, sleep

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from unitree_go.msg import LowState


def frame(tick, *, gyro=0.25, header=b'\xfe\xef\xff'):
    packet = bytearray(807)
    packet[:3] = header
    struct.pack_into('<f', packet, 22, 1)
    struct.pack_into('<f', packet, 38, gyro)
    for index in range(12):
        struct.pack_into('<Bffhh', packet, 75 + 32 * index, 10, index / 16, -0.5, -2, -128)
    struct.pack_into('<i', packet, 719, -1234)
    packet[729] = 100
    struct.pack_into('<h', packet, 739, -12)
    struct.pack_into('<I', packet, 755, tick)

    crc = 0xffffffff
    for (word,) in struct.iter_unpack('<I', packet[:800]):
        for bit in reversed(range(32)):
            feedback = (crc >> 31) ^ ((word >> bit) & 1)
            crc = (crc << 1) & 0xffffffff
            if feedback:
                crc ^= 0x04c11db7
    struct.pack_into('<I', packet, 803, crc)
    return bytes(packet)


def verify(listener, states, peer, other, destination, process):
    def wait_for(predicate, seconds=4):
        deadline = monotonic() + seconds
        while not predicate() and monotonic() < deadline:
            rclpy.spin_once(listener, timeout_sec=0.02)
        return predicate()

    def emit(packet):
        peer.sendto(packet, destination)

    def expect_tick(tick):
        assert wait_for(lambda: states and states[-1].tick == tick), tick
        return states[-1]

    assert wait_for(lambda: listener.count_publishers('/lowstate') == 1), 'no publisher'

    damaged = bytearray(frame(0xfffffffc))
    damaged[22] ^= 1
    emit(damaged)
    emit(frame(0xfffffffc, header=b'\xfe\xef\x00'))
    emit(frame(0xfffffffc, gyro=float('nan')))
    emit(frame(0xfffffffc) + bytes(13))
    emit(frame(0xfffffffc) + b'\xfe\xef' + bytes(12))
    other.sendto(frame(0xfffffffc), destination)
    assert not wait_for(lambda: states, seconds=0.3), 'malformed or unexpected sender'

    os.kill(process.pid, signal.SIGSTOP)
    try:
        _, status = os.waitpid(process.pid, os.WUNTRACED)
        assert os.WIFSTOPPED(status)
        emit(frame(0xfffffffc))
        sleep(0.3)
    finally:
        os.kill(process.pid, signal.SIGCONT)
    assert not wait_for(lambda: states, seconds=0.3), 'stale frame'

    emit(frame(0xffffffff) + b'\xfe\xef' + bytes(11))
    first = expect_tick(0xffffffff)
    assert list(first.imu_state.quaternion) == [1, 0, 0, 0]
    assert list(first.imu_state.gyroscope) == [0.25, 0, 0]
    for index, motor in enumerate(first.motor_state[:12]):
        assert (motor.mode, motor.q, motor.dq, motor.ddq, motor.tau_est) == (
            10, index / 16, -0.5, -2, -0.5
        )
    assert first.bms_state.current == -1234
    assert first.bms_state.cell_vol[0] == 3200
    assert first.foot_force[0] == -12

    emit(frame(0xffffffff))
    emit(frame(0xfffffffe))
    assert not wait_for(lambda: len(states) != 1, seconds=0.3), 'duplicate or old tick'
    emit(frame(0))
    expect_tick(0)
    assert not wait_for(lambda: len(states) != 2, seconds=0.3), 'unexpected publication'


def main():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
        peer.bind(('127.0.0.1', 0))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as local:
            local.bind(('127.0.0.1', 0))
            destination = local.getsockname()
        peer.setblocking(False)

        executable = Path(get_package_prefix('go1_hardware')) / 'lib/go1_hardware/go1_telemetry'
        rclpy.init()
        listener = rclpy.create_node('test_go1_loopback')
        states = []
        listener.create_subscription(
            LowState, '/lowstate', states.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        try:
            with subprocess.Popen([
                str(executable), '--ros-args', '-p', 'local_ip:=127.0.0.1',
                '-p', 'peer_ip:=127.0.0.1', '-p', f'local_port:={destination[1]}',
                '-p', f'peer_port:={peer.getsockname()[1]}', '-p', 'state_timeout_ms:=100',
            ]) as process:
                try:
                    verify(listener, states, peer, other, destination, process)
                finally:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        raise
                assert process.returncode == 0, process.returncode
        finally:
            listener.destroy_node()
            rclpy.shutdown()

        try:
            unexpected = peer.recv(1024)
        except BlockingIOError:
            print('PASS: LowState mapping and filtering; no UDP sent to controller endpoint')
        else:
            raise AssertionError(f'Unexpected outbound UDP datagram: {unexpected.hex()}')


if __name__ == '__main__':
    main()
