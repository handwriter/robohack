#!/usr/bin/env python3
"""Генерирует эталонные пакеты FreeDog для теста test/freedog_wire_test.cpp.

Использует код форка FreeDog как эталон: highCmd.buildCmd(), genCrc(), encryptCrc()
и highState.parseData(). Сериализация LowCmd повторяет encode_native_command() из
ucl/unitree_safety.py; значения приводятся к float32, как в объектах Unitree SDK.

    python3 tools/freedog_wire_vectors.py /path/to/free-dog-unitree-safety test/freedog_wire_vectors.hpp
"""

import struct
import sys
from pathlib import Path
from types import SimpleNamespace


def f32(value):
    return struct.unpack('<f', struct.pack('<f', value))[0]


def cpp_float(value):
    return f'{f32(value)!r}f'


def cpp_bytes(name, data):
    rows = []
    for start in range(0, len(data), 16):
        rows.append('  ' + ', '.join(f'0x{byte:02x}' for byte in data[start:start + 16]))
    return (f'inline constexpr std::array<std::uint8_t, {len(data)}> {name}{{{{\n'
            + ',\n'.join(rows) + '\n}};\n')


HIGH_CASES = [
    dict(),
    dict(mode=2, gait=1, speed=0, foot=0.08, body=-0.05, position=(1.5, -2.0),
         euler=(0.01, 0.02, -0.03), velocity=(0.35, -0.1), yaw=0.2),
    dict(mode=1),
    dict(mode=2, gait=1, velocity=(-0.6, 0.0), yaw=-0.6),
]

LOW_SERVO = [
    # mode, q, dq, tau, Kp, Kd
    (10, 0.0, 0.0, 0.0, 20.0, 0.5),
    (10, 0.67, 0.1, -1.5, 20.03, 0.53),
    (10, -1.3, -0.2, 0.3, 40.0, 1.0),
    (10, -0.05, 0.0, -0.0039, 0.0, 0.0),
    (10, 0.9, 1.5, 2.25, 25.5, 0.75),
    (10, -2.7, -3.0, 33.5, 100.0, 5.0),
    (10, 0.1, 0.0, -33.5, 1.99, 0.06),
    (10, 0.7, 0.0, 0.0, 20.0, 0.5),
    (10, -1.4, 0.0, 0.0, 20.0, 0.5),
    (10, 0.0, 0.0, 0.0, 20.0, 0.5),
    (10, 0.7, 0.0, 0.0, 20.0, 0.5),
    (10, -1.4, 0.0, 0.0, 20.0, 0.5),
]


def high_command(highCmd, MotorModeHigh, GaitType, case):
    cmd = highCmd()
    cmd.mode = MotorModeHigh(case.get('mode', 0))
    cmd.gaitType = GaitType(case.get('gait', 0))
    cmd.speedLevel = case.get('speed', 0)
    cmd.footRaiseHeight = case.get('foot', 0.0)
    cmd.bodyHeight = case.get('body', 0.0)
    cmd.position = list(case.get('position', (0.0, 0.0)))
    cmd.euler = list(case.get('euler', (0.0, 0.0, 0.0)))
    cmd.velocity = list(case.get('velocity', (0.0, 0.0)))
    cmd.yawSpeed = case.get('yaw', 0.0)
    return bytes(cmd.buildCmd())


def cpp_high_case(case):
    position = case.get('position', (0.0, 0.0))
    euler = case.get('euler', (0.0, 0.0, 0.0))
    velocity = case.get('velocity', (0.0, 0.0))
    return ('  {{static_cast<HighMode>({}), static_cast<GaitType>({}), {}, {}, {}, '
            '{{{}, {}}}, {{{}, {}, {}}}, {{{}, {}}}, {}}}').format(
        case.get('mode', 0), case.get('gait', 0), case.get('speed', 0),
        cpp_float(case.get('foot', 0.0)), cpp_float(case.get('body', 0.0)),
        *map(cpp_float, position), *map(cpp_float, euler), *map(cpp_float, velocity),
        cpp_float(case.get('yaw', 0.0)))


def low_packet(genCrc, encryptCrc, motors):
    """Повтор encode_native_command() с float32-полями, как у Unitree LowCmd."""
    wire = struct.Struct('<BffhHHIII')
    packet = bytearray(614)
    struct.pack_into('<4B4IH', packet, 0, 0xFE, 0xEF, 0xFF, 0, 0, 0, 0, 0, 0xC03A)
    for index, motor in enumerate(motors):
        mode, q, dq, tau, kp, kd = motor
        q, dq, tau, kp, kd = map(f32, (q, dq, tau, kp, kd))
        wire.pack_into(packet, 22 + index * wire.size, mode, q, dq,
                       int(tau * 256), int(kp * 32), int(kd * 16), 0, 0, 0)
    words = len(packet) // 4 - 1
    packet[-4:] = encryptCrc(genCrc(bytes(packet[:words * 4])))
    return bytes(packet)


def high_state_frame(genCrc):
    """Синтетический HighState в раскладке Unitree SDK 3.8 с правильным CRC."""
    packet = bytearray(1087)
    packet[0:2] = b'\xfe\xef'
    packet[2] = 0x00
    imu = [1.0, 0.01, -0.02, 0.03, 0.1, -0.2, 0.3, 0.4, 0.5, 9.8, 0.05, -0.04, 1.2]
    struct.pack_into('<13fb', packet, 22, *imu, 35)
    for index in range(20):
        base = 75 + index * 38
        struct.pack_into('<B7fb2I', packet, base, 10, 0.1 * index - 1.0, 0.01 * index,
                         0.0, -0.5 + 0.05 * index, 0.0, 0.0, 0.0, 30 + index, 0, 0)
    packet[835 + 3] = 87
    struct.pack_into('<4h4h', packet, 869, 10, 20, 30, 40, -1, -2, -3, -4)
    struct.pack_into('<BfBf3ff3ff4f', packet, 885, 2, 0.5, 1, 0.08,
                     1.25, -0.75, 0.3, 0.28, 0.4, -0.05, 0.0, 0.15, 0.6, 0.7, 0.8, 0.9)
    for foot in range(4):
        struct.pack_into('<3f', packet, 943 + foot * 12, 0.1 * foot, -0.1, -0.3)
        struct.pack_into('<3f', packet, 991 + foot * 12, 0.0, 0.01 * foot, 0.0)
    packet[1083:1087] = genCrc(bytes(packet[:1080]))
    return bytes(packet)


def main():
    freedog, output = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
    sys.path.insert(0, str(freedog))
    from ucl.common import encryptCrc, genCrc
    from ucl.enums import GaitType, MotorModeHigh
    from ucl.highCmd import highCmd
    from ucl.highState import highState

    high_packets = [high_command(highCmd, MotorModeHigh, GaitType, case) for case in HIGH_CASES]
    for packet in high_packets:
        assert len(packet) == 129

    stop = [(10, 2.146e9, 16000.0, 0.0, 0.0, 0.0)] * 8
    startup = low_packet(genCrc, encryptCrc, [(0, 0.0, 0.0, 0.0, 0.0, 0.0)] * 20)
    servo = low_packet(genCrc, encryptCrc, LOW_SERVO + stop)

    frame = high_state_frame(genCrc)
    reference = highState()
    reference.parseData(frame)
    # Поля начиная с 835 байта сверяются с разбором FreeDog.
    assert reference.mode == 2 and reference.gaitType == 1
    assert abs(reference.position[0] - 1.25) < 1e-6 and abs(reference.velocity[0] - 0.4) < 1e-6
    assert abs(reference.yawSpeed - 0.15) < 1e-6 and reference.footForce[3] == 40

    lines = [
        '// Сгенерировано tools/freedog_wire_vectors.py из форка FreeDog. Не редактировать вручную.',
        '#pragma once', '', '#include <array>', '#include <cstdint>', '',
        '#include "freedog_wire.hpp"', '', 'namespace freedog_vectors', '{', '',
        'using go1_hardware::freedog::GaitType;',
        'using go1_hardware::freedog::HighCommand;',
        'using go1_hardware::freedog::HighMode;', '',
        f'inline const std::array<HighCommand, {len(HIGH_CASES)}> HIGH_COMMANDS{{{{',
        ',\n'.join(cpp_high_case(case) for case in HIGH_CASES),
        '}};', '',
    ]
    for index, packet in enumerate(high_packets):
        lines.append(cpp_bytes(f'HIGH_PACKET_{index}', packet))
    lines.append('inline constexpr double LOW_SERVO[12][6] = {')
    lines.append(',\n'.join('  {' + ', '.join(repr(float(v)) for v in motor) + '}'
                            for motor in LOW_SERVO))
    lines.append('};\n')
    lines.append(cpp_bytes('LOW_STARTUP_PACKET', startup))
    lines.append(cpp_bytes('LOW_SERVO_PACKET', servo))
    lines.append(cpp_bytes('HIGH_STATE_FRAME', frame))
    lines.append('}  // namespace freedog_vectors')
    output.write_text('\n'.join(lines) + '\n', encoding='utf-8', newline='\n')


if __name__ == '__main__':
    main()
