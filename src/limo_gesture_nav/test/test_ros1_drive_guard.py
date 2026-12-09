from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import pytest


SOURCE = Path(__file__).parents[1] / 'scripts/limo_ros1_drive_guard.py'
SPEC = spec_from_file_location('limo_ros1_drive_guard', SOURCE)
GUARD = module_from_spec(SPEC)
SPEC.loader.exec_module(GUARD)


def command(gate, now, linear, angular, *, age=0.0, ready=True):
    epoch = 1_800_000_000_000_000_000
    gate.receive(epoch + round(1e9 * (now - age)), linear, angular,
                 now, epoch + round(1e9 * now), ready)


@pytest.mark.parametrize('mode,output', [('verify', (0.0, 0.0)), ('drive', (0.25, -0.8))])
def test_drive_gate_needs_zero_and_expires_without_fresh_commands(mode, output):
    gate = GUARD.DriveGate(mode)
    command(gate, 0.0, 0.4, -1.0)
    assert gate.tick(0.0, True) == GUARD.STOP
    command(gate, 0.05, 0.0, 0.0)
    command(gate, 0.1, 0.4, -1.0)
    assert gate.state == 'active'
    assert gate.tick(0.1, True) == output
    assert gate.tick(0.36, True) == GUARD.STOP
    assert gate.state == 'timeout'
    assert gate.stop_epoch == 1
    command(gate, 0.4, 0.1, 0.0)
    assert gate.tick(0.4, True) == GUARD.STOP


def test_stop_and_fault_disable_the_last_nonzero_command():
    gate = GUARD.DriveGate('drive')
    command(gate, 0, 0.0, 0.0)
    command(gate, 0.05, 0.1, 0.0)
    command(gate, 0.1, 0.0, 0.0)
    assert gate.tick(0.1, True) == GUARD.STOP
    assert gate.state == 'stop'
    command(gate, 0.15, 0.1, 0.0)
    assert gate.tick(0.16, False) == GUARD.STOP
    assert gate.state == 'base_not_ready'


def test_stale_or_invalid_packets_require_a_new_zero():
    gate = GUARD.DriveGate('drive')
    command(gate, 0, 0.0, 0.0)
    command(gate, 0.1, 0.1, 0.0)
    command(gate, 0.4, 0.2, 0.0, age=0.3)
    assert gate.tick(0.4, True) == GUARD.STOP
    command(gate, 0.45, 0.2, 0.0)
    assert gate.tick(0.45, True) == GUARD.STOP
    command(gate, 0.5, 0.0, 0.0)
    command(gate, 0.55, float('nan'), 0.0)
    assert gate.state == 'invalid'
    assert gate.tick(0.55, True) == GUARD.STOP
