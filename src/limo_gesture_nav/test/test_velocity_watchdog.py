from types import SimpleNamespace

from geometry_msgs.msg import Twist

from limo_gesture_nav import velocity_watchdog_node as watchdog


def test_stopped_output_keeps_its_heartbeat_through_mux_handoff(monkeypatch):
    messages = []
    node = SimpleNamespace(last_input=None, stopped=True,
                           output=SimpleNamespace(publish=messages.append))
    monkeypatch.setattr(watchdog, 'monotonic', lambda: 1.0)
    watchdog.VelocityWatchdog.forward(node, Twist())
    monkeypatch.setattr(watchdog, 'monotonic', lambda: 1.05)
    watchdog.VelocityWatchdog.watchdog(node)
    assert len(messages) == 2
    assert all(msg.linear.x == msg.angular.z == 0.0 for msg in messages)


def test_watchdog_does_not_repeat_a_nonzero_output(monkeypatch):
    messages = []
    node = SimpleNamespace(last_input=None, stopped=True,
                           output=SimpleNamespace(publish=messages.append))
    command = Twist()
    command.linear.x = 0.12
    monkeypatch.setattr(watchdog, 'monotonic', lambda: 1.0)
    watchdog.VelocityWatchdog.forward(node, command)
    monkeypatch.setattr(watchdog, 'monotonic', lambda: 1.1)
    watchdog.VelocityWatchdog.watchdog(node)
    assert [msg.linear.x for msg in messages] == [0.12]
    monkeypatch.setattr(watchdog, 'monotonic', lambda: 1.31)
    watchdog.VelocityWatchdog.watchdog(node)
    watchdog.VelocityWatchdog.watchdog(node)
    assert [msg.linear.x for msg in messages] == [0.12, 0.0, 0.0]
