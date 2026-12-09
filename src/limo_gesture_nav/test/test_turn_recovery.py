from math import pi
from types import SimpleNamespace

from geometry_msgs.msg import Twist
import numpy as np
import pytest

from limo_gesture_nav.behavior_manager_node import BehaviorManager
from limo_gesture_nav.exploration_node import Explorer
from limo_gesture_nav.rear_clearance import RearClearance
from limo_gesture_nav.turn_recovery import (
    TURN_RADIUS, SurveyScan, checked_turn_area, clear_return_corridor,
    close_orbbec_object, recent_return_point, surveyed_free,
)


def grid():
    position = SimpleNamespace(x=-2., y=-2.)
    info = SimpleNamespace(origin=SimpleNamespace(position=position), resolution=.04, width=100, height=100)
    return info, np.zeros((100, 100), dtype=np.int8)


def view(pose):
    return SurveyScan(8., pose, -pi/2, pi/360, .05, 8., np.full(361, 2.))


def test_recent_forward_scan_must_cover_entire_swept_turn_area():
    room = grid()
    pose = 0., 0., 0.
    scan = 9., np.array([2.]), np.array([0.])
    area = checked_turn_area(room, pose, scan, TURN_RADIUS)
    assert area is not None
    assert not surveyed_free([view((.09, 0., 0.))], area)
    assert surveyed_free([view((-.48, 0., 0.)), view((.09, 0., 0.))], area)
    assert checked_turn_area(room, pose, (9., np.array([.20]), np.array([.15])), TURN_RADIUS) is None
    room[1][49, 45] = -1
    assert checked_turn_area(room, pose, scan, TURN_RADIUS) is None


def test_turn_requires_a_straight_recent_approach_and_a_fresh_forward_view_afterward():
    trail = [(-.43, 0.), (-.35, 0.), (-.22, 0.), (-.11, .012), (-.02, 0.)]
    assert recent_return_point(trail, (0., 0., 0.)) == (-.35, 0.)
    trail[3] = (-.11, .16)
    assert recent_return_point(trail, (0., 0., 0.)) is None
    scout = 9., np.array([2.]), np.array([0.])
    turned = (0., 0., pi)
    assert clear_return_corridor(grid(), turned, (-.35, 0.), scout, view((-.09, 0., pi)))
    assert not clear_return_corridor(grid(), (0., 0., 0.), (-.35, 0.), scout, view((.09, 0., 0.)))
    assert not clear_return_corridor(grid(), turned, (-.35, 0.),
                                     (9., np.array([.48]), np.array([.04])), view((-.09, 0., pi)))


@pytest.mark.parametrize('observation,expected_goal', [(None, False), ('near', False), ('clear', True)])
def test_initial_turn_is_requested_only_with_recent_orbbec_clearance(observation, expected_goal):
    goals, leases, events = [], [], []
    explorer = SimpleNamespace(
        state='WAIT_REAR', return_declined=False, return_wait_since=7.,
        odom=(9., 0., 0., 0., 0.), return_trail=[(7., (-.34, 0.)), (8., (-.2, 0.))],
        grid=grid(), scan=(9., np.array([2.]), np.array([0.])),
        return_views=[view((-.48, 0., 0.))], turn_radius=TURN_RADIUS,
        return_target=None, stuck_recovery=False, stall_sites=[],
        orbbec_clear=lambda: observation == 'clear',
        publish_return_clear=lambda phase, clear=True: leases.append((phase, clear)),
        make_goal=lambda target: target, turn_goal=SimpleNamespace(publish=goals.append),
        event=SimpleNamespace(publish=lambda m: events.append(m.data)),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    explorer.report_turn_unavailable = lambda pose: Explorer.report_turn_unavailable(explorer, pose)
    Explorer.check_return(explorer, 9., (0., 0., 0.))
    assert bool(goals) == expected_goal
    assert leases == [('TURN_BACK', expected_goal)]
    assert explorer.return_declined != expected_goal
    assert events == ([] if expected_goal else ['TURN_UNAVAILABLE'])


def test_near_orbbec_box_vetoes_a_return_without_treating_distant_objects_as_occupied():
    assert close_orbbec_object([{'front_candidate': True, 'bbox': [160, 220, 210, 145]}])
    assert not close_orbbec_object([{'front_candidate': True, 'bbox': [190, 180, 110, 82]}])
    assert not close_orbbec_object([{'front_candidate': False, 'bbox': [4, 140, 230, 230]}])


@pytest.mark.parametrize('turn_declined,rear_permitted,expected', [
    (False, True, []), (True, False, []), (True, True, ['BACKUP']),
])
def test_backward_recovery_waits_for_a_declined_turn_and_rear_permission(turn_declined, rear_permitted, expected):
    requested, stopped = [], []
    manager = SimpleNamespace(
        state='WAIT_REAR', exploration=True, turn_return=True, mapping_goals=True,
        turn_declined=turn_declined, rear_confirmed_until=0., rear_wait_reason=RearClearance.BLOCKED,
        queued=None, goal_in_flight=False, hold_until=0.,
        localization_ready=lambda _: True, stationary=lambda _: True,
        rear_clearance=lambda *_: RearClearance.CLEAR if rear_permitted else RearClearance.BLOCKED,
        retreat_permitted=lambda *_: rear_permitted,
        can_forward=lambda _: False, request=requested.append,
        stop_pub=SimpleNamespace(publish=stopped.append),
    )
    BehaviorManager.tick(manager)
    assert requested == expected
    assert len(stopped) == 1 and stopped[0].linear.x == stopped[0].angular.z == 0.


def test_recovery_output_is_rotation_only_or_slow_forward_never_reverse():
    output = []
    manager = SimpleNamespace(exploration=True, state='TURN_BACK', can_forward=lambda _: True,
                              nav_pub=SimpleNamespace(publish=output.append))
    command = Twist()
    command.angular.z = .8
    BehaviorManager.on_nav_velocity(manager, command)
    manager.state = 'RETURN_RECENT'
    command.angular.z = 0.
    command.linear.x = -.05
    BehaviorManager.on_nav_velocity(manager, command)
    command.linear.x = .05
    BehaviorManager.on_nav_velocity(manager, command)
    assert [(m.linear.x, m.angular.z) for m in output] == [(0., .4), (.05, 0.)]


def test_succeeded_turn_waits_for_forward_safety_before_releasing_navigation():
    commands = []
    manager = SimpleNamespace(state='TURN_BACK', goal_in_flight=True, cancel_requested=False,
                              goal_handle=object(), return_leases={'TURN_BACK': 5.},
                              return_target=(-.36, 0.), return_start=object(),
                              reached_return_goal=lambda: True, stop_pub=SimpleNamespace(publish=commands.append))
    manager.set_state = lambda state: setattr(manager, 'state', state)
    BehaviorManager.goal_finished(manager, True)
    assert manager.state == 'WAIT_RETURN' and not manager.return_leases
    assert manager.return_target == (-.36, 0.)
    assert commands[-1].linear.x == commands[-1].angular.z == 0.

    manager.state = 'RETURN_RECENT'
    BehaviorManager.goal_finished(manager, True)
    assert manager.state == 'IDLE' and manager.return_target is None


def test_interrupted_turn_cancels_motion_and_requires_fresh_rear_clearance():
    stopped = []
    manager = SimpleNamespace(
        state='TURN_BACK', turn_return=True, turn_declined=False, queued=None,
        rear_scan=object(), rear_confirmed_until=999., return_target=(.38, 0.), return_start=object(),
        return_leases={'TURN_BACK': 1.}, stop=stopped.append,
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    manager.wait_for_backup = lambda: BehaviorManager.wait_for_backup(manager)
    BehaviorManager.on_exploration_event(manager, SimpleNamespace(data='TURN_UNAVAILABLE'))
    assert stopped == ['WAIT_REAR'] and manager.turn_declined
    assert manager.rear_scan is None and manager.rear_confirmed_until == 0.
    assert not manager.return_leases and manager.return_target is None
    manager.state = 'PAUSED'
    BehaviorManager.on_exploration_event(manager, SimpleNamespace(data='TURN_UNAVAILABLE'))
    assert stopped == ['WAIT_REAR']


def test_forward_return_waits_for_a_scan_taken_after_the_rotation():
    goals, leases = [], []
    scan = view((-.09, 0., pi))
    scout = SimpleNamespace(
        state='WAIT_RETURN', grid=grid(), return_target=(-.35, 0.),
        scan=(9., np.array([2.]), np.array([0.])), orbbec_clear=lambda: True,
        return_views=[scan], return_wait_since=8.8, odom=(9., 0., 0., 0., 0.),
        publish_return_clear=lambda phase, clear=True: leases.append((phase, clear)),
        make_goal=lambda target: target, return_goal=SimpleNamespace(publish=goals.append),
    )
    Explorer.check_return(scout, 9., (0., 0., pi))
    assert not goals and leases == [('RETURN_RECENT', False)]
    scan.seen = 8.95
    Explorer.check_return(scout, 9., (0., 0., pi))
    assert goals == [(-.35, 0., 0.)] and leases[-1] == ('RETURN_RECENT', True)
