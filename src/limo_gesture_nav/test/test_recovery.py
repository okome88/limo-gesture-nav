from math import pi
from types import SimpleNamespace

import numpy as np
import pytest

from limo_gesture_nav.behavior_manager_node import BehaviorManager
from limo_gesture_nav.exploration_node import Explorer
from limo_gesture_nav.rear_clearance import RearClearance, corridor_clearance
from limo_gesture_nav.scan_localization import ScanMap, angle_delta
from limo_gesture_nav.stuck_detection import ProgressMonitor, enters_stalled_corridor, scene_is_stationary


def test_rear_check_requires_real_coverage_and_no_close_returns():
    angles = np.linspace(-pi / 2, pi / 2, 721)
    ranges = np.full(angles.shape, 1.5)
    args = (angles[0], angles[1] - angles[0], .05, 8.)
    rear = (-.09, 0., pi)
    assert corridor_clearance(ranges, *args, rear, .22) == RearClearance.CLEAR
    assert corridor_clearance(ranges, *args, (.105, 0., 0.), .22) == RearClearance.OUTSIDE_SCAN
    ranges[len(ranges) // 2] = .22
    assert corridor_clearance(ranges, *args, rear, .22) == RearClearance.BLOCKED
    ranges[len(ranges) // 2] = np.nan
    assert corridor_clearance(ranges, *args, rear, .22) == RearClearance.UNKNOWN


def test_automatic_retreat_requires_clear_rear_coverage():
    mover = SimpleNamespace(rear_topic='auto', rear_confirmed_until=0.)
    assert BehaviorManager.retreat_permitted(mover, RearClearance.CLEAR, 2.)
    assert not BehaviorManager.retreat_permitted(mover, RearClearance.OUTSIDE_SCAN, 2.)
    mover.rear_confirmed_until = 3.
    assert BehaviorManager.retreat_permitted(mover, RearClearance.OUTSIDE_SCAN, 2.)
    assert not BehaviorManager.retreat_permitted(mover, RearClearance.BLOCKED, 2.)
    assert not BehaviorManager.retreat_permitted(mover, RearClearance.UNKNOWN, 2.)


@pytest.mark.parametrize('planner_ready,navigator_ready,unavailable', [
    (False, True, 'compute_path_to_pose'),
    (True, False, 'navigate_to_pose'),
])
def test_exploration_start_reports_missing_nav2_servers(planner_ready, navigator_ready, unavailable):
    explorer = SimpleNamespace(state='IDLE', enabled=False,
                               planner=SimpleNamespace(server_is_ready=lambda: planner_ready),
                               navigator=SimpleNamespace(server_is_ready=lambda: navigator_ready))
    explorer.nav2_unavailable = lambda: Explorer.nav2_unavailable(explorer)
    response = Explorer.start(explorer, None, SimpleNamespace(success=False))
    assert not response.success and not explorer.enabled
    assert response.message.startswith('State IDLE.') and unavailable in response.message


def test_backup_bounds_use_position_direction_and_rear_lease():
    mover = SimpleNamespace(
        odom=(4.98, (-.10, .01, .02), -.04, .02),
        backup_start=(2., (0., 0., 0.)),
        rear_is_clear=lambda now, distance: now < 6 and distance <= .22,
    )
    assert BehaviorManager.backup_is_safe(mover, 5.)
    mover.odom = (6.99, (-.10, .01, .02), -.04, .02)
    assert not BehaviorManager.backup_is_safe(mover, 7.)
    mover.odom = (4.98, (-.31, .01, .02), -.04, .02)
    assert not BehaviorManager.backup_is_safe(mover, 5.)
    mover.odom = (4.98, (+.03, .01, .02), .03, .02)
    assert not BehaviorManager.backup_is_safe(mover, 5.)


def test_operator_stop_is_not_overridden_by_obstacle_recovery():
    state = SimpleNamespace(state='PAUSED', goal_in_flight=False, rear_confirmed_until=0., turn_return=False)
    state.stop = lambda _: pytest.fail('A stopped goal must stay stopped')
    BehaviorManager.on_exploration_event(state, SimpleNamespace(data='OBSTACLE'))
    BehaviorManager.on_exploration_event(state, SimpleNamespace(data='STUCK'))
    BehaviorManager.on_exploration_event(state, SimpleNamespace(data='CLEAR'))
    assert state.state == 'PAUSED'


def test_clear_front_scan_does_not_release_a_latched_stall():
    state = SimpleNamespace(state='MAPPING', goal_in_flight=True, rear_confirmed_until=10., turn_return=False)
    state.stop = lambda value: setattr(state, 'state', value)
    BehaviorManager.on_exploration_event(state, SimpleNamespace(data='STUCK'))
    assert state.state == 'WAIT_REAR'
    assert state.rear_confirmed_until == 0.
    state.goal_in_flight = False
    BehaviorManager.on_exploration_event(state, SimpleNamespace(data='CLEAR'))
    assert state.state == 'WAIT_REAR'


@pytest.mark.parametrize('direction', [1, -1])
@pytest.mark.parametrize('motion', ['stationary', 'wheelspin', 'moving'])
def test_progress_monitor_uses_scan_when_odometry_tracks_spinning_wheels(direction, motion):
    monitor = ProgressMonitor()
    lateral = np.linspace(-.9, .9, 181)
    for i in range(17):
        now = .1 * i
        expected = direction * .065 * now
        odometry = 0. if motion == 'stationary' else expected
        movement = expected if motion == 'moving' else 0.
        scan = now, np.full_like(lateral, 1.2 - movement), lateral
        report = monitor.observe(now, (now, direction * .065, 0.), (odometry, 0., 0.),
                                 scan, direction)
        if report:
            break
    if motion == 'moving':
        assert report is None
    else:
        assert now >= 1.35
        assert ('LiDAR scene' if motion == 'wheelspin' else 'odometry') in report


def test_parallel_wall_does_not_establish_stationary_lidar_scene():
    forward = np.linspace(.2, 3., 181)
    scan = forward, np.full_like(forward, .7)
    assert not scene_is_stationary(scan, scan, .095, 0.)


def test_path_cannot_cross_a_stall_site_between_planner_poses():
    site = (1., 2., pi / 2)
    assert enters_stalled_corridor([(1., 1.78), (1., 2.80)], site)
    assert not enters_stalled_corridor([(1., 1.78), (1.4, 1.78), (1.4, 2.80)], site)


def test_scan_match_searches_the_map_instead_of_the_old_pose():
    cell = .05
    grid = np.zeros((90, 110), dtype=np.int8)
    grid[[0, -1], :] = grid[:, [0, -1]] = 100
    grid[15:38, 68:71] = 100
    grid[59:62, 35:55] = 100
    grid[20:28, 86:93] = 100
    model = ScanMap(grid, cell, (0., 0.))
    expected = np.array((2.42, 1.48, .51))
    angles = np.linspace(-1.48, 1.48, 76)
    ray = np.column_stack((np.cos(angles), np.sin(angles)))
    distances = np.arange(.17, 7., .013)
    world = expected[:2] + distances[:, None, None] * np.column_stack(
        (np.cos(angles + expected[2]), np.sin(angles + expected[2])))
    stops = np.argmax(model.values(world) == 100, axis=0)
    endpoints = ray * distances[stops, None]
    match = model.search(endpoints, endpoints[::2] * .62)
    assert np.linalg.norm(np.asarray(match.pose[:2]) - expected[:2]) < .12
    assert abs(angle_delta(match.pose[2], expected[2])) < .12
    assert match.score > .65
    assert match.separation > .035
