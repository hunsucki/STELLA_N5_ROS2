"""2026-11-21: smooth half-turn profile and post-spin guide recentering."""
import math
from pathlib import Path
from types import SimpleNamespace as S

import pytest
import yaml
from rclpy.time import Time

from docking.lidar_geometry import normalize_angle
from test_backup_entry_completion import simulation  # noqa: F401
from test_backup_initial_heading import sync_initial_pose

PROFILE = yaml.safe_load(
    (Path(__file__).parents[1]/'config/docking.yaml').read_text()
)['dock_turn_backup']['ros__parameters']


def configured(motion, **overrides):
    motion.node.parameters.update(PROFILE)
    motion.node.parameters.update(spin_use_lidar_heading=False)
    motion.node.parameters.update(overrides)


def start_spin(motion, state, start_degrees=170.):
    state.yaw = math.radians(start_degrees)
    sync_initial_pose(motion, state)
    return state.yaw + motion.node.parameters['spin_yaw']


def low_speed_time(state, threshold=.10):
    commands = [(t, abs(w)) for t, _, _, _, w in state.sent]
    return sum(t2-t1 for (t1, w), (t2, _) in zip(commands, commands[1:])
               if 0 < w < threshold)


# ----------------------------------------------------------------- spin
def test_configured_half_turn_is_shorter_and_rarely_crawls(simulation):
    motion, state = simulation
    configured(motion)
    goal = start_spin(motion, state)
    assert motion.spin_180(), motion.node.get_logger().error.call_args
    assert abs(normalize_angle(state.yaw-goal)) <= math.radians(1)
    assert state.angular == state.actual_angular == 0
    duration = state.sent[-1][0]-10.
    # Old profile: ~26 s total and ~10 s below 0.1 rad/s (stick-slip band).
    assert duration < 15.
    assert low_speed_time(state) < 2.
    assert max(abs(w) for *_, w in state.sent) == pytest.approx(.30)


@pytest.mark.parametrize('stall_step', [.02, 0.])
def test_breakaway_deadband_near_goal_no_longer_times_out(simulation, stall_step):
    """Trial 2026-11-21 #3: 17 s stuck 1.04 deg short of the goal."""
    motion, state = simulation
    configured(motion, spin_stall_speed_step=stall_step, motion_timeout_sec=30.)
    goal = start_spin(motion, state)
    # Chassis does not turn below 0.075 rad/s (static caster/tyre friction).
    state.yaw_response = lambda _: 1. if abs(state.angular) >= .075 else 0.
    ok = motion.spin_180()
    assert state.angular == 0
    if stall_step:
        assert ok, motion.node.get_logger().error.call_args
        assert abs(normalize_angle(state.yaw-goal)) <= math.radians(1)
        assert any('Spin progress stalled near the target' in str(c)
                   for c in motion.node.get_logger().warning.call_args_list)
    else:
        assert not ok


# ------------------------------------------------------------- recenter
def world(motion, state, *, offset=.045, front_obstacle=None, guide=True,
          front_noise=None):
    """Robot faces +x away from a dock whose centreline is y=0."""
    configured(motion, spin_use_lidar_heading=True)
    state.x, state.y, state.yaw = 0., -offset, 0.
    sync_initial_pose(motion, state)
    motion.last_odom.pose.pose.position.y = state.y
    panel = [(-.66, y/100) for y in range(-27, 28)]
    rails = [(x/100, s*.27) for x in range(-66, -32) for s in (-1, 1)]
    far = [(2.5, y/100) for y in range(-60, 61, 2)]
    obstacles = panel+rails+far
    if front_obstacle is not None:
        obstacles += [(front_obstacle, y/100) for y in range(-15, 16)]
    noise = [] if front_noise is None else [(front_noise, 0.)]

    def to_base(points, centre, width):
        c, s = math.cos(-state.yaw), math.sin(-state.yaw)
        out = []
        for px, py in points:
            dx, dy = px-state.x, py-state.y
            bx, by = c*dx-s*dy, s*dx+c*dy
            if abs(normalize_angle(math.atan2(by, bx)-centre)) <= width/2:
                out.append(S(x=bx, y=by))
        return out

    def snapshot():
        stamp = Time(nanoseconds=int(state.now*1e9)).to_msg()
        return S(sequence=motion.lidar.sequence,
                 scan=S(header=S(stamp=stamp), angle_increment=.01))

    motion.lidar.snapshot = snapshot
    motion.lidar.project = lambda _, c, w, mn, mx: to_base(obstacles, c, w)
    motion.front_lidar = S(snapshot=snapshot, project=lambda _, c, w, mn, mx: (
        to_base(obstacles, c, w) + [S(x=x, y=y) for x, y in noise]))

    def rear(_):
        return [(i, -.2295-p.x) for i, p in enumerate(
            to_base(obstacles, math.pi, math.radians(60)))
            if p.x < -.2295 and abs(p.y) <= .24]

    motion._rear_safety_clearances = rear
    yaw_tf = lambda *a: S(transform=S(rotation=S(
        x=0., y=0., z=math.sin(state.yaw/2), w=math.cos(state.yaw/2))))
    motion.node.tf_buffer = S(lookup_transform=yaw_tf)
    motion.backup_lidar_guide_estimator = (
        (lambda _: S(center_offset=-state.y*math.cos(state.yaw), separation=.54))
        if guide else (lambda _: None))
    state.sent.clear()


def moved(state):
    return [(t, v, w) for t, _, _, v, w in state.sent if v or w]


@pytest.mark.parametrize('offset', [.045, -.051, .028, -.08])
def test_recenter_removes_measured_post_spin_offset(simulation, offset):
    motion, state = simulation
    world(motion, state, offset=offset)
    assert motion.recenter_after_spin(), motion.node.get_logger().error.call_args
    assert abs(state.y) <= PROFILE['post_spin_recenter_tolerance']
    assert abs(normalize_angle(state.yaw)) <= math.radians(1.)
    assert state.linear == state.angular == 0
    first_turn = next(w for _, v, w in moved(state) if w and not v)
    assert math.copysign(1, first_turn) == math.copysign(1, offset)
    # Back at the post-spin distance, so the reverse stage starts where its
    # rail fits are reliable; reversing happened only at the dock heading.
    assert abs(state.x) <= .01
    assert motion.backup_extra_travel_allowance <= .03
    reverse_rows = [t for t, _, _, v, _ in state.sent if v < 0]
    assert reverse_rows
    assert any('reversing straight to the original distance' in str(c)
               for c in motion.node.get_logger().info.call_args_list)


@pytest.mark.parametrize('offset', [.004, -.012, .014])
def test_offset_within_entry_budget_does_not_move(simulation, offset):
    motion, state = simulation
    world(motion, state, offset=offset)
    assert motion.recenter_after_spin()
    assert moved(state) == []
    assert motion.backup_extra_travel_allowance == 0.


def test_disabled_recentering_is_a_no_op(simulation):
    motion, state = simulation
    world(motion, state, offset=.05)
    motion.node.parameters['post_spin_recenter_enabled'] = False
    assert motion.recenter_after_spin()
    assert moved(state) == []


def test_unmeasured_guide_leaves_decision_to_reverse_stage(simulation):
    motion, state = simulation
    world(motion, state, offset=.05, guide=False)
    assert motion.recenter_after_spin()
    assert moved(state) == []
    assert any('Post-spin recentering skipped' in str(c)
               for c in motion.node.get_logger().warning.call_args_list)


def test_front_obstacle_refuses_forward_motion(simulation):
    motion, state = simulation
    world(motion, state, offset=.05, front_obstacle=.45)
    assert not motion.recenter_after_spin()
    assert all(v == 0 for _, v, _ in moved(state))
    assert any('forward step refused' in str(c)
               for c in motion.node.get_logger().error.call_args_list)


@pytest.mark.parametrize('distance', [.24, .30, .40])
def test_isolated_front_return_does_not_stop_recentering(simulation, distance):
    """15:31 trial stopped on a 1.6 cm 'clearance' after 9 mm of travel."""
    motion, state = simulation
    world(motion, state, offset=.05, front_noise=distance)
    assert motion.recenter_after_spin(), motion.node.get_logger().error.call_args
    assert abs(state.y) <= PROFILE['post_spin_recenter_tolerance']


def test_missing_front_scanner_fails_closed(simulation):
    motion, state = simulation
    world(motion, state, offset=.05)
    motion.front_lidar = None
    assert not motion.recenter_after_spin()
    assert moved(state) == []


def test_implausible_offset_is_rejected_without_motion(simulation):
    motion, state = simulation
    world(motion, state, offset=.13)
    assert not motion.recenter_after_spin()
    assert moved(state) == []


def test_turn_refused_when_rails_are_inside_swept_body(simulation):
    motion, state = simulation
    world(motion, state, offset=.05)
    motion.node.parameters['post_spin_recenter_pre_forward'] = 0.
    # Robot already between the rail tips: any turn would hit them.
    state.x = -.25
    motion.last_odom.pose.pose.position.x = state.x
    assert not motion.recenter_after_spin()
    assert all(w == 0 for _, _, w in moved(state))
    assert any('turn refused' in str(c)
               for c in motion.node.get_logger().error.call_args_list)


@pytest.mark.parametrize('name,value', [
    ('post_spin_recenter_turn_angle', math.radians(60)),
    ('post_spin_recenter_max_forward', .5),
    ('post_spin_recenter_speed', float('nan')),
    ('post_spin_recenter_tolerance', 0.)])
def test_invalid_recentering_parameters_never_move(simulation, name, value):
    motion, state = simulation
    world(motion, state, offset=.05)
    motion.node.parameters[name] = value
    assert not motion.recenter_after_spin()
    assert moved(state) == []


def test_backup_travel_limit_includes_recentering_distance(simulation):
    motion, state = simulation
    motion.backup_extra_travel_allowance = .25
    motion.node.parameters['backup_max_travel'] = .30
    state.gap = .50
    assert motion.backup_with_lidar(), motion.node.get_logger().error.call_args
