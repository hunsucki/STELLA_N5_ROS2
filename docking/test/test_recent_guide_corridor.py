"""Short guide loss must retain bounded, real, motion-aligned evidence."""
import math
from types import SimpleNamespace as S

import pytest
import rclpy

from docking.control import RecentGuideCorridor
from test_backup_entry_completion import simulation  # noqa: F401


def recover(memory, **changes):
    args = dict(now=1.5, x=0., y=0., yaw=0., gyro=0., live_heading=0.,
                distance=.16, half_width=.22, side_margin=.02,
                heading_limit=math.radians(3), rear_reference_x=-.2295,
                known_width=.54, known_width_uncertainty=.01)
    args.update(changes)
    return memory.recover(**args)


def observed(center=.013, heading=0., width=.53):
    memory = RecentGuideCorridor()
    for i in range(5):
        memory.observe(i, 1+i*.1, center, width, heading, 0., 0., 0., 0.)
    return memory


@pytest.mark.parametrize('side', [-1, 1])
def test_old_centers_follow_signed_odometry_and_gyro(side):
    memory = RecentGuideCorridor()
    normal = side*.02
    current_x, current_y, current_yaw = -.012, side*.001, side*.01
    for i in range(5):
        x, y, yaw = -.002*i, 0., side*.002*i
        dx, dy = current_x-x, current_y-y
        # Independent world tangent projection of the current base shift.
        tangent_shift = -dx*math.sin(normal)+dy*math.cos(normal)
        old_center = side*.012+tangent_shift
        memory.observe(i, 1+i*.1, old_center, .53, normal-yaw, yaw, x, y, yaw)
    path = recover(memory, x=current_x, y=current_y, yaw=current_yaw,
                   gyro=current_yaw, live_heading=normal-current_yaw)
    assert path is not None
    for center, _, heading in path.observations:
        assert center == pytest.approx(side*.012)
        assert heading == pytest.approx(normal-current_yaw)
    assert path.supported_width == pytest.approx(.528)
    assert path.clearance(normal-current_yaw, 0., .16) >= .022


@pytest.mark.parametrize('fault', ['few', 'duplicate', 'stale_latest', 'stale_oldest',
                                 'future', 'translation', 'gyro_turn', 'odom_turn',
                                 'panel', 'width', 'width_spread', 'center',
                                 'angle', 'unmeasured', 'nan', 'unsafe_seen'])
def test_memory_cannot_invent_a_safe_corridor(fault):
    memory = observed()
    changes = {}
    if fault == 'few': memory.samples.pop()
    elif fault == 'duplicate':
        memory = RecentGuideCorridor()
        for i in range(5): memory.observe(1, 1+i*.1, .01, .53, 0., 0., 0., 0., 0.)
    elif fault == 'stale_latest': changes['now'] = 1.66
    elif fault == 'stale_oldest': memory.samples[0] = (0, .7, *memory.samples[0][2:])
    elif fault == 'future': changes['now'] = 1.3
    elif fault == 'translation': changes['y'] = .031
    elif fault == 'gyro_turn': changes.update(gyro=math.radians(3.1), yaw=math.radians(3.1))
    elif fault == 'odom_turn': changes['yaw'] = math.radians(.51)
    elif fault == 'panel': changes['live_heading'] = math.radians(.76)
    elif fault == 'width': memory = observed(width=.49)
    elif fault == 'width_spread': memory.samples[-1] = (4, 1.4, .013, .552, 0., 0., 0., 0., 0.)
    elif fault == 'center': memory = observed(center=.03)
    elif fault == 'angle': memory = observed(heading=math.radians(3.1)); changes['live_heading'] = math.radians(3.1)
    elif fault == 'unmeasured': changes['known_width'] = 0.
    elif fault == 'nan': changes['gyro'] = math.nan
    else: memory.clear('observed_side_clearance_insufficient')
    assert recover(memory, **changes) is None


@pytest.mark.parametrize('side', [-1, 1])
def test_run10_last_logged_pose_can_fit_but_intermediate_pose_cannot(side):
    # Rounded 1 Hz log values, deliberately identical five-scan examples.
    # These are not a replay of the missing real 10 Hz observations.
    assert recover(observed(side*.018, side*math.radians(2.44)),
                   live_heading=side*math.radians(2.44), distance=.307) is None
    assert recover(observed(side*.013, side*math.radians(1.01)),
                   live_heading=side*math.radians(1.01)) is not None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('enabled', [True, False])
def test_brief_lost_rails_recheck_current_position_before_zero_steering(
        simulation, monkeypatch, side, enabled):
    motion, state = simulation
    state.gap = .25
    motion.node.parameters.update(
        use_lidar_guide_centering=True, backup_guide_known_width=.54,
        backup_guide_visibility_handoff_clearance=.32,
        backup_guide_center_tolerance=.015)
    # Deterministic feedback for a small actual side displacement before
    # rails disappear. It isolates history transport, not caster physics.
    motion._backup_heading_angular_velocity = lambda *args: 0.
    motion.backup_lidar_guide_estimator = lambda _: (
        S(center_offset=side*.022-state.y, separation=.53)
        if state.gap+state.x >= .19 else None)
    original_spin = rclpy.spin_once

    def spin(node, timeout_sec):
        original_spin(node, timeout_sec)
        if state.gap+state.x < .19:
            state.y = side*.005

    monkeypatch.setattr(rclpy, 'spin_once', spin)
    if not enabled:
        monkeypatch.setattr(RecentGuideCorridor, 'recover', lambda *args, **kwargs: None)
    assert motion.backup_with_lidar() is enabled
    assert state.linear == state.angular == 0
    messages = str(motion.node.get_logger().info.call_args_list)
    assert ('five verified recent observations' in messages) is enabled
    if enabled:
        assert .0145 <= state.gap+state.x <= .0245
        assert all(w == 0 for _, x, _, v, w in state.sent
                   if state.gap+x < .185 and v < 0)
    else:
        assert state.gap+state.x > .17


def test_discontinuity_invalidates_older_evidence():
    memory = observed()
    memory.observe(6, 1.7, .013, .53, 0., 0., 0., 0., 0.)
    assert len(memory.samples) == 1
    assert recover(memory, now=1.71) is None


@pytest.mark.parametrize('fault', ['imu', 'odom', 'wheel', 'yaw', 'side_shift'])
def test_recovered_corridor_retains_runtime_motion_guards(simulation, monkeypatch, fault):
    motion, state = simulation
    state.gap = .25
    motion.node.parameters.update(
        use_lidar_guide_centering=True, backup_guide_known_width=.54,
        backup_guide_visibility_handoff_clearance=.32,
        backup_guide_center_tolerance=.015)
    motion._backup_heading_angular_velocity = lambda *args: 0.
    motion.backup_lidar_guide_estimator = lambda _: (
        S(center_offset=.022-state.y, separation=.53)
        if state.gap+state.x >= .19 else None)
    original_spin = rclpy.spin_once
    original_odom = motion.odom_is_fresh
    original_wheel = motion.wheel_yaw_is_fresh

    def spin(node, timeout_sec):
        original_spin(node, timeout_sec)
        if state.gap+state.x < .19:
            state.y = .05 if fault == 'side_shift' and state.gap+state.x < .15 else .005

    monkeypatch.setattr(rclpy, 'spin_once', spin)
    motion.imu_is_fresh = lambda: not (fault == 'imu' and state.gap+state.x < .15)
    motion.odom_is_fresh = lambda: original_odom() and not (fault == 'odom' and state.gap+state.x < .15)
    motion.wheel_yaw_is_fresh = lambda: original_wheel() and not (fault == 'wheel' and state.gap+state.x < .15)
    motion.current_integrated_imu_yaw = lambda: (
        math.radians(3.1) if fault == 'yaw' and state.gap+state.x < .15 else state.yaw)
    assert not motion.backup_with_lidar()
    assert 'five verified recent observations' in str(motion.node.get_logger().info.call_args_list)
    assert state.linear == state.angular == 0
    assert state.gap+state.x > .14
