"""Transient spin feedback loss stops, reacquires, and keeps the same goal."""
import math

import pytest
import rclpy
from sensor_msgs.msg import Imu

from test_backup_entry_completion import simulation  # noqa: F401
from test_backup_initial_heading import sync_initial_pose


def prepare(simulation, monkeypatch, *, duration=.7, fault=None, direction=1,
            start=170., repeats=1, gap_start=17., wheel_offset=0., odom_offset=0.):
    motion, state = simulation
    state.yaw = math.radians(start)
    sync_initial_pose(motion, state)
    motion.node.parameters.update(spin_yaw=direction*math.radians(176),
                                  spin_use_lidar_heading=False)
    # Use the real accepted-stamp / gyro integration path as well as actual
    # odom/wheel callbacks. The shared simulator only stubs raw IMU by default.
    del motion.imu_is_fresh
    del motion.current_integrated_imu_yaw
    del motion.current_imu_yaw_rate
    state.dropouts = []
    original_odom = motion._odom_callback
    original_wheel = motion._wheel_yaw_callback
    spin = rclpy.spin_once

    def in_gap():
        if not state.dropouts and state.now >= gap_start:
            state.dropouts.append(state.now)
        elif (state.dropouts and len(state.dropouts) < repeats
              and state.now-state.dropouts[-1] >= duration+.8):
            state.dropouts.append(state.now)
        return bool(state.dropouts and state.now-state.dropouts[-1] < duration)

    def odom(msg):
        dropping = in_gap()
        if dropping:
            return
        if fault == 'duplicates' and state.dropouts:
            stamp = motion.last_odom_stamp_nanoseconds
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            original_odom(msg)
            return
        if fault == 'late_headers' and state.dropouts:
            msg.header.stamp.sec -= 1
        # 36ms source age, like the reported header .515 / receipt .479 gap.
        ns = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec - 36_000_000
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
        if state.dropouts:
            offset = math.radians(8) if fault == 'yaw_reset' else odom_offset
            msg.pose.pose.orientation.z = math.sin((state.yaw+offset)/2)
            msg.pose.pose.orientation.w = math.cos((state.yaw+offset)/2)
            if fault == 'position_jump':
                msg.pose.pose.position.x += .05
        original_odom(msg)

    def wheel(msg):
        if fault == 'wheel_gap' and in_gap():
            return
        if fault == 'wheel_reset' and state.dropouts and not in_gap():
            msg.vector.x += math.radians(8)
        if state.dropouts and not in_gap():
            msg.vector.x += wheel_offset
            if fault == 'wheels_not_stopped':
                msg.vector.x += math.radians(2)*(state.now-state.dropouts[0])
        original_wheel(msg)

    def imu():
        msg = Imu()
        msg.header.stamp = motion.node.get_clock().now().to_msg()
        msg.angular_velocity.z = state.actual_angular
        motion._imu_callback(msg)

    def tick(node, timeout_sec):
        result = spin(node, timeout_sec)
        # A short skipped integration interval may already have recovered by
        # the time odom is declared stale. It must still disallow resumption.
        age = state.now-state.dropouts[0] if state.dropouts else -1.
        if not (fault == 'imu_gap' and .20 < age < .34):
            imu()
        return result

    motion._odom_callback, motion._wheel_yaw_callback = odom, wheel
    monkeypatch.setattr(rclpy, 'spin_once', tick)
    imu()
    goal = state.yaw + direction*math.radians(176)
    return motion, state, goal


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('start', [-170., 170.])
@pytest.mark.parametrize('duration', [.61, 1.4])
def test_gap_stops_then_completes_original_absolute_goal(
        simulation, monkeypatch, direction, start, duration):
    motion, state, goal = prepare(simulation, monkeypatch, direction=direction,
                                  start=start, duration=duration)
    assert motion.spin_180(), motion.node.get_logger().error.call_args_list
    assert abs(state.yaw-goal) <= math.radians(1)
    assert state.linear == state.angular == 0
    assert all(v == 0 and abs(w) <= .15 for _, _, _, v, w in state.sent)
    lost_at = state.dropouts[0]
    stopped = [(at, w) for at, _, _, _, w in state.sent
               if lost_at+.55 < at < lost_at+duration]
    assert stopped and all(w == 0 for _, w in stopped)
    assert any('Spin feedback recovered while stopped' in str(c)
               for c in motion.node.get_logger().info.call_args_list)


@pytest.mark.parametrize('fault', ['persistent', 'late_headers', 'duplicates',
                                  'imu_gap', 'yaw_reset', 'wheels_not_stopped',
                                  'position_jump', 'cancel', 'deadline'])
def test_untrusted_or_unbounded_recovery_does_not_resume(
        simulation, monkeypatch, fault):
    motion, state, _ = prepare(simulation, monkeypatch, fault=fault,
                               duration=8. if fault == 'persistent' else .7)
    if fault == 'cancel':
        motion.should_stop = lambda: state.now >= 17.7
    if fault == 'deadline':
        motion.node.parameters['motion_timeout_sec'] = 7.6
    assert not motion.spin_180()
    assert state.linear == state.angular == 0
    assert state.now < (17.8 if fault in ('deadline', 'cancel') else 19.7)
    assert all(v == w == 0 for at, _, _, v, w in state.sent
               if at > state.dropouts[0]+.55)


def test_common_odom_and_wheel_delivery_gap_can_recover(simulation, monkeypatch):
    motion, state, goal = prepare(simulation, monkeypatch, fault='wheel_gap')
    assert motion.spin_180()
    assert abs(state.yaw-goal) < math.radians(1)


def test_repeated_gaps_share_original_budget(simulation, monkeypatch):
    motion, state, _ = prepare(simulation, monkeypatch, duration=.7, repeats=8)
    motion.node.parameters.update(spin_feedback_recovery_timeout_sec=.4,
                                  spin_feedback_recovery_total_sec=.4)
    assert not motion.spin_180()
    assert state.linear == state.angular == 0
    assert len(state.dropouts) == 2
    assert state.now < state.dropouts[-1]+.9


@pytest.mark.parametrize('per,total', [(0.,4.), (3.,4.), (2.,1.), (2.,5.),
                                     (float('nan'),4.)])
def test_invalid_recovery_parameters_never_move(simulation, per, total):
    motion, state = simulation
    motion.node.parameters.update(spin_feedback_recovery_timeout_sec=per,
                                  spin_feedback_recovery_total_sec=total)
    assert not motion.spin_180()
    assert all(v == w == 0 for _, _, _, v, w in state.sent)


def test_no_recent_reference_cannot_resume_on_fresh_pose_alone(simulation, monkeypatch):
    motion, state, _ = prepare(simulation, monkeypatch)
    motion.wheel_yaw_is_fresh = lambda: False
    assert not motion.spin_180()
    assert state.linear == state.angular == 0


def test_no_gap_preserves_clean_spin_commands(simulation, monkeypatch):
    motion, state = simulation
    # Original loop receives no recovery callback. Compare complete commands,
    # time and target against the new normal path, with the same dynamics.
    run = motion._run_until
    traces = []
    for recover in (False, True):
        state.now, state.yaw = 10., 0.
        state.linear = state.angular = state.actual_angular = 0.
        state.sent.clear()
        motion.last_odom_stamp_nanoseconds = 0
        motion.last_wheel_yaw_stamp_nanoseconds = 0
        rclpy.spin_once(motion.node, timeout_sec=0.)
        sync_initial_pose(motion, state)
        motion._run_until = lambda **kw: run(**(
            kw if recover else {k:v for k,v in kw.items() if k != 'odom_recovery_cb'}))
        assert motion.spin_180()
        traces.append(list(state.sent))
    assert traces[0] == traces[1]


def test_previous_immediate_abort_is_reproduced_without_recovery(simulation, monkeypatch):
    motion, state, _ = prepare(simulation, monkeypatch)
    run = motion._run_until
    motion._run_until = lambda **kw: run(**{
        k:v for k,v in kw.items() if k != 'odom_recovery_cb'})
    assert not motion.spin_180()
    assert 17.4 < state.now < 17.6
    assert state.linear == state.angular == 0
    assert any('Odometry became stale' in str(c)
               for c in motion.node.get_logger().error.call_args_list)


def test_confirmed_panel_target_is_not_reset_by_late_gap(simulation, monkeypatch):
    # The panel is confirmed after the stopped half-turn (~31.1 s here); drop
    # feedback during the following bounded correction turn.
    motion, state, _ = prepare(simulation, monkeypatch, gap_start=31.2)
    motion.node.parameters['spin_use_lidar_heading'] = True
    # Exercise actual once-only target locking and recovery with a known
    # validated physical panel target (geometry itself is covered separately).
    motion._spin_panel_target = lambda _, nominal: nominal+math.radians(4)
    assert motion.spin_180(), motion.node.get_logger().error.call_args_list
    assert abs(state.yaw-math.radians(170+180)) <= math.radians(1)
    logs = motion.node.get_logger().info.call_args_list
    assert sum('Spin target confirmed' in str(c) for c in logs) == 1
    assert any('Spin feedback recovered' in str(c) for c in logs)


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('wheel_offset_degrees', [-8., -3.74, 3.74, 8.])
def test_stable_encoder_offset_does_not_veto_recovered_chassis_pose(
        simulation, monkeypatch, direction, wheel_offset_degrees):
    motion, state, goal = prepare(
        simulation, monkeypatch, direction=direction, gap_start=24.78,
        wheel_offset=math.radians(wheel_offset_degrees),
        odom_offset=math.radians(-.41))
    assert motion.spin_180(), motion.node.get_logger().error.call_args_list
    assert abs(state.yaw-goal) <= math.radians(1.5)
    assert state.linear == state.angular == 0
    assert all(v == 0 and abs(w) <= .15 for _, _, _, v, w in state.sent)
    assert any('encoder_only_gyro_offset=' in str(c) and '(diagnostic)' in str(c)
               for c in motion.node.get_logger().info.call_args_list)


def test_constant_wheel_reset_with_correct_chassis_pose_can_recover(simulation, monkeypatch):
    motion, state, goal = prepare(simulation, monkeypatch, fault='wheel_reset')
    assert motion.spin_180()
    assert abs(state.yaw-goal) < math.radians(1)


def test_changing_wheel_angle_cannot_be_hidden_by_stationary_odom(simulation, monkeypatch):
    motion, state, _ = prepare(simulation, monkeypatch, fault='wheels_not_stopped')
    assert not motion.spin_180()
    assert all(v == w == 0 for at, _, _, v, w in state.sent
               if at > state.dropouts[0]+.55)
    assert any('wait budget exhausted' in str(c)
               for c in motion.node.get_logger().error.call_args_list)

