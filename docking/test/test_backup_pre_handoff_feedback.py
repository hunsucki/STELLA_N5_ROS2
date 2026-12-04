"""Reproduce first-reverse odom loss before any straight-corridor handoff."""
import pytest
import rclpy
from sensor_msgs.msg import Imu

from test_backup_entry_completion import simulation  # noqa: F401


def prepare(simulation, monkeypatch, *, sensor='odom', duration=.7,
            begins=10., fault=None, centering=True, repeats=1):
    motion, state = simulation
    state.gap = .451
    motion.node.parameters.update(
        use_lidar_guide_centering=centering,
        backup_guide_visibility_handoff_clearance=0.,
        backup_guide_known_width=.54,
        backup_target_rear_clearance=.018,
        backup_clearance_tolerance=.006)
    del motion.imu_is_fresh
    del motion.current_integrated_imu_yaw
    del motion.current_imu_yaw_rate
    original_odom = motion._odom_callback
    original_wheel = motion._wheel_yaw_callback
    spin = rclpy.spin_once
    state.dropouts = []

    def dropping():
        if not state.dropouts and state.now >= begins:
            state.dropouts.append(state.now)
        elif (state.dropouts and len(state.dropouts) < repeats
              and state.now-state.dropouts[-1] >= duration+.8):
            state.dropouts.append(state.now)
        return bool(state.dropouts and state.now-state.dropouts[-1] < duration)

    def odom(msg):
        if dropping() and sensor == 'odom':
            return
        if fault in ('duplicate', 'old_header') and state.dropouts:
            ns = (motion.last_odom_stamp_nanoseconds if fault == 'duplicate'
                  else int((state.now-1)*1e9))
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
        original_odom(msg)

    def wheel(msg):
        if not (dropping() and sensor == 'wheel'):
            original_wheel(msg)

    def imu():
        msg = Imu()
        msg.header.stamp = motion.node.get_clock().now().to_msg()
        msg.angular_velocity.z = state.actual_angular
        motion._imu_callback(msg)

    def tick(node, timeout_sec):
        spin(node, timeout_sec)
        age = state.now-state.dropouts[0] if state.dropouts else -1.
        if not (fault == 'imu_gap' and .20 < age < .34):
            imu()

    motion._odom_callback, motion._wheel_yaw_callback = odom, wheel
    monkeypatch.setattr(rclpy, 'spin_once', tick)
    imu()
    return motion, state


@pytest.mark.parametrize('sensor', ['odom', 'wheel'])
@pytest.mark.parametrize('duration', [.7, 1.4])
@pytest.mark.parametrize('centering', [False, True])
def test_first_reverse_feedback_gap_recovers_without_handoff(
        simulation, monkeypatch, sensor, duration, centering):
    motion, state = prepare(simulation, monkeypatch, sensor=sensor,
                            duration=duration, centering=centering)
    assert motion.backup_with_lidar(), motion.node.get_logger().error.call_args_list
    assert state.gap+state.x <= .024
    assert state.linear == state.angular == 0
    start = state.dropouts[0]
    during = [r for r in state.sent if start+.55 < r[0] < start+duration]
    assert during and all(v == w == 0 for _, _, _, v, w in during)
    info = str(motion.node.get_logger().info.call_args_list)
    assert 'before guide handoff motion feedback recovered while stopped' in info
    assert 'Guide visibility handoff:' not in info


@pytest.mark.parametrize('fault', ['persistent', 'duplicate', 'old_header',
                                  'imu_gap', 'cancel', 'deadline', 'repeated'])
def test_first_reverse_recovery_remains_bounded_and_requires_real_feedback(
        simulation, monkeypatch, fault):
    motion, state = prepare(simulation, monkeypatch, fault=fault,
                            duration=8. if fault == 'persistent' else .7,
                            repeats=8 if fault == 'repeated' else 1)
    if fault == 'cancel':
        motion.should_stop = lambda: state.now >= 10.8
    if fault == 'deadline':
        motion.node.parameters['motion_timeout_sec'] = .8
    if fault == 'repeated':
        motion.node.parameters.update(backup_motion_feedback_recovery_timeout_sec=.6,
                                      backup_motion_feedback_recovery_total_sec=.6)
    assert not motion.backup_with_lidar()
    assert state.linear == state.angular == 0
    if fault != 'repeated':
        assert all(v == w == 0 for t, _, _, v, w in state.sent if t > 10.55)
        assert state.now < (10.9 if fault in ('deadline', 'cancel') else 12.7)
    else:
        assert len(state.dropouts) >= 2
        assert state.now < 13.


@pytest.mark.parametrize('sensor', ['odom', 'wheel'])
def test_stale_motion_feedback_at_stopped_stage_entry_is_reacquired(
        simulation, monkeypatch, sensor):
    motion, state = prepare(simulation, monkeypatch, sensor=sensor, begins=10.2)
    receipt = f'last_{"odom" if sensor == "odom" else "wheel_yaw"}_received_at'
    setattr(motion, receipt, 9.)
    assert motion.backup_with_lidar()
    assert state.gap+state.x <= .024
    assert state.linear == state.angular == 0


def test_no_feedback_gap_preserves_normal_backup_commands(simulation, monkeypatch):
    motion, state = prepare(simulation, monkeypatch, begins=100.)
    assert motion.backup_with_lidar()
    assert state.gap+state.x <= .024
    assert not state.dropouts
    assert 'motion feedback recovered' not in str(motion.node.get_logger().info.call_args_list)


def test_log_like_initial_tilt_and_offset_still_finish_after_feedback_recovery(
        simulation, monkeypatch):
    import math
    from pathlib import Path
    import yaml
    from test_backup_initial_heading import sync_initial_pose
    motion, state = prepare(simulation, monkeypatch)
    profile = yaml.safe_load((Path(__file__).parents[1]/'config/docking.yaml').read_text())
    motion.node.parameters.update(profile['dock_turn_backup']['ros__parameters'])
    motion.node.parameters['backup_guide_visibility_handoff_clearance'] = 0.
    state.yaw = -math.radians(1.37)
    state.offset = -.008
    sync_initial_pose(motion, state)
    assert motion.backup_with_lidar(), motion.node.get_logger().error.call_args_list
    assert state.gap+state.x <= .024
    assert state.linear == state.angular == 0
