"""Remove the sideways walk of the half-turn before reversing into the dock.

Odom keeps x/y fixed during an in-place turn, but rear guide fits showed the
chassis ending 2.6..8 cm off the corridor centre after the same pre-turn pose
(2026-10-30 scan matching: 6..7 cm). The rear entry only has ~2.5 cm of side
budget, so a measured offset is removed first with a bounded
turn / forward / turn-back maneuver into the space the robot just approached
through, followed by a straight reverse at the dock heading back to the
original distance. (Trials 2026-11-21 15:27/15:38: starting the reverse stage
0.13..0.16 m farther out made the rail fits discontinuous and failed it.)
The reverse stage keeps all of its own side-clearance, heading and distance
checks.
"""

import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist

from docking.control import spin_for
from docking.lidar_geometry import normalize_angle


class PostSpinRecenter:
    @staticmethod
    def declare_parameters(node) -> None:
        node.declare_parameter('post_spin_recenter_enabled', False)
        node.declare_parameter('post_spin_recenter_tolerance', 0.010)
        node.declare_parameter('post_spin_recenter_max_offset', 0.10)
        node.declare_parameter(
            'post_spin_recenter_turn_angle', math.radians(25.0))
        node.declare_parameter('post_spin_recenter_pre_forward', 0.08)
        node.declare_parameter('post_spin_recenter_max_forward', 0.20)
        node.declare_parameter('post_spin_recenter_speed', 0.05)
        node.declare_parameter('post_spin_recenter_angular_speed', 0.20)
        node.declare_parameter('post_spin_recenter_max_attempts', 2)
        node.declare_parameter('post_spin_recenter_samples', 5)
        node.declare_parameter('post_spin_recenter_sample_spread', 0.010)
        node.declare_parameter('post_spin_recenter_measure_timeout_sec', 3.0)
        node.declare_parameter('post_spin_recenter_timeout_sec', 45.0)
        node.declare_parameter('post_spin_recenter_front_margin', 0.10)
        node.declare_parameter('post_spin_recenter_sweep_margin', 0.04)
        node.declare_parameter('post_spin_recenter_rear_margin', 0.15)
        node.declare_parameter('post_spin_recenter_body_front_x', 0.2295)

    # Unknown true turning centre: check the swept body for every pivot that
    # the isolated-spin footprint check also used (base origin .. 0.20 m).
    SWEEP_PIVOTS_X = (0.0, 0.10, 0.20)
    SWEEP_STEP = math.radians(2.5)
    FORWARD_ACCEL = 0.10   # m/s^2
    FORWARD_DECEL = 0.10   # m/s^2
    FORWARD_MIN_SPEED = 0.015
    HEADING_KP = 1.0
    HEADING_MAX_RATE = 0.10
    HEADING_GUARD = math.radians(10.0)
    # One or two isolated returns (dust, a mixed edge pixel) must not stop the
    # maneuver; a real obstacle produces many adjacent returns.
    ROBUST_RANK = 3

    def __init__(self, motion) -> None:
        self.motion = motion
        self.node = motion.node

    def _p(self, name):
        return self.node.get_parameter(name).value

    # ------------------------------------------------------------------ run
    def run(self) -> bool:
        motion = self.motion
        log = self.node.get_logger()
        motion.backup_extra_travel_allowance = 0.0
        if not bool(self._p('post_spin_recenter_enabled')):
            return True
        try:
            cfg = self._config()
        except (TypeError, ValueError):
            cfg = None
        if cfg is None:
            motion.stop_robot()
            log.error('Invalid post-spin recentering parameters')
            return False

        deadline = time.monotonic() + cfg['timeout']
        start_xy = motion.current_xy()
        station_yaw = None
        for attempt in range(cfg['attempts'] + 1):
            measurement = self._measure(deadline, cfg)
            if measurement is None:
                if attempt == 0:
                    log.warning(
                        'Post-spin recentering skipped: guide corridor was not '
                        'measured while stopped; reverse entry checks still apply')
                    return True
                motion.stop_robot()
                log.error('Guide corridor was lost during post-spin recentering')
                return False
            offset, station_yaw = measurement
            self._update_allowance(start_xy, station_yaw)
            if abs(offset) <= cfg['tolerance']:
                log.info(
                    'Post-spin guide offset within tolerance: '
                    f'offset={offset:+.4f}m, tolerance={cfg["tolerance"]:.3f}m, '
                    f'maneuvers={attempt}, '
                    f'extra_backup_travel={motion.backup_extra_travel_allowance:.3f}m')
                return True
            if attempt == cfg['attempts']:
                log.warning(
                    'Post-spin recentering attempts exhausted: '
                    f'offset={offset:+.4f}m; reverse entry checks still apply')
                return True
            if abs(offset) > cfg['max_offset']:
                motion.stop_robot()
                log.error(
                    'Post-spin guide offset exceeds the recentering limit: '
                    f'offset={offset:+.4f}m, limit={cfg["max_offset"]:.3f}m')
                return False

            # Facing away from the dock, +offset means the corridor centre is
            # on the robot's left: turn left (+) and drive forward.
            turn = math.copysign(cfg['turn'], offset)
            forward = min(abs(offset) / math.sin(cfg['turn']), cfg['max_forward'])
            pre_forward = cfg['pre_forward'] if attempt == 0 else 0.0
            log.info(
                'Post-spin recentering maneuver: '
                f'attempt={attempt + 1}/{cfg["attempts"]}, offset={offset:+.4f}m, '
                f'pre_forward={pre_forward:.3f}m, turn={math.degrees(turn):+.1f}deg, '
                f'forward={forward:.3f}m, '
                f'expected_shift={forward * math.sin(cfg["turn"]):.3f}m, '
                f'station_yaw={math.degrees(station_yaw):+.2f}deg')
            # Never start a maneuver that cannot be completed: the whole
            # planned forward distance must be free before the first step.
            clearance = self._front_clearance(cfg)
            required = pre_forward + forward + cfg['front_margin']
            if clearance is None or clearance < required:
                motion.stop_robot()
                log.error(
                    'Post-spin recentering forward step refused: front corridor '
                    f'clearance={"unavailable" if clearance is None else f"{clearance:.3f}m"}, '
                    f'required={required:.3f}m for the whole maneuver')
                return False
            if pre_forward > 0.0 and not self._drive_straight(
                    pre_forward, station_yaw, deadline, cfg):
                return False
            if not self._rotate(station_yaw + turn, deadline, cfg):
                return False
            if not self._drive_straight(
                    forward, station_yaw + turn, deadline, cfg):
                return False
            if not self._rotate(station_yaw, deadline, cfg):
                return False
            if not self._return_to_start_distance(
                    start_xy, station_yaw, deadline, cfg):
                return False
            self._update_allowance(start_xy, station_yaw)
        return True

    def _away_distance(self, start_xy, station_yaw: float) -> float:
        x, y = self.motion.current_xy()
        return ((x - start_xy[0]) * math.cos(station_yaw)
                + (y - start_xy[1]) * math.sin(station_yaw))

    def _return_to_start_distance(
            self, start_xy, station_yaw: float, deadline: float,
            cfg: dict) -> bool:
        """Reverse straight, at the dock heading, to the post-spin distance."""
        away = self._away_distance(start_xy, station_yaw)
        if away <= 0.005:
            return True
        self.node.get_logger().info(
            'Post-spin recentering: reversing straight to the original '
            f'distance, away={away:.3f}m')
        return self._drive_straight(
            away, station_yaw, deadline, cfg, reverse=True)

    def _config(self) -> dict | None:
        cfg = dict(
            tolerance=float(self._p('post_spin_recenter_tolerance')),
            max_offset=float(self._p('post_spin_recenter_max_offset')),
            turn=float(self._p('post_spin_recenter_turn_angle')),
            pre_forward=float(self._p('post_spin_recenter_pre_forward')),
            max_forward=float(self._p('post_spin_recenter_max_forward')),
            speed=float(self._p('post_spin_recenter_speed')),
            angular_speed=float(self._p('post_spin_recenter_angular_speed')),
            attempts=int(self._p('post_spin_recenter_max_attempts')),
            samples=int(self._p('post_spin_recenter_samples')),
            spread=float(self._p('post_spin_recenter_sample_spread')),
            measure_timeout=float(
                self._p('post_spin_recenter_measure_timeout_sec')),
            timeout=float(self._p('post_spin_recenter_timeout_sec')),
            front_margin=float(self._p('post_spin_recenter_front_margin')),
            sweep_margin=float(self._p('post_spin_recenter_sweep_margin')),
            rear_margin=float(self._p('post_spin_recenter_rear_margin')),
            front_x=float(self._p('post_spin_recenter_body_front_x')),
            rear_x=float(self._p('backup_rear_reference_x')),
            half_width=abs(float(self._p('backup_rear_half_width'))),
            known_width=float(self._p('backup_guide_known_width')),
        )
        floats = [v for k, v in cfg.items() if isinstance(v, float)]
        if not all(math.isfinite(v) for v in floats):
            return None
        valid = (
            0.0 < cfg['tolerance'] <= 0.03
            and cfg['tolerance'] < cfg['max_offset'] <= 0.15
            and math.radians(10.0) <= cfg['turn'] <= math.radians(35.0)
            and 0.0 <= cfg['pre_forward'] <= 0.15
            and 0.0 < cfg['max_forward'] <= 0.30
            and 0.0 < cfg['speed'] <= 0.10
            and 0.0 < cfg['angular_speed'] <= 0.30
            and 0 <= cfg['attempts'] <= 3
            and 3 <= cfg['samples'] <= 10
            and 0.0 < cfg['spread'] <= 0.03
            and 0.0 < cfg['measure_timeout'] <= 10.0
            and 0.0 < cfg['timeout'] <= 90.0
            and 0.03 <= cfg['front_margin'] <= 0.50
            and 0.02 <= cfg['sweep_margin'] <= 0.20
            and 0.05 <= cfg['rear_margin'] <= 0.40
            and 0.10 <= cfg['front_x'] <= 0.40
            and -0.40 <= cfg['rear_x'] <= -0.10
            and 0.10 <= cfg['half_width'] <= 0.40)
        return cfg if valid else None

    def _update_allowance(self, start_xy, station_yaw: float) -> None:
        """Reverse budget grows by the odom distance moved out of the dock."""
        away = self._away_distance(start_xy, station_yaw)
        self.motion.backup_extra_travel_allowance = (
            max(away, 0.0) + 0.02 if away > 0.0 else 0.0)

    # ------------------------------------------------------------ measuring
    def _stopped(self) -> bool:
        motion = self.motion
        if not motion.odom_is_fresh():
            return False
        rate, _ = motion.current_stationary_yaw_rate()
        limit = abs(float(self._p('imu_stationary_yaw_rate')))
        velocity = motion.last_odom.twist.twist.linear
        return abs(rate) <= limit and math.hypot(velocity.x, velocity.y) <= 0.005

    def _measure(self, deadline: float, cfg: dict):
        """Median guide offset and dock-axis yaw from N stopped rear scans."""
        motion = self.motion
        period = 1.0 / max(float(self._p('control_rate_hz')), 1.0)
        end = min(deadline, time.monotonic() + cfg['measure_timeout'])
        offsets: list[float] = []
        yaws: list[float] = []
        sequence = None
        while rclpy.ok() and not motion.should_stop() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.0)
            motion.cmd_vel_pub.publish(Twist())
            if not self._stopped():
                offsets.clear()
                yaws.clear()
            else:
                snapshot = motion.lidar.snapshot()
                if snapshot is not None and snapshot.sequence != sequence:
                    sequence = snapshot.sequence
                    sample = self._sample(snapshot, cfg)
                    if sample is not None:
                        offsets.append(sample[0])
                        yaws.append(sample[1])
                        del offsets[:-cfg['samples']]
                        del yaws[:-cfg['samples']]
                        result = self._consistent(offsets, yaws, cfg)
                        if result is not None:
                            return result
            spin_for(self.node, period, motion.should_stop)
        return None

    def _sample(self, snapshot, cfg):
        motion = self.motion
        estimator = motion.backup_lidar_guide_estimator
        if estimator is None:
            return None
        guide = estimator(snapshot)
        if guide is None:
            return None
        rear = getattr(guide, 'rear_center_offset', None)
        offset = rear if cfg['known_width'] and rear is not None else guide.center_offset
        yaw = motion._panel_station_yaw(snapshot)
        if yaw is None or offset is None or not math.isfinite(offset):
            return None
        return offset, yaw

    @staticmethod
    def _consistent(offsets, yaws, cfg):
        if len(offsets) < cfg['samples']:
            return None
        if max(offsets) - min(offsets) > cfg['spread']:
            return None
        reference = yaws[0]
        relative = [normalize_angle(y - reference) for y in yaws]
        if max(relative) - min(relative) > math.radians(1.0):
            return None
        return (statistics.median(offsets),
                normalize_angle(reference + statistics.median(relative)))

    # --------------------------------------------------------------- motion
    def _rotate(self, target_yaw: float, deadline: float, cfg: dict) -> bool:
        motion = self.motion
        log = self.node.get_logger()
        delta = normalize_angle(target_yaw - motion.current_yaw())
        gap = self._sweep_gap(delta, cfg)
        if gap is None or gap < cfg['sweep_margin']:
            motion.stop_robot()
            log.error(
                'Post-spin recentering turn refused: swept body clearance '
                f'{"unavailable" if gap is None else f"{gap:.3f}m"} < '
                f'{cfg["sweep_margin"]:.3f}m for {math.degrees(delta):+.1f}deg')
            return False
        ok = motion.rotate_to_yaw(
            normalize_angle(target_yaw), 1.0 if delta >= 0.0 else -1.0,
            cfg['angular_speed'], deadline)
        if not ok:
            log.error(
                'Post-spin recentering turn failed: '
                f'target={math.degrees(target_yaw):+.2f}deg, '
                f'current={math.degrees(motion.current_yaw()):+.2f}deg')
        return ok

    def _drive_straight(self, distance: float, hold_yaw: float,
                        deadline: float, cfg: dict,
                        reverse: bool = False) -> bool:
        motion = self.motion
        log = self.node.get_logger()
        side = 'rear' if reverse else 'front'
        margin = cfg['rear_margin'] if reverse else cfg['front_margin']
        clearance_of = self._rear_clearance if reverse else self._front_clearance
        clearance = clearance_of(cfg)
        if clearance is None or clearance < distance + margin:
            motion.stop_robot()
            log.error(
                f'Post-spin recentering {"reverse" if reverse else "forward"} '
                f'step refused: {side} corridor clearance='
                f'{"unavailable" if clearance is None else f"{clearance:.3f}m"}, '
                f'required={distance + margin:.3f}m')
            return False
        start_x, start_y = motion.current_xy()
        period = 1.0 / max(float(self._p('control_rate_hz')), 1.0)
        sign = -1.0 if reverse else 1.0
        state = {'speed': 0.0, 'reason': ''}

        def traveled() -> float:
            x, y = motion.current_xy()
            return math.hypot(x - start_x, y - start_y)

        def command() -> Twist:
            remaining = max(distance - traveled(), 0.0)
            speed = min(cfg['speed'], max(
                self.FORWARD_MIN_SPEED,
                math.sqrt(2.0 * self.FORWARD_DECEL * remaining)))
            speed = min(speed, state['speed'] + self.FORWARD_ACCEL * period)
            state['speed'] = speed
            heading_error = normalize_angle(hold_yaw - motion.current_yaw())
            angular = max(-self.HEADING_MAX_RATE, min(
                self.HEADING_MAX_RATE, self.HEADING_KP * heading_error))
            return motion.twist(linear_x=sign * speed, angular_z=angular)

        def healthy() -> bool:
            heading_error = normalize_angle(hold_yaw - motion.current_yaw())
            if abs(heading_error) > self.HEADING_GUARD:
                state['reason'] = (
                    f'heading error {math.degrees(heading_error):+.1f}deg')
                return False
            live = clearance_of(cfg)
            remaining = max(distance - traveled(), 0.0)
            if live is None or live < remaining + 0.5 * margin:
                state['reason'] = (
                    f'{side} corridor clearance '
                    f'{"unavailable" if live is None else f"{live:.3f}m"}')
                return False
            return True

        remaining_time = min(
            deadline - time.monotonic(), distance / (0.5 * cfg['speed']) + 5.0)
        if remaining_time <= 0.0:
            motion.stop_robot()
            log.error('Post-spin recentering ran out of time')
            return False
        ok = motion._run_until(
            done_cb=lambda: traveled() >= distance - 0.003,
            cmd_cb=command,
            timeout_sec=remaining_time,
            health_cb=healthy,
            health_error=f'Post-spin recentering {side} guard stopped the robot',
        )
        motion.stop_robot()
        if not ok:
            log.error(
                f'Post-spin recentering {"reverse" if reverse else "forward"} '
                f'step failed: traveled={traveled():.3f}m/{distance:.3f}m'
                + (f', reason={state["reason"]}' if state['reason'] else ''))
        return ok

    # ------------------------------------------------------------ geometry
    def _front_clearance(self, cfg: dict) -> float | None:
        """Free distance ahead of the body front within the body corridor."""
        lidar = getattr(self.motion, 'front_lidar', None)
        if lidar is None:
            return None
        snapshot = lidar.snapshot()
        if snapshot is None:
            return None
        points = lidar.project(snapshot, 0.0, math.pi, 0.05, 3.0)
        if points is None:
            return None
        corridor = cfg['half_width'] + 0.03
        ahead = [p.x - cfg['front_x'] for p in points
                 if abs(p.y) <= corridor and p.x > cfg['front_x'] - 0.01]
        return self._robust_min(ahead, 3.0 - cfg['front_x'])

    def _rear_clearance(self, cfg: dict) -> float | None:
        """Free distance behind the body, in the reverse safety corridor."""
        snapshot = self.motion.lidar.snapshot()
        if snapshot is None:
            return None
        clearances = self.motion._rear_safety_clearances(snapshot)
        if clearances is None:
            return None
        return self._robust_min([value for _, value in clearances], 2.0)

    @classmethod
    def _robust_min(cls, values, empty: float) -> float:
        """Smallest value supported by ROBUST_RANK returns."""
        ordered = sorted(values)
        if len(ordered) < cls.ROBUST_RANK:
            return empty
        return ordered[cls.ROBUST_RANK - 1]

    def _scan_points(self) -> list[tuple[float, float]] | None:
        motion = self.motion
        points: list[tuple[float, float]] = []
        sources = [(motion.lidar, math.pi, math.radians(220.0))]
        front = getattr(motion, 'front_lidar', None)
        if front is None:
            return None
        sources.append((front, 0.0, math.pi))
        for lidar, centre, width in sources:
            snapshot = lidar.snapshot()
            if snapshot is None:
                return None
            projected = lidar.project(snapshot, centre, width, 0.05, 2.0)
            if projected is None:
                return None
            points.extend((p.x, p.y) for p in projected)
        return points

    def _sweep_gap(self, delta: float, cfg: dict) -> float | None:
        """Minimum obstacle gap to the body swept through 0..delta."""
        points = self._scan_points()
        if points is None:
            return None
        rect = (cfg['rear_x'], cfg['front_x'], cfg['half_width'])
        # Returns on/inside the current body are the robot itself.
        obstacles = [p for p in points if self._rect_gap(p, rect) > 0.01]
        if not obstacles:
            return math.inf
        steps = max(int(math.ceil(abs(delta) / self.SWEEP_STEP)), 1)
        # Per obstacle return: its worst gap over every angle and pivot.
        worst = []
        for px, py in obstacles:
            gap = math.inf
            for i in range(steps + 1):
                angle = delta * i / steps
                c, s = math.cos(-angle), math.sin(-angle)
                for pivot in self.SWEEP_PIVOTS_X:
                    x, y = px - pivot, py
                    body = (c * x - s * y + pivot, s * x + c * y)
                    gap = min(gap, self._rect_gap(body, rect))
            worst.append(gap)
        return self._robust_min(worst, math.inf)

    @staticmethod
    def _rect_gap(point, rect) -> float:
        x, y = point
        rear_x, front_x, half_width = rect
        dx = max(rear_x - x, 0.0, x - front_x)
        dy = max(abs(y) - half_width, 0.0)
        if dx == 0.0 and dy == 0.0:
            return -min(x - rear_x, front_x - x, half_width - abs(y))
        return math.hypot(dx, dy)
