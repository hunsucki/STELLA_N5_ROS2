"""Optional, bounded panel parallelism only AFTER reverse has completed."""
import math
import statistics
import time

from docking.control import spin_for


def final_rotation_clearance(context, xy, yaw, gyro, error, wall_x):
    """Check the stationary body sweep against remembered sides AND live wall.

    Cover pivots from the base origin to 20cm forward (the driven axle),
    +/-0.5deg response reserve, and every corner along the turn. Sampling at
    <=0.25deg costs an additional 1.1mm Lipschitz interpolation reserve.
    """
    if not all(math.isfinite(v) for v in (*xy, yaw, gyro, error, wall_x)):
        return False
    path = context['path']
    heading = context['heading']-(gyro-context['gyro'])
    low, high = min(0., error)-math.radians(.5), max(0., error)+math.radians(.5)
    steps = math.ceil((high-low)/math.radians(.25))
    origin_x, origin_y = context['origin']
    frame = context['yaw']
    for pivot in (0., .20):
        for i in range(steps+1):
            turn = low+(high-low)*i/steps
            x = xy[0]+pivot*(math.cos(yaw)-math.cos(yaw+turn))
            y = xy[1]+pivot*(math.sin(yaw)-math.sin(yaw+turn))
            dx, dy = x-origin_x, y-origin_y
            displacement = (-dx*math.cos(frame)-dy*math.sin(frame),
                            -dx*math.sin(frame)+dy*math.cos(frame))
            progress = context['progress']+math.dist(xy, context['xy'])+pivot*abs(turn)
            side = path.clearance(
                heading-turn, progress, 0., context['uncertainty']+.002,
                displacement=displacement)
            if side < path.side_margin+.0011:
                return False
            for body_x in (-.2295, .2295):
                for body_y in (-.22, .22):
                    wall = (pivot*math.cos(error)
                            +(body_x-pivot)*math.cos(error-turn)
                            +body_y*math.sin(error-turn)-wall_x)
                    if wall < .005+.002+.0011:
                        return False
    return True


class FinalDockAlignment:
    """Best effort: unavailable/unsafe polish must not undo a completed dock."""

    def __init__(self, node, motion, lidar, aligner):
        self.node, self.motion, self.lidar, self.aligner = node, motion, lidar, aligner

    def estimate(self, snapshot):
        # The regular 60deg / 15cm-min-range fit cannot see a panel only
        # ~8cm from this rear scanner. Use a dedicated near-panel crop;
        # never change the approach/reverse estimator's parameters or cache.
        points = self.lidar.project(snapshot, math.pi, math.radians(120), .05, .5)
        if points is None:
            return None
        rear_x = float(self.node.get_parameter('backup_rear_reference_x').value)
        points = [(p.x, p.y) for p in points if 0. <= rear_x-p.x <= .06]
        if len(points) < 20:
            return None
        inliers = self.aligner._ransac_line_inliers(points)
        line = self.aligner._fit_line_pca(inliers)
        if (line is None or len(inliers) < 12 or len(inliers)/len(points) < .8
                or line[1] < .15):
            return None
        error = self.motion.normalize_angle(line[0]-math.pi/2)
        if abs(error) > math.pi/2:
            error = self.motion.normalize_angle(error+math.pi)
        if abs(error) > math.radians(3):
            return None
        wall_x = statistics.median(x*math.cos(error)+y*math.sin(error) for x, y in inliers)
        return error, wall_x

    def run(self):
        motion = self.motion
        motion.stop_robot()
        context = getattr(motion, 'completed_backup_corridor', None)
        if context is None:
            self.node.get_logger().info('Final parallel alignment skipped: no verified side corridor')
            return
        deadline = time.monotonic()+4.
        last_sequence = self.lidar.sequence
        samples, settled = [], 0
        start_gyro = motion.current_integrated_imu_yaw()
        start_wheel = motion.current_wheel_yaw()
        start_yaw = motion.current_yaw()
        start_xy = motion.current_xy()
        reference, direction = None, 0.
        command, previous_time = 0., time.monotonic()
        reason = 'stable near-panel observations unavailable'
        self.node.get_logger().info('Final parallel alignment: backup complete; checking rear panel while stopped')
        try:
            while time.monotonic() < deadline and not motion.should_stop():
                snapshot = self.lidar.snapshot()
                now, gyro = time.monotonic(), motion.current_integrated_imu_yaw()
                header_now = self.node.get_clock().now().nanoseconds
                fresh = (snapshot is not None and motion.odom_is_fresh()
                         and motion.wheel_yaw_is_fresh() and motion.imu_is_fresh()
                         and now-motion.last_odom_received_at <= .15
                         and (header_now-motion.last_odom_stamp_nanoseconds)/1e9 <= .15
                         and now-snapshot.received_at <= .15
                         and (header_now-(snapshot.scan.header.stamp.sec*10**9
                                         +snapshot.scan.header.stamp.nanosec))/1e9 <= .20)
                if not fresh:
                    reason = 'fresh terminal feedback unavailable'
                    break
                turn = gyro-start_gyro
                wheel_turn = motion.normalize_angle(motion.current_wheel_yaw()-start_wheel)
                odom_turn = motion.normalize_angle(motion.current_yaw()-start_yaw)
                if (abs(turn) > math.radians(3) or math.dist(start_xy, motion.current_xy()) > .015
                        or abs(wheel_turn-turn) > math.radians(.5)
                        or abs(odom_turn-turn) > math.radians(.5)):
                    reason = 'terminal rotation/motion bound reached'
                    break
                if snapshot.sequence == last_sequence:
                    motion.cmd_vel_pub.publish(motion.twist(angular_z=command))
                    spin_for(self.node, .02, motion.should_stop)
                    continue
                last_sequence = snapshot.sequence
                estimate = self.estimate(snapshot)
                if estimate is None:
                    reason = 'near-panel fit unavailable'
                    break
                error, wall_x = estimate
                if reference is not None and abs(error+gyro-reference) > math.radians(.5):
                    reason = 'panel/gyro disagreement'
                    break
                samples.append((error, gyro))
                samples = samples[-5:]
                aligned = [e-(gyro-g) for e, g in samples]
                if len(samples) < 5 or max(aligned)-min(aligned) > math.radians(.5):
                    motion.stop_robot()
                    command = 0.
                    spin_for(self.node, .02, motion.should_stop)
                    continue
                error = statistics.median(aligned)
                if reference is None:
                    if not motion.is_stationary(.005):
                        continue
                    reference, direction = error+gyro, math.copysign(1., error)
                if error*direction < 0 and abs(error) > math.radians(.5):
                    reason = 'target crossed; refusing reverse correction'
                    break
                if abs(error) <= math.radians(.5):
                    motion.stop_robot()
                    command = 0.
                    settled = settled+1 if abs(motion.current_stationary_yaw_rate()[0]) <= math.radians(.5) else 0
                    if settled >= 3:
                        self.node.get_logger().info(
                            f'Final parallel alignment complete: panel_error={math.degrees(error):+.2f}deg')
                        return
                elif not final_rotation_clearance(
                        context, motion.current_xy(), motion.current_yaw(), gyro, error, wall_x):
                    reason = 'insufficient side/panel rotation clearance'
                    break
                else:
                    settled = 0
                    requested = direction*min(.025, max(.012, .8*abs(error)))
                    command = motion._limit_command_rate(command, requested, .12*max(now-previous_time, 0.))
                    motion.cmd_vel_pub.publish(motion.twist(angular_z=command))
                previous_time = now
                spin_for(self.node, .02, motion.should_stop)
        finally:
            motion.stop_robot()
        self.node.get_logger().warning(
            'Final parallel alignment ended without forcing further motion: '+reason)
