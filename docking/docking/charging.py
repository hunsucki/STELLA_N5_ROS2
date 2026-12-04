"""Wireless charger command and physical charging verification."""

import math
import time
from typing import Callable

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool


class ChargingVerifier:
    @staticmethod
    def declare_parameters(node: Node) -> None:
        node.declare_parameter('charger_available_topic', '/sk120/available')
        node.declare_parameter('charger_command_topic', '/sk120/cmd_output')
        node.declare_parameter('battery_state_topic', '/battery_state')
        node.declare_parameter('charging_require_confirmation', False)
        node.declare_parameter('charger_wait_timeout_sec', 18.0)
        node.declare_parameter('charging_stable_sec', 3.0)
        node.declare_parameter('charging_min_current', 0.05)
        node.declare_parameter('charging_status_max_age_sec', 3.0)
        node.declare_parameter('charging_command_rate_hz', 2.0)
        node.declare_parameter('existing_charging_wait_sec', 2.5)

    def __init__(self, node: Node, should_stop: Callable[[], bool]) -> None:
        self.node = node
        self.should_stop = should_stop
        self.last_available: BatteryState | None = None
        self.last_available_at = 0.0
        self.last_battery: BatteryState | None = None
        self.last_battery_at = 0.0
        self.charging_since: float | None = None
        self.command_sent = False
        self.confirmed = False
        self.command_handed_off = False

        self.command_pub = node.create_publisher(
            Bool, node.get_parameter('charger_command_topic').value, 10)
        self.available_sub = node.create_subscription(
            BatteryState,
            node.get_parameter('charger_available_topic').value,
            self._available_callback,
            10)
        self.battery_sub = node.create_subscription(
            BatteryState,
            node.get_parameter('battery_state_topic').value,
            self._battery_callback,
            10)

    def already_charging(self) -> bool:
        return self._battery_is_charging(time.monotonic())

    def wait_for_existing_charge(self) -> bool:
        timeout = float(
            self.node.get_parameter('existing_charging_wait_sec').value)
        deadline = time.monotonic() + max(timeout, 0.0)
        while rclpy.ok() and not self.should_stop():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.already_charging():
                self.confirmed = True
                self.node.get_logger().info(
                    'Robot is already docked and charging; no motion is required')
                return True
            if time.monotonic() >= deadline:
                return False
        return False

    def verify(self) -> bool:
        if not bool(self.node.get_parameter('charging_require_confirmation').value):
            return self._request_start()

        timeout = float(self.node.get_parameter('charger_wait_timeout_sec').value)
        command_rate = float(
            self.node.get_parameter('charging_command_rate_hz').value)
        command_period = 1.0 / max(command_rate, 0.2)
        deadline = time.monotonic() + timeout
        next_command_at = 0.0
        last_log_at = 0.0

        self.node.get_logger().info(
            'Waiting for charger contact and stable charging current...')

        while rclpy.ok() and not self.should_stop():
            now = time.monotonic()
            if now >= deadline:
                self.node.get_logger().error(
                    'Charger contact or stable charging current was not confirmed')
                return False

            rclpy.spin_once(self.node, timeout_sec=0.1)
            now = time.monotonic()

            if self._charger_is_available(now) and now >= next_command_at:
                self.command_pub.publish(Bool(data=True))
                self.command_sent = True
                next_command_at = now + command_period

            if self._charging_is_stable(now):
                self.confirmed = True
                battery = self.last_battery
                assert battery is not None
                self.node.get_logger().info(
                    'Physical docking confirmed: '
                    f'charging current={battery.current:.3f}A')
                return True

            if now - last_log_at >= 1.0:
                if not self._charger_is_available(now):
                    detail = 'waiting for /sk120/available contact'
                elif not self._battery_is_charging(now):
                    detail = 'charger detected; waiting for positive battery current'
                else:
                    detail = 'charging detected; checking stability'
                self.node.get_logger().info(detail)
                last_log_at = now

        return False

    def _request_start(self) -> bool:
        """Hand off one ON command without claiming physical charging."""
        timeout = float(self.node.get_parameter('charger_wait_timeout_sec').value)
        deadline = time.monotonic() + timeout
        self.node.get_logger().info(
            'Requesting charger start; battery current confirmation is disabled')

        while rclpy.ok() and not self.should_stop():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                self.node.get_logger().error(
                    'Charger start command could not be handed off before timeout')
                return False
            if not self.command_sent:
                if self.command_pub.get_subscription_count() == 0:
                    rclpy.spin_once(self.node, timeout_sec=min(0.1, remaining))
                    continue
                self.command_pub.publish(Bool(data=True))
                self.command_sent = True

            # The publisher is RELIABLE. Drain its command before destroying it;
            # a DDS acknowledgement does not confirm the charger hardware state.
            acked = self.command_pub.wait_for_all_acked(
                Duration(seconds=min(0.1, remaining)))
            if self.should_stop() or not rclpy.ok():
                return False
            if acked:
                self.command_handed_off = True
                self.node.get_logger().info(
                    'Charger start command handed off; physical charging was not verified')
                return True
            rclpy.spin_once(self.node, timeout_sec=0.0)

        return False

    def cancel_unconfirmed_charging(self) -> None:
        if (not self.command_sent or self.confirmed or self.command_handed_off
                or not rclpy.ok()):
            return
        for _ in range(5):
            self.command_pub.publish(Bool(data=False))
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _charger_is_available(self, now: float) -> bool:
        msg = self.last_available
        if msg is None or not self._is_fresh(self.last_available_at, now):
            return False
        return (
            msg.present
            and msg.power_supply_status
            == BatteryState.POWER_SUPPLY_STATUS_CHARGING)

    def _battery_is_charging(self, now: float) -> bool:
        msg = self.last_battery
        if msg is None or not self._is_fresh(self.last_battery_at, now):
            return False
        min_current = float(
            self.node.get_parameter('charging_min_current').value)
        return (
            msg.present
            and msg.power_supply_status
            == BatteryState.POWER_SUPPLY_STATUS_CHARGING
            and math.isfinite(msg.current)
            and msg.current >= min_current)

    def _charging_is_stable(self, now: float) -> bool:
        self._update_charging_stability(now)
        if self.charging_since is None:
            return False
        stable_sec = float(self.node.get_parameter('charging_stable_sec').value)
        return now - self.charging_since >= stable_sec

    def _is_fresh(self, received_at: float, now: float) -> bool:
        max_age = float(
            self.node.get_parameter('charging_status_max_age_sec').value)
        return received_at > 0.0 and 0.0 <= now - received_at <= max_age

    def _update_charging_stability(self, now: float) -> None:
        if self._charger_is_available(now) and self._battery_is_charging(now):
            if self.charging_since is None:
                self.charging_since = now
        else:
            self.charging_since = None

    def _available_callback(self, msg: BatteryState) -> None:
        now = time.monotonic()
        # Check the previous samples before refreshing their receipt times:
        # a gap in either stream must restart the continuous stability window.
        self._update_charging_stability(now)
        self.last_available = msg
        self.last_available_at = now
        self._update_charging_stability(now)

    def _battery_callback(self, msg: BatteryState) -> None:
        now = time.monotonic()
        self._update_charging_stability(now)
        self.last_battery = msg
        self.last_battery_at = now
        self._update_charging_stability(now)
