"""Command handoff and optional physical charging verification contracts."""

from types import SimpleNamespace
from unittest.mock import Mock

from docking.charging import ChargingVerifier
import pytest
from sensor_msgs.msg import BatteryState


@pytest.fixture
def verifier(monkeypatch):
    parameters = {}
    node = SimpleNamespace(
        declare_parameter=lambda name, default: parameters.setdefault(name, default),
        get_parameter=lambda name: SimpleNamespace(value=parameters[name]),
        create_publisher=Mock(), create_subscription=Mock(),
        get_logger=Mock(),
    )
    ChargingVerifier.declare_parameters(node)
    clock = [100.0]
    monkeypatch.setattr('docking.charging.time.monotonic', lambda: clock[0])
    monkeypatch.setattr('docking.charging.rclpy.ok', lambda: True)
    monkeypatch.setattr('docking.charging.rclpy.spin_once',
                        lambda node, timeout_sec: clock.__setitem__(
                            0, clock[0] + timeout_sec))
    return ChargingVerifier(node, lambda: False), clock


def charging_sample(current=0.2, present=True):
    return BatteryState(
        present=present, current=current,
        power_supply_status=BatteryState.POWER_SUPPLY_STATUS_CHARGING)


def deliver(verifier):
    verifier._available_callback(charging_sample())
    verifier._battery_callback(charging_sample())


def test_continuous_charge_succeeds_only_after_stability_window(verifier):
    charge, clock = verifier
    for second in range(4):
        clock[0] = 100.0 + second
        deliver(charge)
        assert charge._charging_is_stable(clock[0]) == (second == 3)


@pytest.mark.parametrize('stream', ['battery', 'available', 'both'])
def test_stream_gap_restarts_stability_even_without_polling(verifier, stream):
    charge, clock = verifier
    deliver(charge)
    for second in range(1, 5):
        clock[0] = 100.0 + second
        if stream == 'battery':
            charge._available_callback(charging_sample())
        elif stream == 'available':
            charge._battery_callback(charging_sample())
    deliver(charge)
    assert charge.charging_since == clock[0]
    assert not charge._charging_is_stable(clock[0])
    for second in range(1, 4):
        clock[0] = 104.0 + second
        deliver(charge)
    assert charge._charging_is_stable(clock[0])


def test_contact_loss_restarts_window_between_polls(verifier):
    charge, clock = verifier
    deliver(charge)
    clock[0] += 2.0
    charge._available_callback(charging_sample(present=False))
    assert charge.charging_since is None
    deliver(charge)
    clock[0] += 1.0
    deliver(charge)
    assert not charge._charging_is_stable(clock[0])


@pytest.mark.parametrize('current', [float('inf'), float('-inf'), float('nan'), -0.2, 0.0])
def test_invalid_or_noncharging_current_cannot_confirm_charge(verifier, current):
    charge, clock = verifier
    deliver(charge)
    charge._battery_callback(charging_sample(current=current))
    assert not charge.already_charging()
    assert charge.charging_since is None
    assert not charge._charging_is_stable(clock[0])


def test_polling_expired_samples_clears_stability(verifier):
    charge, clock = verifier
    deliver(charge)
    clock[0] += 3.1
    assert not charge._charging_is_stable(clock[0])
    assert charge.charging_since is None


def test_default_handoff_succeeds_without_contact_or_current_and_keeps_output(verifier):
    charge, _ = verifier
    charge.command_pub.get_subscription_count.return_value = 1
    charge.command_pub.wait_for_all_acked.return_value = True
    assert charge.verify()
    assert charge.last_available is charge.last_battery is None
    assert charge.command_handed_off
    assert not charge.confirmed
    charge.cancel_unconfirmed_charging()
    assert [call.args[0].data for call in charge.command_pub.publish.call_args_list] == [True]


def test_handoff_waits_for_discovery_before_sending_once(verifier):
    charge, clock = verifier
    charge.command_pub.get_subscription_count.side_effect = [0, 0, 1]
    charge.command_pub.wait_for_all_acked.return_value = True
    assert charge.verify()
    assert clock[0] == pytest.approx(100.2)
    charge.command_pub.publish.assert_called_once()


def test_missing_subscriber_times_out_without_claiming_success_or_publishing(verifier):
    charge, clock = verifier
    charge.command_pub.get_subscription_count.return_value = 0
    assert not charge.verify()
    assert clock[0] == pytest.approx(118.0)
    assert not charge.command_handed_off
    charge.command_pub.publish.assert_not_called()


def test_handoff_retries_ack_wait_without_republishing(verifier):
    charge, _ = verifier
    charge.command_pub.get_subscription_count.return_value = 1
    charge.command_pub.wait_for_all_acked.side_effect = [False, False, True]
    assert charge.verify()
    assert charge.command_pub.wait_for_all_acked.call_count == 3
    charge.command_pub.publish.assert_called_once()


def test_unacknowledged_command_times_out_and_cleanup_requests_off(verifier):
    charge, clock = verifier
    charge.command_pub.get_subscription_count.return_value = 1

    def no_ack(timeout):
        clock[0] += max(timeout.nanoseconds / 1e9, .001)
        return False

    charge.command_pub.wait_for_all_acked.side_effect = no_ack
    assert not charge.verify()
    assert not charge.command_handed_off
    assert not charge.confirmed
    charge.cancel_unconfirmed_charging()
    assert [call.args[0].data for call in charge.command_pub.publish.call_args_list] == (
        [True] + [False] * 5)


@pytest.mark.parametrize('after_publish', [False, True])
def test_cancellation_never_becomes_successful_handoff(verifier, after_publish):
    charge, _ = verifier
    charge.command_pub.get_subscription_count.return_value = 1
    charge.command_pub.wait_for_all_acked.return_value = True
    charge.should_stop = lambda: not after_publish or charge.command_sent
    assert not charge.verify()
    assert not charge.command_handed_off
    charge.cancel_unconfirmed_charging()
    assert [call.args[0].data for call in charge.command_pub.publish.call_args_list] == (
        [True] + [False] * 5 if after_publish else [])


def test_confirmation_override_still_requires_stable_physical_current(verifier, monkeypatch):
    charge, clock = verifier
    original = charge.node.get_parameter
    charge.node.get_parameter = lambda name: (
        SimpleNamespace(value=True) if name == 'charging_require_confirmation'
        else original(name))
    charge._request_start = Mock(side_effect=AssertionError('must verify physical charging'))

    def spin(node, timeout_sec):
        clock[0] += timeout_sec
        deliver(charge)

    monkeypatch.setattr('docking.charging.rclpy.spin_once', spin)
    assert charge.verify()
    assert clock[0] >= 103.0
    assert charge.confirmed
    assert not charge.command_handed_off
    charge.cancel_unconfirmed_charging()
    assert all(call.args[0].data for call in charge.command_pub.publish.call_args_list)
