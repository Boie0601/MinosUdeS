import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Twist
from minos_interfaces.msg import StateInfo
from std_msgs.msg import Float64

from minos_hardware.key_controller import KeyController


@pytest.fixture
def controller():
    node = SimpleNamespace(
        speed_limit=None,
        speed_limit_received_at=None,
        speed_limit_requested=None,
        speed_limit_requested_at=None,
        speed_limit_request_pub=Mock(),
        get_logger=Mock(return_value=Mock()),
    )
    return node


@pytest.mark.parametrize(
    ("current", "direction", "expected"),
    [(0.5, -1, 0.45), (0.25, 1, 0.30), (0.05, 1, 0.10),
     (0.07, -1, 0.05), (0.48, 1, 0.50)],
)
def test_request_steps_and_clamps(controller, current, direction, expected):
    KeyController.speed_limit_callback(controller, Float64(data=current))
    KeyController.request_speed_limit_change(controller, direction)
    assert controller.speed_limit_request_pub.publish.call_args.args[0].data == expected
    assert controller.speed_limit_requested == expected
    assert controller.speed_limit == current
    KeyController.speed_limit_callback(controller, Float64(data=expected))
    assert controller.speed_limit_requested is None
    assert controller.speed_limit == expected


@pytest.mark.parametrize(("current", "direction"), [(0.05, -1), (0.5, 1)])
def test_no_request_at_boundary(controller, current, direction):
    KeyController.speed_limit_callback(controller, Float64(data=current))
    KeyController.request_speed_limit_change(controller, direction)
    controller.speed_limit_request_pub.publish.assert_not_called()


def test_unavailable_stale_and_unconfirmed_requests(controller):
    KeyController.request_speed_limit_change(controller, -1)
    assert controller.get_logger.return_value.warning.call_count == 1
    KeyController.speed_limit_callback(controller, Float64(data=0.5))
    controller.speed_limit_received_at = time.monotonic() - 4.0
    KeyController.request_speed_limit_change(controller, -1)
    assert controller.get_logger.return_value.warning.call_count == 2
    controller.speed_limit_request_pub.publish.assert_not_called()

    KeyController.speed_limit_callback(controller, Float64(data=0.5))
    KeyController.request_speed_limit_change(controller, -1)
    KeyController.request_speed_limit_change(controller, 1)
    assert controller.speed_limit_request_pub.publish.call_count == 1
    KeyController.speed_limit_callback(controller, Float64(data=0.5))
    assert controller.speed_limit_requested == 0.45
    controller.speed_limit_requested_at = time.monotonic() - 4.0
    KeyController.check_speed_limit_timeout(controller)
    assert controller.speed_limit_requested is None
    assert controller.get_logger.return_value.warning.call_count == 4
    KeyController.request_speed_limit_change(controller, -1)
    assert controller.speed_limit_request_pub.publish.call_count == 2


def test_external_limit_change_is_used_for_next_request(controller):
    KeyController.speed_limit_callback(controller, Float64(data=0.5))
    KeyController.speed_limit_callback(controller, Float64(data=0.2))
    KeyController.request_speed_limit_change(controller, 1)
    assert controller.speed_limit_request_pub.publish.call_args.args[0].data == 0.25


def test_further_decrease_allowed_while_request_pending(controller):
    KeyController.speed_limit_callback(controller, Float64(data=0.5))
    KeyController.request_speed_limit_change(controller, -1)
    KeyController.request_speed_limit_change(controller, -1)
    assert controller.speed_limit_request_pub.publish.call_args.args[0].data == 0.4
    assert controller.speed_limit_requested == 0.4
    KeyController.speed_limit_callback(controller, Float64(data=0.45))
    assert controller.speed_limit_requested == 0.4


def test_matching_refusal_clears_pending_and_reports_reason(controller):
    KeyController.speed_limit_callback(controller, Float64(data=0.3))
    KeyController.request_speed_limit_change(controller, 1)
    KeyController.speed_info_callback(controller, StateInfo(
        kind=StateInfo.KIND_REFUSED, requested="speed_limit:0.35", reason="urgence"))
    assert controller.speed_limit_requested is None
    assert "urgence" in controller.get_logger.return_value.warning.call_args.args[0]


@pytest.mark.parametrize("value", [float("nan"), float("inf"), 0.0, 0.51])
def test_invalid_feedback_is_not_accepted(controller, value):
    KeyController.speed_limit_callback(controller, Float64(data=value))
    assert controller.speed_limit is None
    assert controller.speed_limit_received_at is None
    controller.get_logger.return_value.error.assert_called_once()


@pytest.mark.parametrize(("key", "direction"), [("-", -1), ("+", 1), ("=", 1)])
def test_keyboard_shortcuts_keep_publishing_current_velocity(key, direction):
    node = SimpleNamespace(
        _read_key=Mock(return_value=key),
        check_speed_limit_timeout=Mock(),
        request_speed_limit_change=Mock(),
        robot_state="Manuel",
        target=Twist(),
        command_message=Twist(),
        clip_speed=lambda cmd: cmd,
        cmd_publisher=Mock(return_value=Mock()),
        get_logger=Mock(return_value=Mock()),
    )
    node.target.linear.x = 0.25
    node.command_message.linear.x = 0.25
    KeyController.publish_command(node)
    node.request_speed_limit_change.assert_called_once_with(direction)
    assert node.cmd_publisher.return_value.publish.call_args.args[0].linear.x == 0.25
