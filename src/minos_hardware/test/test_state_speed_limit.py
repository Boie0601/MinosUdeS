import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time
from minos_interfaces.msg import StateInfo
from std_msgs.msg import Float64

from minos_hardware.plc_com import PlcCommunication
from minos_hardware.stateMach import RobotStateMachine


@pytest.fixture
def machine():
    node = SimpleNamespace(
        ARRET_URGENCE=RobotStateMachine.ARRET_URGENCE,
        current_state=RobotStateMachine.START,
        approved_speed_limit=0.3,
        applied_speed_limit=0.3,
        speed_limit_pub=Mock(),
        speed_limit_info_pub=Mock(),
        get_logger=Mock(return_value=Mock()),
        get_clock=Mock(return_value=SimpleNamespace(
            now=Mock(return_value=SimpleNamespace(to_msg=Mock(return_value=Time()))))),
    )
    node.publish_approved_speed_limit = lambda: RobotStateMachine.publish_approved_speed_limit(node)
    node.refuse_speed_limit = lambda requested, reason: RobotStateMachine.refuse_speed_limit(
        node, requested, reason)
    return node


@pytest.mark.parametrize("state", [
    RobotStateMachine.START, RobotStateMachine.STOP, RobotStateMachine.MANUEL,
    RobotStateMachine.AUTONOME, RobotStateMachine.ARRET_URGENCE,
])
def test_decrease_allowed_in_every_state(machine, state):
    machine.current_state = state
    RobotStateMachine.speed_limit_request_callback(machine, Float64(data=0.2))
    assert machine.approved_speed_limit == 0.2
    assert machine.speed_limit_pub.publish.call_args.args[0].data == 0.2
    machine.speed_limit_info_pub.publish.assert_not_called()


@pytest.mark.parametrize("state", [
    RobotStateMachine.START, RobotStateMachine.STOP,
    RobotStateMachine.MANUEL, RobotStateMachine.AUTONOME,
])
def test_increase_allowed_outside_emergency(machine, state):
    machine.current_state = state
    RobotStateMachine.speed_limit_request_callback(machine, Float64(data=0.4))
    assert machine.approved_speed_limit == 0.4
    assert machine.speed_limit_pub.publish.call_args.args[0].data == 0.4


def test_emergency_rejects_increase_and_allows_equal(machine):
    machine.current_state = RobotStateMachine.ARRET_URGENCE
    RobotStateMachine.speed_limit_request_callback(machine, Float64(data=0.4))
    assert machine.approved_speed_limit == 0.3
    machine.speed_limit_pub.publish.assert_not_called()
    refusal = machine.speed_limit_info_pub.publish.call_args.args[0]
    assert refusal.kind == StateInfo.KIND_REFUSED
    assert float(refusal.requested.split(":")[1]) == 0.4
    assert "urgence" in refusal.reason
    RobotStateMachine.speed_limit_request_callback(machine, Float64(data=0.3))
    assert machine.speed_limit_pub.publish.call_args.args[0].data == 0.3


def test_emergency_increase_compares_applied_and_approved(machine):
    machine.current_state = RobotStateMachine.ARRET_URGENCE
    machine.approved_speed_limit = 0.4
    machine.applied_speed_limit = 0.2
    RobotStateMachine.speed_limit_request_callback(machine, Float64(data=0.3))
    assert machine.approved_speed_limit == 0.4
    machine.speed_limit_pub.publish.assert_not_called()
    RobotStateMachine.speed_limit_feedback_callback(machine, Float64(data=0.2))
    assert machine.approved_speed_limit == 0.2


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf, 0.0, 0.049, 0.501])
def test_invalid_requests_are_refused(machine, value):
    RobotStateMachine.speed_limit_request_callback(machine, Float64(data=value))
    assert machine.approved_speed_limit == 0.3
    machine.speed_limit_pub.publish.assert_not_called()
    assert machine.speed_limit_info_pub.publish.call_args.args[0].kind == StateInfo.KIND_REFUSED


def test_startup_waits_for_feedback_and_republishes(machine):
    machine.approved_speed_limit = None
    machine.applied_speed_limit = None
    RobotStateMachine.speed_limit_request_callback(machine, Float64(data=0.2))
    assert machine.approved_speed_limit is None
    machine.speed_limit_pub.publish.assert_not_called()
    RobotStateMachine.speed_limit_feedback_callback(machine, Float64(data=0.25))
    assert machine.approved_speed_limit == 0.25
    machine.speed_limit_pub.publish.reset_mock()
    RobotStateMachine.publish_approved_speed_limit(machine)
    assert machine.speed_limit_pub.publish.call_args.args[0].data == 0.25


def test_plc_rejects_late_approval_and_republishes_limit_during_emergency():
    node = SimpleNamespace(
        robot_state="Arret_Urgence", linear_speed_limit=0.2,
        publish_speed_limit=Mock(), get_logger=Mock(return_value=Mock()),
    )
    PlcCommunication.speed_limit_callback(node, Float64(data=0.3))
    assert node.linear_speed_limit == 0.2
    node.publish_speed_limit.assert_called_once()
    node.get_logger.return_value.warn.assert_called_once()
    node.publish_speed_limit.reset_mock()
    PlcCommunication.speed_limit_callback(node, Float64(data=0.1))
    assert node.linear_speed_limit == 0.1
    node.publish_speed_limit.assert_called_once()
    node.robot_state = "Start"
    PlcCommunication.speed_limit_callback(node, Float64(data=0.3))
    assert node.linear_speed_limit == 0.3


def test_emergency_entry_cancels_pending_increase(machine):
    machine.approved_speed_limit = 0.4
    machine.applied_speed_limit = 0.2
    machine.last_emergency_reason = "test"
    machine._publish_info = Mock()
    machine.lock_emergency_stop = Mock()
    RobotStateMachine.on_enter_Arret_Urgence(machine, SimpleNamespace(id="Manuel"))
    assert machine.approved_speed_limit == 0.2
    assert machine.speed_limit_pub.publish.call_args.args[0].data == 0.2
    assert machine.lock_emergency_stop.publish.call_args.args[0].data is True
