import math
import struct
import time
import uuid
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import Float64

from minos_hardware import key_controller, plc_com, stateMach


def test_configured_linear_ceilings_match():
    src = Path(__file__).resolve().parents[2]
    with (src / "minos_navigation/config/nav2_params.yaml").open() as config:
        nav = yaml.safe_load(config)
    with (src / "minos_teleop/config/joystick.yaml").open() as config:
        joystick = yaml.safe_load(config)["teleop_node"]["ros__parameters"]
    ceiling = plc_com.MAX_LINEAR_SPEED_LIMIT
    assert ceiling == 0.5
    assert key_controller.MAX_LINEAR_SPEED == ceiling
    assert nav["controller_server"]["ros__parameters"]["FollowPath"]["desired_linear_vel"] == ceiling
    smoother = nav["velocity_smoother"]["ros__parameters"]
    assert smoother["max_velocity"][0] == ceiling
    assert smoother["min_velocity"][0] == -ceiling
    assert joystick["scale_linear"]["x"] == ceiling
    assert joystick["scale_linear_turbo"]["x"] == ceiling


def test_speed_limit_requests_validate_and_publish():
    node = SimpleNamespace(
        linear_speed_limit=0.5,
        robot_state="Manuel",
        publish_speed_limit=Mock(),
        get_logger=Mock(return_value=Mock()),
    )
    for value in (0.05, 0.3, 0.5):
        plc_com.PlcCommunication.speed_limit_callback(node, Float64(data=value))
        assert node.linear_speed_limit == value
    assert node.publish_speed_limit.call_count == 3

    for value in (-1.0, 0.0, 0.049, 0.5001, 1.0, math.nan, math.inf, -math.inf):
        plc_com.PlcCommunication.speed_limit_callback(node, Float64(data=value))
        assert node.linear_speed_limit == 0.5
    assert node.publish_speed_limit.call_count == 3
    assert node.get_logger.return_value.error.call_count == 8


@pytest.mark.parametrize(("limit", "nav_limit"), [(0.05, 0.05), (0.1, 0.1), (0.5, 0.5)])
def test_published_limits_preserve_nav2_ceiling(limit, nav_limit):
    node = SimpleNamespace(
        linear_speed_limit=limit,
        speed_limit_pub=Mock(),
        nav2_speed_limit_pub=Mock(),
        get_clock=Mock(return_value=SimpleNamespace(
            now=Mock(return_value=SimpleNamespace(to_msg=Mock(return_value=None))))),
    )
    # A real ROS time message is required by SpeedLimit.header.
    from builtin_interfaces.msg import Time
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    plc_com.PlcCommunication.publish_speed_limit(node)
    assert node.speed_limit_pub.publish.call_args.args[0].data == limit
    msg = node.nav2_speed_limit_pub.publish.call_args.args[0]
    assert msg.speed_limit == nav_limit
    assert msg.percentage is False


@pytest.mark.parametrize(("speed", "expected"), [(-1.0, -0.5), (-0.25, -0.25), (0.25, 0.25), (1.0, 0.5)])
def test_keyboard_speed_ceiling(speed, expected):
    cmd = Twist()
    cmd.linear.x = speed
    key_controller.KeyController.clip_speed(None, cmd)
    assert cmd.linear.x == expected


@pytest.mark.parametrize(
    ("linear", "angular", "limit", "expected_linear", "expected_angular"),
    [(0.8, 0.4, 0.4, 0.4, 0.2), (-0.8, 0.4, 0.4, -0.4, 0.2),
     (0.2, 0.4, 0.4, 0.2, 0.4), (0.0, 0.4, 0.4, 0.0, 0.4),
     (1.0, 0.0, 0.5, 0.5, 0.0), (-1.0, 0.0, 0.5, -0.5, 0.0)],
)
def test_plc_command_limit_preserves_curvature(
    monkeypatch, linear, angular, limit, expected_linear, expected_angular
):
    monkeypatch.setattr(plc_com.time, "monotonic", lambda: 10.05)
    monkeypatch.setattr(plc_com, "ACC_MAX", 100.0)
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = linear, angular
    node = SimpleNamespace(
        conn_tx=Mock(), state_map={"Manuel": 3}, robot_state="Manuel",
        lin=cmd.linear, ang=cmd.angular, previous_cmd_time=10.0,
        last_cmd_rx_time=10.0, v_left_ms=0.0, v_right_ms=0.0,
        linear_speed_limit=limit, mech_rpm_to_erpm=lambda rpm: round(rpm),
    )
    plc_com.PlcCommunication.send_to_plc(node)
    left = expected_linear - expected_angular * plc_com.DISTANCE_ENTRE_ROUES / 2
    right = expected_linear + expected_angular * plc_com.DISTANCE_ENTRE_ROUES / 2
    assert node.v_left_ms == pytest.approx(left)
    assert node.v_right_ms == pytest.approx(right)
    payload = node.conn_tx.sendall.call_args.args[0]
    assert struct.unpack(">iii", payload)[2] == 3


def test_watchdog_and_acceleration_ramp_remain_active(monkeypatch):
    monkeypatch.setattr(plc_com.time, "monotonic", lambda: 10.05)
    cmd = Twist()
    cmd.linear.x = 0.8
    node = SimpleNamespace(
        conn_tx=Mock(), state_map={"Manuel": 3}, robot_state="Manuel",
        lin=cmd.linear, ang=cmd.angular, previous_cmd_time=10.0,
        last_cmd_rx_time=9.0, v_left_ms=0.4, v_right_ms=0.4,
        linear_speed_limit=0.1, mech_rpm_to_erpm=lambda rpm: round(rpm),
    )
    plc_com.PlcCommunication.send_to_plc(node)
    expected = 0.4 - plc_com.ACC_MAX * 0.05
    assert node.v_left_ms == pytest.approx(expected)
    assert node.v_right_ms == pytest.approx(expected)


def test_lower_limit_uses_existing_deceleration_ramp(monkeypatch):
    monkeypatch.setattr(plc_com.time, "monotonic", lambda: 10.05)
    cmd = Twist()
    cmd.linear.x = 0.8
    node = SimpleNamespace(
        conn_tx=Mock(), state_map={"Manuel": 3}, robot_state="Manuel",
        lin=cmd.linear, ang=cmd.angular, previous_cmd_time=10.0,
        last_cmd_rx_time=10.0, v_left_ms=0.4, v_right_ms=0.4,
        linear_speed_limit=0.1, mech_rpm_to_erpm=lambda rpm: round(rpm),
    )
    plc_com.PlcCommunication.send_to_plc(node)
    expected = 0.4 - plc_com.ACC_MAX * 0.05
    assert node.v_left_ms == pytest.approx(expected)
    assert node.v_right_ms == pytest.approx(expected)


def test_ros_speed_limit_round_trip(monkeypatch):
    prefix = f"/speed_limit_test_{uuid.uuid4().hex}"
    topics = (
        "/minos/linear_speed_limit/request", "/minos/linear_speed_limit", "/speed_limit",
        "/manuel_active", "/cmd_vel_teleop", "/cmd_vel", "/key_state",
        "/minos/linear_speed_limit/approved", "/minos/linear_speed_limit/info",
        "/robot_state", "/cmd_vel_state_mach", "/emergency_stop_2", "/block_stop",
        "/block_autonome", "/minos/state_info", "/emergency_stop", "/plc_state",
        "/motor_left_state", "/motor_right_state", "/camera/camera/color/image_raw",
        "/scan", "/joy", "/minos/state_request",
    )
    args = ["--ros-args"]
    for index, topic in enumerate(topics):
        args.extend(["-r", f"{topic}:={prefix}/topic_{index}"])
    monkeypatch.setattr(plc_com.socket, "socket", Mock())
    monkeypatch.setattr(plc_com.threading, "Thread", Mock())
    monkeypatch.setattr(key_controller, "_setup_terminal", Mock())
    monkeypatch.setattr(key_controller.KeyController, "_read_key", Mock(return_value=""))
    received_approvals = []
    original_callback = plc_com.PlcCommunication.speed_limit_callback

    def observe_approval(node, msg):
        received_approvals.append(msg.data)
        original_callback(node, msg)

    monkeypatch.setattr(plc_com.PlcCommunication, "speed_limit_callback", observe_approval)
    rclpy.init(args=args)
    plc = None
    observer = None
    keyboard = None
    machine = None
    try:
        plc = plc_com.PlcCommunication()
        machine = stateMach.RobotStateMachine()
        keyboard = key_controller.KeyController()
        observer = rclpy.create_node("speed_limit_test")
        request = observer.create_publisher(Float64, topics[0], 10)
        delayed_approval = observer.create_publisher(Float64, topics[7], 10)
        limits = []
        nav_limits = []
        observer.create_subscription(Float64, topics[1], lambda msg: limits.append(msg.data), 10)
        observer.create_subscription(SpeedLimit, topics[2], lambda msg: nav_limits.append(msg.speed_limit), 10)

        def wait_until(predicate):
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and not predicate():
                rclpy.spin_once(plc, timeout_sec=0.05)
                rclpy.spin_once(machine, timeout_sec=0.05)
                rclpy.spin_once(keyboard, timeout_sec=0.05)
                rclpy.spin_once(observer, timeout_sec=0.05)
            assert predicate()

        wait_until(lambda: request.get_subscription_count() > 0 and bool(limits) and bool(nav_limits)
                   and machine.approved_speed_limit == 0.5)
        assert plc.linear_speed_limit == 0.5
        assert limits[-1] == 0.5
        assert nav_limits[-1] == 0.5
        request.publish(Float64(data=0.25))
        wait_until(lambda: 0.25 in limits and 0.25 in nav_limits)
        assert plc.linear_speed_limit == 0.25
        wait_until(lambda: keyboard.speed_limit == 0.25)
        keyboard.request_speed_limit_change(1)
        wait_until(lambda: plc.linear_speed_limit == 0.30 and
                   keyboard.speed_limit_requested is None and 0.30 in nav_limits)
        assert keyboard.speed_limit == 0.30
        machine.Urgence("test")
        wait_until(lambda: plc.robot_state == "Arret_Urgence")
        keyboard.request_speed_limit_change(1)
        wait_until(lambda: keyboard.speed_limit_requested is None)
        assert machine.approved_speed_limit == 0.30
        assert plc.linear_speed_limit == 0.30
        keyboard.request_speed_limit_change(-1)
        wait_until(lambda: plc.linear_speed_limit == 0.25 and keyboard.speed_limit_requested is None)
        assert machine.approved_speed_limit == 0.25
        wait_until(lambda: delayed_approval.get_subscription_count() > 0)
        limits.clear()
        received_approvals.clear()
        delayed_approval.publish(Float64(data=0.4))
        wait_until(lambda: 0.4 in received_approvals and 0.25 in limits)
        assert plc.linear_speed_limit == 0.25
        assert machine.approved_speed_limit == 0.25
        machine.Fin_Urgence()
        wait_until(lambda: plc.robot_state != "Arret_Urgence")
        keyboard.request_speed_limit_change(1)
        wait_until(lambda: plc.linear_speed_limit == 0.30 and keyboard.speed_limit_requested is None)
        plc.close_all()
        plc.destroy_node()
        plc = plc_com.PlcCommunication()
        assert plc.linear_speed_limit == 0.5
        wait_until(lambda: plc.linear_speed_limit == 0.3)
        machine.destroy_node()
        machine = None
        request.publish(Float64(data=0.1))
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            rclpy.spin_once(plc, timeout_sec=0.05)
            rclpy.spin_once(observer, timeout_sec=0.05)
        assert plc.linear_speed_limit == 0.3
        machine = stateMach.RobotStateMachine()
        assert machine.approved_speed_limit is None
        wait_until(lambda: machine.approved_speed_limit == 0.3)
    finally:
        if plc is not None:
            plc.close_all()
            plc.destroy_node()
        if observer is not None:
            observer.destroy_node()
        if keyboard is not None:
            keyboard.destroy_node()
        if machine is not None:
            machine.destroy_node()
        rclpy.shutdown()
