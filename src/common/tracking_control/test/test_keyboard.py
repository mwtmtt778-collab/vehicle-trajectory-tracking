"""按键语义和实际 ROS 2 同步收发，测试不启动图形窗口。"""
import math
import os
from unittest.mock import Mock

import rclpy

from tracking_control.control_node import ControlNode
from tracking_control.step_client import StepClient
from tracking_interfaces.msg import ControlCommand, VehicleState
from tracking_control.keyboard_controller import KeyboardController, Keys


def test_window_combination_release_and_stop():
    keys = Keys(window=True)
    assert keys.update(b'wa', 0) == (0.2, math.radians(10))
    assert keys.update(b'', 2) == (0.2, math.radians(10))
    assert keys.update(b'A', 3) == (0.2, 0.)
    assert keys.update(b'W', 4) == (0., 0.)
    assert keys.update(b'sd', 5) == (-0.2, math.radians(-10))
    assert keys.update(b' ', 6) == (0., 0.)
    assert keys.update(b'wasd', 7) == (0., 0.)


def test_terminal_arrows_and_independent_timeout():
    keys = Keys(window=False)
    assert keys.update(b'\x1b[', 0) == (0., 0.)
    assert keys.update(b'A', 0.01) == (0.2, 0.)
    assert keys.update(b'\x1b[D', 0.2) == (0.2, math.radians(10))
    assert keys.update(b'', 0.4) == (0., math.radians(10))
    assert keys.update(b'', 0.6) == (0., 0.)
    assert keys.update(b'\x1b[B\x1b[C', 1) == (-0.2, math.radians(-10))
    assert keys.update(b' ', 1.01) == (0., 0.)


def test_keyboard_ros_exchange_and_quit(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    rclpy.init(args=[])
    bridge = StepClient()
    reader, writer = os.pipe()
    controller = ControlNode(keyboard_fd=reader, window=True)
    assert controller.get_name() == 'control_node'
    assert isinstance(controller.controller, KeyboardController)
    assert controller.states is controller.commands is None
    assert not isinstance(controller.controller, rclpy.node.Node)
    rclpy.get_global_executor().add_node(controller)
    try:
        for step, data in enumerate([b'wd', b'q', b'w']):
            os.write(writer, data)
            cmd = bridge.exchange(step, 1., 12., 0., 0., 0., 0.)
            assert cmd.header.stamp.nanosec == step * 10_000_000
            assert cmd.step == step
            # Q 后继续发送停车反馈，但不再调用算法，来源步号停在退出帧。
            assert cmd.state_step == min(step, 1)
            if step == 0:
                assert cmd.command_step == step
                assert cmd.status == ControlCommand.TRACKING
                assert cmd.target_velocity == 0.2
                assert cmd.target_steering_angle == math.radians(-10)
            else:
                assert cmd.status == ControlCommand.FINISHED
                assert cmd.target_velocity == cmd.target_steering_angle == 0.
    finally:
        controller.destroy_node()
        bridge.destroy_node()
        os.close(reader)
        os.close(writer)
        rclpy.shutdown()


def test_standalone_invalid_state_timeout_recovery_and_quit(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    rclpy.init(args=[])
    reader, writer = os.pipe()
    controller = ControlNode(keyboard_fd=reader)
    controller.publisher = Mock()

    def latest():
        return controller.publisher.publish.call_args.args[0]

    try:
        os.write(writer, b'w')
        controller.poll_terminal()
        controller.publisher.publish.assert_not_called()
        state = VehicleState(step=4, localization_valid=True, chassis_valid=True)
        controller.receive(state)
        assert latest().target_velocity == 0.0

        os.write(writer, b'wa')
        state.step = 5
        state.chassis_valid = False
        controller.receive(state)
        assert latest().status == ControlCommand.FAULT
        assert latest().target_velocity == latest().target_steering_angle == 0.

        state.chassis_valid = True
        state.step = 7
        os.write(writer, b's')
        controller.receive(state)
        assert latest().target_velocity == -0.2

        controller.last_received -= 1.0
        controller.poll_terminal()
        assert latest().status == ControlCommand.FAULT
        assert latest().target_velocity == latest().target_steering_angle == 0.
        state.step = 12
        controller.receive(state)
        assert latest().target_velocity == 0.
        assert latest().status == ControlCommand.TRACKING

        os.write(writer, b'q')
        controller.poll_terminal()
        assert controller.controller.quit
        assert latest().status == ControlCommand.FINISHED
        assert latest().target_velocity == latest().target_steering_angle == 0.
    finally:
        controller.destroy_node()
        os.close(reader)
        os.close(writer)
        rclpy.shutdown()
