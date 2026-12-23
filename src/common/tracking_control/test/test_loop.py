from unittest.mock import Mock

import pytest
import rclpy
from tracking_control.control_node import ControlNode
from tracking_control.controller_base import ControllerResult
from tracking_delay.channel import DelayChannel
from tracking_interfaces.msg import VehicleState, ControlCommand
from tracking_planning.path import ReferencePath, figure_eight


@pytest.fixture
def control(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '92')
    rclpy.init(args=[])
    node = ControlNode()
    node.publisher = Mock()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def command(node, step, **values):
    node.receive(VehicleState(step=step, localization_valid=True, chassis_valid=True, **values))
    return node.publisher.publish.call_args.args[0]


def test_crossing_is_not_finish():
    path = ReferencePath(figure_eight())
    for i in range(0, len(path.xy), 4):
        _, _, done = path.match(*path.xy[i], 0.0)
        assert path.i == i
        assert done == (i == len(path.xy) - 1)


@pytest.mark.parametrize('bad', [dict(x=float('nan')), dict(y=3.0)])
def test_fault_latches_zero(control, bad):
    assert command(control, 0).target_velocity > 0
    assert command(control, 1, **bad).status == ControlCommand.FAULT
    assert command(control, 2).target_velocity == 0


def test_out_of_order_and_gap(control):
    command(control, 0)
    command(control, 0)
    assert control.publisher.publish.call_count == 1
    assert command(control, 2).status == ControlCommand.FAULT


def test_controller_decides_velocity_each_step(control):
    control.controller.command = Mock(side_effect=[
        ControllerResult(0.75, 0.1),
        ControllerResult(-0.25, -0.2),
        ControllerResult(9.0, -1.5),
        ControllerResult(1.0, 0.1, done=True),
    ])
    first = command(control, 0, x=1.0, steering_angle=0.123)
    sample = control.controller.command.call_args.args[0]
    assert sample.x == 1.0 and sample.steering_angle == 0.123
    assert (first.target_velocity, first.target_steering_angle) == (0.75, 0.1)
    second = command(control, 1)
    assert (second.target_velocity, second.target_steering_angle) == (-0.25, -0.2)
    limited = command(control, 2)
    assert limited.target_velocity == control.velocity_limit
    assert limited.target_steering_angle == -control.limit
    final = command(control, 3)
    assert final.status == ControlCommand.FINISHED
    assert final.target_velocity == final.target_steering_angle == 0.


def test_invalid_speed_is_fault(control):
    control.controller.command = Mock(return_value=ControllerResult(float('nan'), 0.1))
    fault = command(control, 0)
    assert fault.status == ControlCommand.FAULT
    assert fault.target_velocity == fault.target_steering_angle == 0.


def test_speed_and_angle_stay_paired_when_delayed(control):
    control.commands = DelayChannel(1)
    control.commands.random.randint = lambda *_: 1
    control.controller.command = Mock(side_effect=[
        ControllerResult(0.75, 0.1), ControllerResult(1.25, 0.2)])
    first = command(control, 0)
    assert first.command_step == -1 and first.target_velocity == 0.0
    second = command(control, 1)
    assert second.command_step == 0
    assert (second.target_velocity, second.target_steering_angle) == (0.75, 0.1)
