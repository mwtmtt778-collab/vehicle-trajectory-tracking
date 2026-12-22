from unittest.mock import Mock

import pytest
import rclpy
from tracking_control.control_node import ControlNode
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
