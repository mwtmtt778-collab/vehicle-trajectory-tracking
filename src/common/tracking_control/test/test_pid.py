"""PID 的反馈方向、速度斜坡、地图进度与统一 ROS 入口。"""

import math
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from tracking_control.control_node import ControlNode
from tracking_control.pid_controller import PIDTracker
from tracking_control.step_client import StepClient
from tracking_interfaces.msg import ControlCommand
from tracking_planning.path import ReferencePath
from tracking_planning.site import Shape, sample

LIMIT = math.radians(25.0)


def tracker(kind='rounded_rectangle', reverse=False, **options):
    path = ReferencePath(sample(Shape(kind, reverse=reverse)), stop_at_end=True)
    return PIDTracker(path, 0.66, LIMIT, **options)


def state(step, x=0.0, y=-5.0, yaw=0.0, v=0.0):
    return SimpleNamespace(step=step, x=x, y=y, yaw=yaw, longitudinal_velocity=v)


def test_ramp_uses_sample_time_and_cruise_limit():
    pid = tracker(experiment_speed=2.2)
    speeds = [pid.command(state(i)).target_velocity for i in (0, 1, 4, 100, 200, 220, 300)]
    assert speeds == pytest.approx([0.0, 0.01, 0.04, 1.0, 2.0, 2.2, 2.2])


def test_lateral_pid_heading_and_anti_windup():
    pid = tracker()
    first = pid.command(state(0, y=-4.9))
    assert first.lateral_error == pytest.approx(0.1)
    assert first.target_steering_angle == pytest.approx(-pid.kp * 0.1)
    second = pid.command(state(1, y=-4.9))
    assert second.target_steering_angle < first.target_steering_angle
    # 横向误差减小时微分项抑制纠偏。
    third = pid.command(state(2, y=-4.95))
    assert third.target_steering_angle > -pid.kp * 0.05
    assert tracker().command(state(0, yaw=0.1)).target_steering_angle < 0
    assert tracker().command(state(0, y=-5.1)).target_steering_angle > 0
    saturated = tracker()
    for step in range(200):
        assert saturated.command(state(step, y=-4.0)).target_steering_angle == -LIMIT
    assert saturated.integral_angle == 0.0


def test_pose_error_converges_on_straight():
    pid = tracker()
    x, y, yaw, v = 0.0, -4.75, 0.10, 0.0
    for step in range(320):
        out = pid.command(state(step, x, y, yaw, v))
        v = out.target_velocity
        x += 0.01 * v * math.cos(yaw)
        y += 0.01 * v * math.sin(yaw)
        yaw += 0.01 * v * math.tan(out.target_steering_angle) / 0.66
    assert abs(out.lateral_error) < 0.03
    assert abs(out.heading_error) < 0.03


@pytest.mark.parametrize('reverse', [True, False])
def test_circle_curvature_sign_and_yaw_wrap(reverse):
    pid = tracker('circle', reverse)
    sign = -1 if reverse else 1
    out = pid.command(state(0, 5.0, 0.0, sign * math.pi / 2 + math.tau))
    assert out.target_steering_angle == pytest.approx(sign * math.atan(0.66 / 5.0), abs=0.002)


def test_eight_crossing_and_end():
    pid = tracker('figure_eight')
    path = pid.path
    # 位置沿参考线按控制器给出的速度推进，减速后一个采样点可能持续多帧。
    distance = 0.0
    speed = 0.0
    crossed = False
    for step in range(4000):
        x, y = (np.interp(distance, path.s, axis) for axis in path.xy.T)
        index = min(len(path.heading) - 1, int(np.searchsorted(path.s, distance)))
        out = pid.command(state(step, x, y, path.heading[index], speed))
        assert abs(path.s[path.i] - distance) < 0.01
        if abs(distance - path.s[-1] / 2) < 0.02:
            assert not out.done
            assert out.target_velocity == pid.speed
            crossed = True
        if out.done:
            assert speed < 0.05
            assert out.target_velocity == out.target_steering_angle == 0.0
            break
        speed = out.target_velocity
        distance += speed * 0.01
    assert crossed and out.done


@pytest.mark.parametrize('option', [{'kp': -1.0}, {'kd': math.inf}, {'experiment_speed': math.nan}])
def test_invalid_parameters(option):
    with pytest.raises(ValueError):
        tracker(**option)


def test_pid_ros_start_and_fault(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '94')
    rclpy.init(args=['--ros-args', '-p', 'controller:=pid'])
    node = ControlNode()
    client = StepClient()
    rclpy.get_global_executor().add_node(node)
    try:
        assert isinstance(node.controller, PIDTracker)
        for i in range(5):
            cmd = client.exchange(i, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0)
            assert cmd.status == ControlCommand.TRACKING
            assert cmd.target_velocity == pytest.approx(i * 0.01)
            assert -LIMIT <= cmd.target_steering_angle < 0.0
        cmd = client.exchange(5, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0)
        assert cmd.status == ControlCommand.FAULT
        assert cmd.target_steering_angle == cmd.target_velocity == 0.0
    finally:
        node.destroy_node()
        client.destroy_node()
        rclpy.shutdown()
