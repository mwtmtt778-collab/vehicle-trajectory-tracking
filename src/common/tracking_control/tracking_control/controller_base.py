"""控制器只读车辆状态，返回速度、前轮转角和可选的轨迹误差。"""
from dataclasses import dataclass
import math
from typing import Protocol


class State(Protocol):
    """VehicleState 中控制算法需要的字段。算法可脱离 ROS 单独测试。"""
    x: float
    y: float
    yaw: float
    longitudinal_velocity: float
    step: int


@dataclass(frozen=True)
class ControllerResult:
    target_velocity: float                # m/s，后退为负
    target_steering_angle: float          # rad，左转为正
    lateral_error: float | None = None    # m，手动驾驶没有参考轨迹
    heading_error: float | None = None    # rad
    done: bool = False


class Controller(Protocol):
    def command(self, state: State) -> ControllerResult:
        ...


def approach_speed(path, cruise):
    """场地单圈在终点前按剩余弧长减速，避免 8 字交点触发。保留原实验恒速基线。"""
    if not path.stop_at_end:
        return cruise
    remaining = path.s[-1] - path.s[path.i]
    # 仿真减速度目标 1.5 m/s²，低于 Gazebo 模型的 2.5 m/s² 斜率上限。
    return min(cruise, math.sqrt(2 * 1.5 * remaining))
