"""算法层不依赖 ROS。坐标单位 m，角度单位 rad，左转为正。"""
from typing import Protocol


class Controller(Protocol):
    def command(self, x: float, y: float, yaw: float, speed: float,
                sample_step: int) -> tuple[float, float, float, bool]:
        """返回前轮转角、后轴横向误差、航向误差和是否完成一圈。"""
        ...
