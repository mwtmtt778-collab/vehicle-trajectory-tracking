"""每收到一个仿真或回放采样步，返回一个内部命令。没有硬件发布端。"""
import math

import rclpy
from rclpy.node import Node

from tracking_delay.channel import DelayChannel
from tracking_interfaces.msg import ControlCommand, VehicleState
from tracking_planning.path import ReferencePath, figure_eight
from .controller_base import Controller
from .preview_controller import PreviewTracker, Vehicle
from .pure_pursuit import PurePursuit


class ControlNode(Node):
    def __init__(self):
        super().__init__('control_node')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.speed = param('target_speed', 2.0)
        self.limit = math.radians(param('steering_limit_deg', 25.0))
        base = param('wheelbase', 0.66)
        scale = param('path_scale', 18.0)
        if not all(math.isfinite(v) and v > 0 for v in (base, scale, self.speed, self.limit)):
            raise ValueError('速度、轴距、轨迹尺度和转角限值必须是有限正数')
        path = ReferencePath(figure_eight(scale))
        mode = param('controller', 'pure_pursuit')
        self.controller: Controller
        if mode == 'pure_pursuit':
            self.controller = PurePursuit(path, base, param('lookahead', 1.3))
        elif mode == 'preview':
            lr = param('cg_from_rear', 0.33)
            car = Vehicle(param('mass', 125.0), param('yaw_inertia', 23.0),
                          base - lr, lr, param('front_stiffness', 12000.0),
                          param('rear_stiffness', 12000.0), 0.01)
            self.controller = PreviewTracker(path, self.speed, car,
                                             param('weights', [2.0, 0.01, 0.5, 0.01]))
        else:
            raise ValueError(f'未接入的控制器 {mode}')

        seed = param('seed', 42)
        self.states = DelayChannel(param('state_delay_steps', 0), seed)
        self.commands = DelayChannel(param('input_delay_steps', 0), seed + 1)
        self.status = ControlCommand.TRACKING
        self.last_step = -1
        self.last_result = None
        self.publisher = self.create_publisher(ControlCommand, 'vehicle/command', 1)
        self.create_subscription(VehicleState, 'vehicle/state', self.receive, 1)

    def receive(self, state):
        if state.step <= self.last_step:
            return
        out = ControlCommand()
        out.header = state.header
        out.step = state.step
        values = (state.x, state.y, state.yaw, state.longitudinal_velocity)
        if (not state.localization_valid or not state.chassis_valid
                or state.step != self.last_step + 1 or not all(map(math.isfinite, values))):
            self.status = ControlCommand.FAULT
        self.last_step = state.step

        if self.status == ControlCommand.TRACKING:
            previous = self.states.latest_step
            sample = self.states.exchange(state.step, values)
            if sample is not None:
                if self.states.latest_step != previous:
                    self.last_result = self.controller.command(*sample, self.states.latest_step)
                angle, lateral, _, done = self.last_result
                if not math.isfinite(angle) or not math.isfinite(lateral) or abs(lateral) > 2.0:
                    self.status = ControlCommand.FAULT
                elif done:
                    self.status = ControlCommand.FINISHED
                else:
                    target = self.commands.exchange(state.step, angle)
                    if target is not None:
                        out.target_velocity = self.speed
                        out.target_steering_angle = float(max(-self.limit, min(self.limit, target)))

        out.status = self.status
        out.state_step = self.states.latest_step
        # 终点和故障的零值直接生效，不能把它们标成上一条延迟转角。
        out.command_step = (self.commands.latest_step
                            if self.status == ControlCommand.TRACKING else -1)
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
