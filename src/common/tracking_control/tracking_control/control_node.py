"""统一控制入口。controller 参数在启动时选择算法，所有模式共用状态和指令话题。"""
import math
import sys
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.parameter import Parameter

from tracking_delay.channel import DelayChannel
from tracking_interfaces.msg import ControlCommand, VehicleState
from tracking_planning.path import ReferencePath, figure_eight
from .controller_base import Controller
from .keyboard_controller import KeyboardController, terminal_input
from .pid_controller import PIDTracker
from .preview_controller import PreviewTracker, Vehicle
from .pure_pursuit import PurePursuit


class ControlNode(Node):
    def __init__(self, *, keyboard_fd=None, window=False):
        # 专用键盘入口传入输入设备，不能因缺省参数意外启动自动跟踪。
        overrides = [Parameter('controller', value='keyboard')] if keyboard_fd is not None else []
        super().__init__('control_node', parameter_overrides=overrides)
        self.mode = self.declare_parameter(
            'controller', 'pure_pursuit', ParameterDescriptor(read_only=True)).value
        self.limit = math.radians(self.param('steering_limit_deg', 25.0))
        self.velocity_limit = self.param('velocity_limit', 5.0)
        if not all(math.isfinite(v) and v > 0 for v in (self.limit, self.velocity_limit)):
            raise ValueError('速度和转角限值必须是有限正数')

        self.controller: Controller = self.create_controller(keyboard_fd, window)
        self.get_logger().info(f'当前控制器 controller={self.mode}')

        # 只有轨迹跟踪实验可以注入时延。零时延和键盘模式共用直通路径。
        self.states = self.commands = None
        if self.mode != 'keyboard':
            seed = self.param('seed', 42)
            state_delay = self.param('state_delay_steps', 0)
            input_delay = self.param('input_delay_steps', 0)
            if state_delay:
                self.states = DelayChannel(state_delay, seed)
            if input_delay:
                self.commands = DelayChannel(input_delay, seed + 1)
        self.status = ControlCommand.TRACKING
        self.last_step = self.state_step = -1
        self.last_result = None
        self.last_state = None
        self.last_received = -math.inf
        self.publisher = self.create_publisher(ControlCommand, 'vehicle/command', 1)
        self.create_subscription(VehicleState, 'vehicle/state', self.receive, 1)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def create_controller(self, keyboard_fd, window):
        """控制器选择在这里。只有自动跟踪算法需要参考轨迹。"""
        if self.mode == 'keyboard':
            return KeyboardController(keyboard_fd if keyboard_fd is not None else sys.stdin.fileno(),
                                      window)
        base = self.param('wheelbase', 0.66)
        scale = self.param('path_scale', 18.0)
        if not all(math.isfinite(v) and v > 0 for v in (base, scale)):
            raise ValueError('轴距和轨迹尺度必须是有限正数')
        filename = self.param('trajectory_file', '')
        if filename:
            from tracking_planning.site import load_site_path
            path = load_site_path(filename)
        else:
            path = ReferencePath(figure_eight(scale))
        self.expected_frame = path.frame_id
        # 不传实验参数时由算法使用自己的默认速度。
        experiment_speed = self.param('experiment_speed', Parameter.Type.DOUBLE)
        if self.mode == 'pure_pursuit':
            return PurePursuit(path, base, self.param('lookahead', 1.3), experiment_speed)
        if self.mode == 'pid':
            return PIDTracker(path, base, self.limit, kp=self.param('kp', 0.95),
                              ki=self.param('ki', 0.06), kd=self.param('kd', 0.28),
                              heading_gain=self.param('heading_gain', 0.95),
                              experiment_speed=experiment_speed)
        if self.mode == 'preview':
            lr = self.param('cg_from_rear', 0.33)
            car = Vehicle(self.param('mass', 125.0), self.param('yaw_inertia', 23.0),
                          base - lr, lr, self.param('front_stiffness', 12000.0),
                          self.param('rear_stiffness', 12000.0), 0.01)
            weights = self.param('weights', [2.0, 0.01, 0.5, 0.01])
            return PreviewTracker(path, car, weights, experiment_speed)
        raise ValueError(f'未接入的控制器 {self.mode}')

    def compute(self, state):
        sample = self.states.exchange(state.step, state) if self.states else state
        if sample is None:
            return None
        if sample.step != self.state_step:
            self.state_step = sample.step
            self.last_result = self.controller.command(sample)
        result = self.last_result
        lateral = result.lateral_error
        if (not math.isfinite(result.target_velocity)
                or not math.isfinite(result.target_steering_angle)
                or (lateral is not None and (not math.isfinite(lateral) or abs(lateral) > 2.0))):
            self.status = ControlCommand.FAULT
        elif result.done:
            self.status = ControlCommand.FINISHED
        else:
            return self.commands.exchange(state.step, result) if self.commands else result
        return None

    def receive(self, state):
        if state.step <= self.last_step:
            return
        self.last_received = time.monotonic()
        self.last_state = state
        values = (state.x, state.y, state.yaw, state.longitudinal_velocity)
        valid = state.localization_valid and state.chassis_valid and all(map(math.isfinite, values))
        if self.mode != 'keyboard' and self.expected_frame:
            valid = valid and state.header.frame_id == self.expected_frame
        # 同步跟踪要求从 0 连续采样。终端联调允许中途订阅，恢复后须重新按键。
        if not valid:
            self.status = ControlCommand.FAULT
            if isinstance(self.controller, KeyboardController):
                self.controller.poll()
                self.controller.clear()
        elif isinstance(self.controller, KeyboardController):
            if self.status == ControlCommand.FAULT:
                self.status = ControlCommand.TRACKING
        elif state.step != self.last_step + 1:
            self.status = ControlCommand.FAULT
        self.last_step = state.step
        result = self.compute(state) if self.status == ControlCommand.TRACKING else None
        self.publish_command(state, result)

    def publish_command(self, state, result=None):
        # 等待首包、故障或结束时直接给零，不沿用时延队列中的旧指令。
        out = ControlCommand(header=state.header, step=state.step, state_step=self.state_step,
                             command_step=-1, status=self.status)
        if result is not None and self.status == ControlCommand.TRACKING:
            out.command_step = self.commands.latest_step if self.commands else state.step
            out.target_velocity = float(max(-self.velocity_limit,
                                            min(self.velocity_limit, result.target_velocity)))
            out.target_steering_angle = float(max(-self.limit,
                                                  min(self.limit, result.target_steering_angle)))
        self.publisher.publish(out)
        if isinstance(self.controller, KeyboardController):
            self.controller.display(state, out.target_velocity, out.target_steering_angle,
                                    out.status == ControlCommand.FAULT)

    def poll_terminal(self):
        """终端联调即使断流也能退出。0.5 s 仅为本机联调超时。"""
        assert isinstance(self.controller, KeyboardController)
        self.controller.poll()
        if self.controller.quit or time.monotonic() - self.last_received > 0.5:
            self.controller.clear()
            if self.last_state is not None:
                self.status = (ControlCommand.FINISHED if self.controller.quit
                               else ControlCommand.FAULT)
                self.publish_command(self.last_state)
                self.last_state = None


def main(*, keyboard=False):
    rclpy.init()
    node = None
    try:
        node = ControlNode(keyboard_fd=sys.stdin.fileno() if keyboard else None)
        if isinstance(node.controller, KeyboardController):
            with terminal_input():
                print('等待 vehicle/state，速度和转角按目标/反馈显示。'
                      'W/S 前后  A/D 左右  空格归零  Q 退出', flush=True)
                while rclpy.ok() and not node.controller.quit:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if not node.controller.quit:
                        node.poll_terminal()
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def keyboard_main():
    """兼容旧的 ros2 run tracking_control keyboard_controller 命令。"""
    main(keyboard=True)
