"""本机键盘联调。两个节点通过 ROS 2 交换状态与指令，Gazebo 每次推进 10 ms。"""
from contextlib import nullcontext
from itertools import count
import math
import os
import time

import rclpy

from tracking_control.control_node import ControlNode
from tracking_control.keyboard_controller import terminal_input
from tracking_control.step_client import StepClient
from tracking_interfaces.msg import ControlCommand
from tracking_planning.path import ReferencePath, figure_eight
from vehicle_gazebo.live import Live
from vehicle_gazebo.plant import Gazebo


def drive(bridge, sim, view):
    v = actual = yaw_rate = distance = 0.0
    deadline = time.monotonic()
    stopping = 0
    for step in count():
        cmd = bridge.exchange(step, sim.x, sim.y, sim.z, sim.yaw, v, actual, yaw_rate)
        if cmd.status == ControlCommand.FAULT:
            raise RuntimeError('键盘仿真状态或指令无效，停止仿真')
        if cmd.status == ControlCommand.FINISHED:
            if abs(v) < 0.02 and abs(actual) < math.radians(0.2):
                print(f'仿真停车结束，反馈速度 {v:+.3f} m/s，转角 {math.degrees(actual):+.2f}°')
                return
            stopping += 1
            if stopping > 300:
                raise RuntimeError('仿真未在 3 秒内停车回正')
        if view:
            view.send([step * 0.01, sim.x, sim.y, sim.z, sim.yaw, v, 0., 0.,
                       cmd.target_steering_angle, actual, distance], sim)
        previous_yaw = sim.yaw
        _, _, _, v, actual = sim.advance(cmd.target_velocity, cmd.target_steering_angle)
        yaw_rate = math.remainder(sim.yaw - previous_yaw, 2 * math.pi) / 0.01
        distance += v * 0.01
        # 限制仿真推进速度，机器忙时不补跑积压的步数。
        now = time.monotonic()
        deadline = max(now, deadline + 0.01)
        time.sleep(deadline - now)


def main():
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='91')
    rclpy.init()
    bridge = StepClient()
    sim = view = controller = None
    try:
        path = ReferencePath(figure_eight())
        sim = Gazebo(path, bridge.declare_parameter('wheelbase', 0.66).value,
                     bridge.declare_parameter('track_width', 0.645).value,
                     bridge.declare_parameter('wheel_radius', 0.21).value,
                     bridge.declare_parameter('mass', 125.0).value)
        if bridge.declare_parameter('live', False).value:
            view = Live(path, 'Keyboard')
        source = nullcontext(view.proc.stdout.fileno()) if view else terminal_input()
        with source as fd:
            controller = ControlNode(keyboard_fd=fd, window=view is not None)
            # StepClient.wait_for 中的 spin_once 同时调度统一控制节点。
            rclpy.get_global_executor().add_node(controller)
            print('Gazebo 后轴真值 | 速度、转角按 目标/反馈 显示 | 本机 ROS 域 91')
            print('三维窗口操作，松开归零' if view else '终端操作，按键停止重复 0.35 s 后归零')
            print('W/S 前后  A/D 左右  或方向键  空格停车回正  Q 停车退出', flush=True)
            drive(bridge, sim, view)
    except KeyboardInterrupt:
        pass
    finally:
        if controller:
            controller.destroy_node()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if sim:
            sim.close()
        if view:
            view.close()
            if view.proc.wait() != 0:
                raise RuntimeError('三维窗口异常退出，请检查图形环境，或使用纯终端模式')
