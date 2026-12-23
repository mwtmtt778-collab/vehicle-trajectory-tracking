"""仅供同步仿真和文件回放使用，不用于车载实时驱动。"""
from time import monotonic

import rclpy
from rclpy.node import Node
from tracking_interfaces.msg import VehicleState, ControlCommand


class StepClient(Node):
    def __init__(self):
        super().__init__('vehicle_bridge_node')
        self.frame_id = 'odom'
        self.states = self.create_publisher(VehicleState, 'vehicle/state', 1)
        self.commands = self.create_subscription(ControlCommand, 'vehicle/command', self.receive, 1)
        self.reply = None

    def receive(self, command):
        self.reply = command

    def wait_for(self, ready):
        deadline = monotonic() + 10
        while not ready():
            if monotonic() > deadline:
                raise TimeoutError('没有收到对应的控制响应，请检查控制节点和 ROS 域')
            rclpy.spin_once(self, timeout_sec=0.05)

    def exchange(self, step, x, y, z, yaw, velocity, steering, yaw_rate=float('nan')):
        if step == 0:
            self.wait_for(lambda: self.states.get_subscription_count()
                          and self.count_publishers('vehicle/command'))
        state = VehicleState()
        state.step = step
        state.header.frame_id = self.frame_id
        state.header.stamp.sec, state.header.stamp.nanosec = divmod(step * 10_000_000, 10**9)
        state.x, state.y, state.z = float(x), float(y), float(z)
        state.yaw = float(yaw)
        state.longitudinal_velocity = float(velocity)
        state.lateral_velocity = float('nan')
        state.steering_angle = float(steering)
        state.yaw_rate = float(yaw_rate)
        state.localization_valid = state.chassis_valid = True
        self.reply = None
        self.states.publish(state)
        self.wait_for(lambda: self.reply is not None and self.reply.step == step)
        return self.reply
