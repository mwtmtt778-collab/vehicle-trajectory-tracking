"""Gazebo 真值与公共控制接口的适配器。"""
import csv
from datetime import datetime
import math
from pathlib import Path

import rclpy
from tracking_control.step_client import StepClient
from tracking_interfaces.msg import ControlCommand
from tracking_planning.path import ReferencePath, figure_eight
from vehicle_gazebo.live import Live
from vehicle_gazebo.plant import Gazebo
from vehicle_gazebo.replay import save_replay


def simulate(node):
    def param(name, default):
        return node.declare_parameter(name, default).value

    filename = param('trajectory_file', '')
    steps = 6600
    if filename:
        from tracking_planning.site import load_site_path
        path = load_site_path(filename)
        node.frame_id = path.frame_id
        steps = max(steps, math.ceil(path.s[-1]*100) + 1000)
    else:
        path = ReferencePath(figure_eight(param('path_scale', 18.0)))
    controller = param('controller', 'pure_pursuit')
    folder = Path.cwd() / 'results' / 'simulation'
    folder.mkdir(parents=True, exist_ok=True)
    state_delay = param('state_delay_steps', 0)
    input_delay = param('input_delay_steps', 0)
    seed = param('seed', 42)
    name = (f'delay{state_delay}-{input_delay}_seed{seed}_'
            + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    if filename:
        name = f'{Path(filename).stem}_{name}'
    partial = folder / f'{controller}_{name}.csv.partial'
    sim = Gazebo(path, param('wheelbase', 0.66), param('track_width', 0.645),
                 param('wheel_radius', 0.21), param('mass', 125.0))
    view = None
    rows = []
    try:
        if param('live', False):
            view = Live(path, controller)
        v = actual = yaw_rate = 0.0
        with partial.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow('t,x,y,z,yaw,v,e_y,e_yaw,delta_ref,delta_actual,s,v_ref,state_step,command_step,status'.split(','))
            for step in range(steps):
                cmd = node.exchange(step, sim.x, sim.y, sim.z, sim.yaw, v, actual, yaw_rate)
                # 评估只使用当前真值，不能用延时后的控制器误差代替。
                lateral, heading, _ = path.match(sim.x, sim.y, sim.yaw)
                row = [step * 0.01, sim.x, sim.y, sim.z, sim.yaw, v, lateral, heading,
                       cmd.target_steering_angle, actual, path.s[path.i], cmd.target_velocity,
                       cmd.state_step, cmd.command_step, cmd.status]
                writer.writerow(row)
                rows.append(row)
                if view:
                    view.send(row, sim)
                if cmd.status == ControlCommand.FAULT:
                    raise RuntimeError(f'控制器故障，部分数据已写入 {partial}')
                # 真值只用于统计，不能绕过延迟状态提前终止控制器。
                if cmd.status == ControlCommand.FINISHED:
                    if cmd.target_velocity != 0.0 or cmd.target_steering_angle != 0.0:
                        raise RuntimeError('终点指令未归零')
                    # 单独验证执行器制动，不把停车段计入圈内 CSV 和横向误差。
                    stop_x, stop_y = sim.x, sim.y
                    for _ in range(300):
                        _, _, _, v, _ = sim.advance(0.0, 0.0)
                        if abs(v) < 0.02:
                            break
                    else:
                        raise RuntimeError('仿真发出零速指令 3 s 后仍未停车')
                    distance = math.hypot(sim.x - stop_x, sim.y - stop_y)
                    node.get_logger().info(f'仿真停车位移 {distance:.3f} m，末速 {v:.4f} m/s')
                    if filename:
                        offset = math.dist((sim.x, sim.y), path.xy[0])
                        node.get_logger().info(f'停车后后轴距起点 {offset:.4f} m')
                    break
                previous_yaw = sim.yaw
                _, _, _, v, actual = sim.advance(cmd.target_velocity, cmd.target_steering_angle)
                yaw_rate = math.remainder(sim.yaw - previous_yaw, 2 * math.pi) / 0.01
            else:
                raise RuntimeError(f'仿真未完成一圈，部分数据已写入 {partial}')
    finally:
        sim.close()
        if view:
            view.close()
    # 从实际收到的命令命名，不在仿真端另设目标速度。
    peak = max(abs(row[11]) for row in rows)
    output = folder / f'{controller}_{peak:g}_{name}.csv'
    partial.replace(output)
    save_replay(output.with_suffix('.html'), rows, path.xy)
    node.get_logger().info(f'后轴横向误差峰值 {max(abs(r[6]) for r in rows):.4f} m，输出 {output}')
    if view:
        view.proc.wait()


def main():
    rclpy.init()
    node = StepClient()
    try:
        simulate(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
