"""读取 10 ms 采样的后轴位姿记录。输出写入本地，完全不访问底盘。"""
import csv
from datetime import datetime
import math
from pathlib import Path

import rclpy

from tracking_control.step_client import StepClient
from tracking_interfaces.msg import ControlCommand


def replay(node):
    source = Path(node.declare_parameter('csv', '').value)
    if node.declare_parameter('site_coordinates', False).value:
        # 显式选择场地时，回放文件必须已经转换到所选场地坐标。
        node.frame_id = 'experiment_map'
    folder = Path.cwd() / 'results' / 'real'
    folder.mkdir(parents=True, exist_ok=True)
    output = folder / datetime.now().strftime('offline_%Y%m%d_%H%M%S_%f.csv')
    partial = output.with_suffix('.csv.partial')
    with source.open(encoding='utf-8-sig') as stream, partial.open('w', newline='') as result:
        reader = csv.DictReader(stream)
        required = {'t', 'x', 'y', 'yaw', 'v'}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f'CSV 需包含 {sorted(required)}')
        writer = csv.writer(result)
        writer.writerow(['t', 'v_ref', 'delta_ref', 'status', 'state_step', 'command_step'])
        start = None
        for step, row in enumerate(reader):
            t = float(row['t'])
            if start is None:
                start = t
            if not math.isfinite(t) or abs(t - start - step * 0.01) > 1e-5:
                raise ValueError('当前仅支持等间隔 10 ms 数据，请先对齐采样时间')
            cmd = node.exchange(step, row['x'], row['y'], row.get('z', 0.0), row['yaw'],
                                row['v'], row.get('delta_actual', 'nan'), row.get('yaw_rate', 'nan'))
            writer.writerow([t, cmd.target_velocity, cmd.target_steering_angle,
                             cmd.status, cmd.state_step, cmd.command_step])
            if cmd.status == ControlCommand.FAULT:
                raise ValueError(f'第 {step} 步控制器报告故障')
            if cmd.status == ControlCommand.FINISHED:
                break
        if start is None:
            raise ValueError('CSV 没有数据行')
    partial.replace(output)
    if cmd.status != ControlCommand.FINISHED:
        node.get_logger().warning('文件已回放完，控制器尚未判定一圈完成')
    node.get_logger().info(f'离线计算结果已保存到 {output}')


def main():
    rclpy.init()
    node = StepClient()
    try:
        replay(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
