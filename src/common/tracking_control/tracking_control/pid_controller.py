"""后轴横向误差 PID。控制节点传入状态，控制器返回目标速度和等效前轮转角。"""

import math

from tracking_planning.site import point_table

from .controller_base import ControllerResult, State


class PIDTracker:
    DEFAULT_SPEED = 2.0  # m/s
    ACCELERATION = 1.0  # m/s²
    DECELERATION = 1.5  # m/s²
    MAX_DECELERATION = 2.0  # m/s²，允许消除采样和执行器响应造成的减速滞后
    STEP_SECONDS = 0.01  # 同步仿真和等间隔回放的单步时间
    DERIVATIVE_TAU = 0.06  # s
    INTEGRAL_LIMIT = math.radians(5.0)  # 积分项最多贡献 5° 转角

    def __init__(
        self,
        path,
        wheelbase,
        steering_limit,
        *,
        kp=0.95,
        ki=0.06,
        kd=0.28,
        heading_gain=0.95,
        experiment_speed=None,
    ):
        self.speed = self.DEFAULT_SPEED if experiment_speed is None else experiment_speed
        if not all(math.isfinite(v) and v > 0 for v in (self.speed, wheelbase, steering_limit)):
            raise ValueError('PID 巡航速度、轴距和转角上限必须为有限正数')
        if not all(math.isfinite(v) and v >= 0 for v in (kp, ki, kd, heading_gain)):
            raise ValueError('PID 和航向增益必须是非负有限数')
        self.path = path
        self.wheelbase = wheelbase
        self.limit = steering_limit
        self.kp, self.ki, self.kd = kp, ki, kd
        self.heading_gain = heading_gain
        # 和导出点表共用采样几何，包括反向绕行时的曲率符号。
        self.curvature = point_table(path.xy)[:, 6].copy()
        self.previous_step = None
        self.previous_error = 0.0
        self.derivative = 0.0
        self.integral_angle = 0.0
        self.velocity = 0.0

    def steering(self, lateral, heading, dt):
        # 车在参考线左侧时 lateral 为正，纠偏应向右。首帧不做差分。
        error = -lateral
        if dt > 0:
            slope = (error - self.previous_error) / dt
            self.derivative += dt / (self.DERIVATIVE_TAU + dt) * (slope - self.derivative)
        self.previous_error = error

        feedforward = math.atan(self.wheelbase * self.curvature[self.path.i])
        angle = feedforward - self.heading_gain * heading + self.kp * error + self.kd * self.derivative
        # 转向已饱和时仅允许向解除饱和的方向积分。
        increment = self.ki * error * dt
        total = angle + self.integral_angle
        if abs(total) < self.limit or total * increment < 0:
            self.integral_angle = max(
                -self.INTEGRAL_LIMIT, min(self.INTEGRAL_LIMIT, self.integral_angle + increment)
            )
        return max(-self.limit, min(self.limit, angle + self.integral_angle))

    def ramp_speed(self, state, dt):
        # 用有序弧长判断终点。将后轴投影到切线上，减少厘米级采样引起的速度台阶。
        i = self.path.i
        dx, dy = self.path.xy[i] - [state.x, state.y]
        h = self.path.heading[i]
        remaining = self.path.s[-1] - self.path.s[i] + dx * math.cos(h) + dy * math.sin(h)
        # 最近点匹配在最后一段的中点切到 FINISHED，按这个位置规划减速。
        finish_offset = 0.5 * (self.path.s[-1] - self.path.s[-2])
        braking_speed = math.sqrt(2 * self.DECELERATION * max(0.0, remaining - finish_offset))
        target = min(self.speed, braking_speed)
        self.velocity = max(
            self.velocity - self.MAX_DECELERATION * dt,
            min(self.velocity + self.ACCELERATION * dt, target),
        )
        return self.velocity

    def command(self, state: State) -> ControllerResult:
        lateral, heading, done = self.path.match(state.x, state.y, state.yaw)
        if done:
            return ControllerResult(0.0, 0.0, lateral, heading, True)
        dt = (
            0.0 if self.previous_step is None else (state.step - self.previous_step) * self.STEP_SECONDS
        )
        self.previous_step = state.step
        angle = self.steering(lateral, heading, dt)
        return ControllerResult(self.ramp_speed(state, dt), angle, lateral, heading)
