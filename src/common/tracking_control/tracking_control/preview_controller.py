"""Xu & Peng (2020), Eqs. (9)-(11), (27), (31), (33), (35). SI units."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from .controller_base import ControllerResult, State, approach_speed


@dataclass(frozen=True)
class Vehicle:
    m: float
    iz: float
    lf: float
    lr: float
    cf: float
    cr: float
    dt: float

MKZ = Vehicle(1800,3270,1.2,1.65,70000,60000,.04)
# Approximate yaw inertia from SDF boxes, cylinders and parallel-axis terms.
FR = Vehicle(125., 23.0, .33, .33, 12000, 12000, .01)
# Ratios Qii/R. Neither vehicle has published tuning for this implementation.
FR_Q = (2., .01, .5, .01)
MKZ_Q = (.032,.0001,.01,.0001)


class Preview:
    def __init__(self, car, v, weights, seconds=2., R=1.):
        if v <= 0 or seconds < 0 or R <= 0:
            raise ValueError('positive design speed and R, nonnegative preview required')
        m,iz,a,b,f,r = car.m,car.iz,car.lf,car.lr,car.cf,car.cr
        s1,s2,s3 = 2*(f+r), -2*(a*f-b*r), -2*(a*a*f+b*b*r)
        cont = np.zeros((6,6))
        cont[:4] = [[0,1,0,0,0,0],
                    [0,-s1/(m*v),s1/m,s2/(m*v),2*f/m,s2/m-v*v],
                    [0,0,0,1,0,0],
                    [0,s2/(iz*v),-s2/iz,s3/(iz*v),2*a*f/iz,s3/iz]]
        zoh = expm(car.dt*cont)
        A,B,D = zoh[:4,:4],zoh[:4,4],zoh[:4,5]
        P = solve_discrete_are(A,B[:,None],np.diag(weights),[[R]])
        g = B/(R+B@P@B)
        self.kc = g@P@A
        self.closed = A-np.outer(B,self.kc)
        self.kd = np.empty(round(seconds/car.dt)+1)
        p = P@D
        for i in range(len(self.kd)):
            self.kd[i] = g@p
            p = self.closed.T@p
        self.A,self.B,self.D = A,B,D

    def parts(self, state, curvature):
        return -self.kc@state, -self.kd@curvature


class PreviewTracker:
    """质心用于四维反馈，后轴中心用于整圈误差统计。"""

    DEFAULT_SPEED = 2.0  # m/s，同一速度用于增益设计、预瞄距离和纵向指令

    def __init__(self, path, vehicle, weights, experiment_speed=None):
        self.speed = self.DEFAULT_SPEED if experiment_speed is None else experiment_speed
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError('预瞄速度必须为有限正数')
        self.path = path
        self.vehicle = vehicle
        self.controller = Preview(vehicle, self.speed, weights)
        self.previous = None
        self.ds = np.arange(len(self.controller.kd)) * vehicle.dt * self.speed
        self.mid = 0.5 * (path.s[1:] + path.s[:-1])
        self.curvature = np.gradient(path.heading, self.mid)

    def command(self, state: State) -> ControllerResult:
        x, y, yaw = state.x, state.y, state.yaw
        speed, sample_step = state.longitudinal_velocity, state.step
        lateral, heading, done = self.path.match(x, y, yaw)
        cg = np.array([x, y]) + self.vehicle.lr * np.array([math.cos(yaw), math.sin(yaw)])
        # 在后轴匹配点附近投影质心，处理闭合路径首尾相连的情况。
        i = self.path.i
        ids = np.arange(i - 12, i + 70) % (len(self.path.xy) - 1)
        starts = self.path.xy[ids]
        segments = self.path.xy[ids + 1] - starts
        u = ((cg - starts) * segments).sum(axis=1) / (segments**2).sum(axis=1)
        u = np.clip(u, 0.0, 1.0)
        offsets = cg - starts - u[:, None] * segments
        j = np.argmin((offsets**2).sum(axis=1))
        arc = self.path.s
        idx = ids[j]
        s = arc[idx] + u[j] * (arc[idx + 1] - arc[idx])
        # 闭合圆的航向首尾相差 2π，直接周期插值会在接缝处反向。
        h = np.interp(s, self.mid, self.path.heading)
        normal = np.array([-math.sin(h), math.cos(h)])
        ey = normal @ offsets[j]
        phi = math.remainder(yaw - h, 2 * math.pi)
        curvature = np.interp(s + self.ds, self.mid, self.curvature, period=arc[-1])

        # 状态包被延迟或跳过时，差分分母用两个采样时刻的间隔。
        if self.previous is None:
            edot = phidot = 0.0
        else:
            step, last_cg, last_yaw = self.previous
            dt = (sample_step - step) * self.vehicle.dt
            edot = normal @ (cg - last_cg) / dt
            phidot = math.remainder(yaw - last_yaw, 2 * math.pi) / dt - speed * curvature[0]
        self.previous = sample_step, cg, yaw
        self.state = np.array([ey, edot, phi, phidot])
        feedback, feedforward = self.controller.parts(self.state, curvature)
        return ControllerResult(approach_speed(self.path, self.speed),
                                float(feedback + feedforward), lateral, heading, done)
