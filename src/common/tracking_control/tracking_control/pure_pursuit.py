import math

from .controller_base import ControllerResult, State, approach_speed


class PurePursuit:
    DEFAULT_SPEED = 2.0  # m/s

    def __init__(self, path, wheelbase, lookahead, experiment_speed=None):
        self.speed = self.DEFAULT_SPEED if experiment_speed is None else experiment_speed
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError('纯追踪速度必须为有限正数')
        self.path = path
        self.wheelbase = wheelbase
        self.lookahead = lookahead

    def command(self, state: State) -> ControllerResult:
        x, y, yaw = state.x, state.y, state.yaw
        lateral, heading, done = self.path.match(x, y, yaw)
        dx, dy = self.path.target(self.lookahead) - [x, y]
        left = dy * math.cos(yaw) - dx * math.sin(yaw)
        angle = math.atan2(2 * self.wheelbase * left, dx**2 + dy**2)
        return ControllerResult(approach_speed(self.path, self.speed), angle, lateral, heading, done)
