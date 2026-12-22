import math


class PurePursuit:
    def __init__(self, path, wheelbase, lookahead):
        self.path = path
        self.wheelbase = wheelbase
        self.lookahead = lookahead

    def command(self, x, y, yaw, speed, sample_step):
        lateral, heading, done = self.path.match(x, y, yaw)
        dx, dy = self.path.target(self.lookahead) - [x, y]
        left = dy * math.cos(yaw) - dx * math.sin(yaw)
        angle = math.atan2(2 * self.wheelbase * left, dx**2 + dy**2)
        return angle, lateral, heading, done
