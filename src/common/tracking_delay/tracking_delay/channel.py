"""按采样步模拟有界通信时延，状态与指令各用一个实例。"""
from heapq import heappop, heappush
from random import Random


class DelayChannel:
    def __init__(self, max_steps=0, seed=0):
        if not 0 <= max_steps <= 20:
            raise ValueError('时延范围应为 0 到 20 步')
        self.max_steps = max_steps
        self.random = Random(seed)
        self.pending = []
        self.latest_step = -1
        self.latest = None

    def exchange(self, step, value):
        """每步调用一次。丢弃迟到的旧包，无新包时保持历史最新值。"""
        arrival = step + self.random.randint(0, self.max_steps)
        heappush(self.pending, (arrival, step, value))
        while self.pending and self.pending[0][0] <= step:
            _, generated, data = heappop(self.pending)
            if generated > self.latest_step:
                self.latest_step, self.latest = generated, data
        return self.latest
