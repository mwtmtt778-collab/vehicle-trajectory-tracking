import pytest
from tracking_delay.channel import DelayChannel


def test_late_packets_never_replace_newer_values():
    channel = DelayChannel(3)
    delays = iter([3, 1, 0, 2, 0])
    channel.random.randint = lambda *_: next(delays)
    # t=2 同时到达 1、2，t=3 到达过期的 0，均应使用 2。
    assert [channel.exchange(i, i) for i in range(5)] == [None, None, 2, 2, 4]


@pytest.mark.parametrize('maximum', [0, 2, 20])
def test_seed_and_age_bound(maximum):
    a, b = DelayChannel(maximum, 17), DelayChannel(maximum, 17)
    for step in range(500):
        assert a.exchange(step, step) == b.exchange(step, step)
        if step >= maximum:
            assert 0 <= step - a.latest_step <= maximum
