"""不要在仿真真值先到终点、控制器仍在跟踪时退出。"""
import csv
from types import SimpleNamespace
from unittest.mock import Mock

from tracking_interfaces.msg import ControlCommand
from vehicle_sim_bridge import sim_bridge


def test_delayed_finish_waits_for_zero_command(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    node = Mock()
    node.declare_parameter.side_effect = lambda name, default: SimpleNamespace(value=default)
    node.exchange.side_effect = [
        ControlCommand(status=ControlCommand.TRACKING, target_velocity=4.0),
        ControlCommand(status=ControlCommand.FINISHED),
    ]
    path = Mock()
    path.match.return_value = (0.0, 0.0, True)
    path.s, path.i = [94.39], 0
    sim = Mock(x=0., y=0., z=0., yaw=0.)
    sim.advance.side_effect = [(0., 0., 0., 4., 0.), (0., 0., 0., 0., 0.)]
    monkeypatch.setattr(sim_bridge, 'Gazebo', lambda *args: sim)
    monkeypatch.setattr(sim_bridge, 'ReferencePath', lambda *args: path)
    monkeypatch.setattr(sim_bridge, 'save_replay', Mock())
    sim_bridge.simulate(node)
    with next(tmp_path.rglob('*.csv')).open() as stream:
        rows = list(csv.DictReader(stream))
    assert int(rows[-1]['status']) == ControlCommand.FINISHED
    assert float(rows[-1]['v_ref']) == 0.
    assert sim.advance.call_args.args == (0., 0.)
    sim.close.assert_called_once()
