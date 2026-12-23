"""Gazebo Fortress 同步步进。物理步长 1 ms，每 10 步交换一次数据。"""
import math
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_prefix
from vehicle_description.world import write_world


class Gazebo:
    def __init__(self, path, wheelbase, track_width, wheel_radius, mass):
        self.base = wheelbase
        self.track = track_width
        self.radius = wheel_radius
        self.work = TemporaryDirectory(prefix="tracking-")
        folder = Path(self.work.name)
        write_world(folder / "eight.sdf", path.xy, wheelbase, track_width, wheel_radius, mass,
                    start_yaw=getattr(path, 'start_yaw', None))
        root = Path(get_package_prefix("vehicle_gazebo")) / "lib/vehicle_gazebo/internal"
        plugins = os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH")
        env = dict(os.environ, IGN_IP="127.0.0.1", IGN_PARTITION=f"tracking_{os.getpid()}",
                   IGN_GAZEBO_SYSTEM_PLUGIN_PATH=str(root) + (":" + plugins if plugins else ""))
        self.proc = subprocess.Popen([str(root / "server")], cwd=folder, env=env,
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.speed = 0.
        self.state()
        for _ in range(20):
            self.advance(0., 0.)

    def state(self):
        for line in self.proc.stdout:
            if line.startswith('STATE '):
                self.x,self.y,self.z,self.yaw,self.left,self.right = map(float,line.split()[1:])
                return
        raise RuntimeError(f'Gazebo stopped before reporting state (exit {self.proc.wait()})')

    def advance(self, vd, delta):
        L, TRACK, R, DT = self.base, self.track, self.radius, 0.01
        self.speed += max(-.025,min(.025,vd-self.speed))
        a = TRACK*math.tan(delta)/(2*L)
        ratios = [1-a,1+a]
        rates = [self.speed*r/R for r in ratios]
        targets = [math.atan(math.tan(delta)/r) for r in ratios]
        print(*rates,*targets,file=self.proc.stdin,flush=True)
        x,y = self.x,self.y
        self.state()
        v = ((self.x-x)*math.cos(self.yaw)+(self.y-y)*math.sin(self.yaw))/DT
        l,r = math.tan(self.left),math.tan(self.right)
        actual = math.atan(.5*(l/(1+TRACK*l/(2*L))+r/(1-TRACK*r/(2*L))))
        return self.x,self.y,self.yaw,v,actual

    def close(self):
        self.proc.stdin.close()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        finally:
            self.work.cleanup()
