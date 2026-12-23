"""Live telemetry stream to a standalone Qt/OpenGL renderer."""
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import subprocess
import time


INTERNAL = Path(get_package_prefix("vehicle_gazebo")) / "lib/vehicle_gazebo/internal"


class Live:
    def __init__(self,tracker,mode):
        self.proc = subprocess.Popen([str(INTERNAL / "view"),mode],
                                     stdin=subprocess.PIPE,text=True,
                                     stdout=subprocess.PIPE if mode == 'Keyboard' else None)
        self.proc.stdin.write(''.join(f'P {x} {y}\n' for x,y in tracker.xy[::10]))
        print('L',tracker.s[-1],file=self.proc.stdin,flush=True)
        self.start = time.monotonic()

    def send(self,row,sim):
        if self.proc.poll() is not None:
            return
        time.sleep(max(0.,self.start+row[0]-time.monotonic()))
        try:
            print('F',*row[:11],sim.left,sim.right,file=self.proc.stdin,flush=True)
        except BrokenPipeError:
            pass

    def close(self):
        try:
            self.proc.stdin.close()
        except BrokenPipeError:
            pass
