"""Client code that you write."""

import bisect
import time

import numpy as np
from ae483.clients import CrazyflieClient


POSITION = ['ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z']
CROP_SCANNING_PARAM = 'ae483par.crop_scanning'

def series(data, name, since=None):
    # (time, values) of one logged variable, trimmed to equal length so it can be used
    t, y = data[name]['time'], data[name]['data']
    n = min(len(t), len(y))
    i = 0 if since is None else max(0, bisect.bisect_left(t, since, 0, n) - 1)
    return np.array(t[i:n], dtype=float), np.array(y[i:n], dtype=float)

class MyCrazyflieClient(CrazyflieClient):
    def __init__(self, *args, **kwargs):
        self.events = []
        self.setpoint = None
        self._t0 = None
        super().__init__(*args, **kwargs)

    def tower_positions(self, timeout=5.0):
        # return a 4x3 array of tower positions, waiting until all four have reported
        start = time.time()
        while True:
            towers = np.array([[float(self.cf.param.get_value(f'truepos.t{a}{i}'))
                                for a in 'xyz'] for i in range(4)])
            missing = [i for i in range(4) if not np.all(np.isfinite(towers[i]))]
            if not missing:
                return towers
            if time.time() - start > timeout:
                raise Exception(f'No distance measurement from towers {missing}')
            time.sleep(0.2)

    def time_log(self, note=''):
        # log to note important events for later analysis
        t = time.time()
        if self._t0 is None:
            self._t0 = t
        log = self.data.get(POSITION[0], {})
        have_data = bool(log.get('data'))
        event = {
            'note': note,
            't_drone': log['time'][-1] if have_data else None,
            't_elapsed': t - self._t0,
            'p': self.position().tolist() if have_data else None,
        }
        self.events.append(event)
        print(f'[{event["t_elapsed"]:7.2f} s] {note}')
        return event

    def latest(self, name):
        # most recent (t, name) of a variable
        log = self.data.get(name)
        if not log or not log['data']:
            return None, np.nan
        return log['time'][-1], log['data'][-1]

    def activate_scan(self, on=True):
        # enable or disable the crop scanning mode in the c
        self.cf.param.set_value(CROP_SCANNING_PARAM, 1 if on else 0)

    def position(self):
        # x, y, z state estimate for current moment
        return np.array([self.data[n]['data'][-1] for n in POSITION])
    
    def here(self):
        # last commanded point, or the estimate if nothing commanded yet
        return list(self.setpoint) if self.setpoint is not None else self.position().tolist()


    ### drone movement

    def move_smooth(self, p_inW_1, p_inW_2, yaw, v):
        print(f'Move smoothly from {p_inW_1} to {p_inW_2} at {v} meters / second')

        p_inW_1 = np.array(p_inW_1)
        p_inW_2 = np.array(p_inW_2)

        d = np.linalg.norm(p_inW_2-p_inW_1)
        dt = d/v 

        start_time = time.time()
        while True:
            t = time.time()

            if dt <= 0:
                s = 1
            elif t < start_time:
                s = 0
            elif start_time <= t and t <= start_time + dt:
                s = (t - start_time) / dt
            else:
                s = 1 

            p_inW_des = (1-s)*p_inW_1+(s*p_inW_2)

            self.cf.commander.send_position_setpoint(
                p_inW_des[0], p_inW_des[1], p_inW_des[2], yaw
            )
            if s >= 1:
                self.setpoint = p_inW_2.tolist()
                return
            else:
                time.sleep(0.1)

    def move(self, x, y, z, yaw, dt):
        # use old move but now recording setpoint
        super().move(x, y, z, yaw, dt)
        self.setpoint = [x, y, z]

    def takeoff(self, z = 0.5, v = 0.2, scan = False):
        # straight up from the last commanded point
        x, y, _ = self.here()
        # Graceful takeoff
        self.move(x, y, 0.2, 0.0, 1.0)
        self.move_smooth([x, y, 0.2], [x, y, z], 0.0, v)
        self.move(x, y, z, 0.0, 0.5)
        # crop scanning on once at height
        if scan:
            self.activate_scan(True)

    def land(self, z = 0.5, v = 0.2):
        # straight down from the last commanded point
        x, y, _ = self.here()
        # Graceful landing
        self.move(x, y, z, 0.0, 0.5)
        self.move_smooth([x, y, z], [x, y, 0.20], 0.0, v)
        self.move(x, y, 0.20, 0.0, 1.0)

    def land_at_home(self, x=0.0, y=0.0, stop_s=2.0):
        # fly home, crop scanning off (home is bare floor), land, then stop_s on the floor
        self.home(x, y)
        self.activate_scan(False)
        self.land(z=self.here()[2])
        self.stop(stop_s)

    def followPath(self, path, yaw = 0.0, v = 0.2):
        # fly through the waypoints from the last commanded point
        p = self.here()
        for q in path:
            q = [float(q[0]), float(q[1]), float(q[2]) if len(q) > 2 else p[2]]
            self.move_smooth(p, q, yaw, v)
            p = q
    
    def hover(self, dt, yaw=0.0):
        self.move(*self.here(), yaw, dt)

    def home(self, x=0.0, y=0.0, v=0.2):
        # fly home, wait to land
        p = self.here()
        self.move_smooth(p, [x, y, p[2]], 0.0, v)
        self.hover(1.0)

    def bob(self, dz=0.1, yaw=0.0, v=0.1):
        # bob up and down to show watering
        p = self.here()
        self.followPath([[p[0], p[1], p[2] + dz], p], yaw, v)