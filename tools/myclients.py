"""Client code that you write."""

import time
import numpy as np
from ae483.clients import CrazyflieClient


POSITION = ['ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z']
CROP_SCANNING_PARAM = 'ae483par.crop_scanning'

class MyCrazyflieClient(CrazyflieClient):
    def __init__(self, *args, **kwargs):
        self.events = []
        self.setpoint = None
        self._t0 = None
        super().__init__(*args, **kwargs)

    def time_log(self, note=''):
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

            if t < start_time:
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

    def takeoff(self, z = 0.5, v = 0.2):
        x, y, _ = self.position()
        # Graceful takeoff
        self.move(x, y, 0.2, 0.0, 1.0)
        self.move_smooth([x, y, 0.2], [x, y, z], 0.0, v)
        self.move(x, y, z, 0.0, 0.5)

    def land(self, z = 0.5, v = 0.2):
        x, y, _ = self.position()
        # Graceful landing
        self.move(x, y, z, 0.0, 0.5)
        self.move_smooth([x, y, z], [x, y, 0.20], 0.0, v)
        self.move(x, y, 0.20, 0.0, 1.0)

    def Htakeoff(self, z = 0.5):
        # Graceful takeoff from home (kill if the position getting works)
        self.move(0.0, 0.0, 0.2, 0.0, 1.0)
        self.move_smooth([0., 0., 0.2], [0., 0., z], 0.0, 0.20)
        self.move(0.0, 0.0, z, 0.0, 0.5)

    def Hland(self, z = 0.5):
    # Graceful landing to home (kill if the position getting works)
        self.move(0.0, 0.0, z, 0.0, 0.5)
        self.move_smooth([0., 0., z], [0., 0., 0.20], 0.0, 0.20)
        self.move(0.0, 0.0, 0.20, 0.0, 1.0)

    def home(self, v = 0.3):
        p = self.position()
        # goes home from wherever and lands
        self.move_smooth(p, [0., 0., 0.50], 0.0, v)
        self.Hland(0.50)

    def followPath(self, path, yaw = 0.0, v = 0.3):
        for (x0, y0, z0), (x1, y1, z1) in zip(path, path[1:]):
            self.move_smooth([x0, y0, z0], [x1, y1, z1], yaw, v)
    
    def hover(self, dt, yaw=0.0):
        self.move(*self.here(), yaw, dt)

    def home(self, x=0.0, y=0.0, v=0.3):
        # fly home, wait to land
        p = self.here()
        self.move_smooth(p, [x, y, p[2]], 0.0, v)
        self.hover(1.0)

    def bob(self, dz=0.1, yaw=0.0, v=0.1):
        # bob up and down to show watering
        p = self.here()
        self.followPath([p, [p[0], p[1], p[2] + dz], p], yaw, v)

