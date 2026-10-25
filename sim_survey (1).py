"""
sim_survey.py: fake a survey flight file (same layout as the real one) to test survey.py.
Flies survey.Survey() with a recording client, then adds drift, noise and multipath spikes.

    python sim_survey.py && python survey.py sim_survey_.json
"""
import json
import math

import numpy as np

import fly
import survey as s

TRUTH = np.array([[0, 0], [3.08, 0], [3.15, 2.05], [0.06, 1.92]])
MARK = (1.55, -0.63)            # where the drone was really put down
YAW = math.radians(2.0)         # how far +x was off from A -> B
RATE = 100                      # Hz, like the real logger


class Recorder:
    """Stands in for drone_client: turns move commands into setpoints at RATE."""
    def __init__(self):
        self.pts = []

    def move(self, x, y, z, yaw, dt):
        self.pts += [(x, y, z)] * int(dt * RATE)

    def move_smooth(self, a, b, yaw, v):
        n = max(1, int(math.dist(a, b) / v * RATE))
        self.pts += [tuple(a[k] + (b[k] - a[k]) * i / n for k in range(3)) for i in range(n)]


if __name__ == "__main__":
    rng = np.random.default_rng(1)
    rec = Recorder()
    rec.move(0.0, 0.0, s.GROUND_Z, 0.0, 2.0)                             # sitting on the mark
    n_ground = len(rec.pts)
    fly.Takeoff(rec)
    s.SurveyFlight(rec)
    fly.Land(rec)
    plan = np.array(rec.pts)

    drift = np.cumsum(rng.normal(0, 0.0013, (len(plan), 2)), axis=0)       # flow-deck drift
    drift[:n_ground] = 0
    drift[n_ground:] -= drift[n_ground]                                   # starts once it lifts off
    own = plan[:, :2] + rng.normal(0, 0.005, (len(plan), 2))             # what the drone thinks
    body = plan[:, :2] - drift
    c, sn = math.cos(YAW), math.sin(YAW)
    true_xy = MARK + body @ np.array([[c, sn], [-sn, c]]) + rng.normal(0, 0.02, body.shape)
    true_z = plan[:, 2]

    d = np.sqrt(((true_xy[:, None] - TRUTH[None]) ** 2).sum(2) + (true_z[:, None] - s.ANCHOR_Z) ** 2)
    d += rng.normal(0, 0.06, d.shape) + (rng.random(d.shape) < 0.03) * 0.6

    t = (np.arange(len(plan)) * 1000 / RATE).tolist()                     # ms
    series = {s.RANGE_VARS[i]: d[:, i] for i in range(4)}
    series[s.ZRANGE_VAR] = (true_z - s.ZRANGER_TO_ANTENNA) * 1000
    series[s.POS_VARS[0]], series[s.POS_VARS[1]] = own[:, 0], own[:, 1]
    data = {"drone": {v: {"time": t, "data": x.tolist()} for v, x in series.items()}}
    json.dump(data, open("sim_survey_.json", "w"))

    print(f"Wrote sim_survey_.json ({len(plan) / RATE:.0f} s). Truth, relative to the takeoff mark:")
    for name, (x, y) in zip("ABCD", TRUTH - MARK):
        print(f"    c_{name} = [{x:.3f}, {y:.3f}]")