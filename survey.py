import json
import sys

import numpy as np
from scipy.optimize import least_squares

# TOWERS = [[f'trueposlog.t{ax}{i}' for ax in 'xyz'] for i in range(4)]

# def towersTrue(drone_client):
#     # latest [x, y, z] for each tower in list for truth reference and m2survey
#     return [[drone_client.data[n]['data'][-1] for n in tower] for tower in TOWERS]

# def M2Survey(drone_client):
#     c_A, c_B, c_C, c_D = towersTrue(drone_client)
#     return c_A, c_B, c_C, c_D


def M2Survey(drone_client):
    """Milestone 2 (m2t4.py): the anchor positions AS CONFIGURED in the LPS nodes, not measured.
    Needs trueposlog.tx0 ... tz3 in `variables`."""
    return [[drone_client.data[f'trueposlog.t{ax}{i}']['data'][-1] for ax in 'xyz'] for i in range(4)]


W, H = 3.0, 1.5             # m, A->B and A->D (paced out)
OFFSET = 1.8                # m, takeoff mark to edge AB
Z = 0.50                    # m, survey height
ANCHOR_Z = 0.50             # m, height of every tower's antenna
ANTENNA_ABOVE_ZRANGER = 0.03  # m, LPS antenna above the z-ranger
RANGE_BIAS = 0.0            # m, constant UWB offset from a tape check (reading - true)
MAX_MISFIT = 0.10           # m, warn above this

RANGES = [f'dlog.td{i}' for i in range(4)]
POSITION = ['ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z']
LOG_VARIABLES = POSITION + RANGES   # must all be in the flight's `variables`


def series(data, name):
    """(time, values) for one logged variable, trimmed to equal length (safe while still logging)."""
    t, y = data[name]['time'], data[name]['data']
    n = min(len(t), len(y))
    return np.array(t[:n], dtype=float), np.array(y[:n], dtype=float)


def SurveyFlight(drone_client, speed=0.3):
    """Two passes parallel to AD, from just in front of AB to past DC, then back over the mark."""
    bottom, top = OFFSET - 0.2, OFFSET + H + 0.3
    path = [drone_client.here(),
            [-0.3 * W, bottom, Z], [-0.3 * W, top, Z],
            [0.3 * W, top, Z], [0.3 * W, bottom, Z],
            [0.0, 0.0, Z]]
    drone_client.followPath(path, v=speed)


def load(source, t_start=None, t_end=None, max_samples=400):
    """Ranges (n, 4), drone x, y (n, 2) and antenna height (n,) at survey height,
    optionally only between t_start and t_end (drone clock, seconds)."""
    data = json.load(open(source))['drone'] if isinstance(source, str) else source
    t, _ = series(data, RANGES[0])
    d = np.column_stack([np.interp(t, *series(data, n)) for n in RANGES]) - RANGE_BIAS
    p = np.column_stack([np.interp(t, *series(data, n)) for n in POSITION])

    keep = (p[:, 2] > Z - 0.10) & np.all(d > 0, axis=1)   # at height, every tower heard from
    if t_start is not None:
        keep &= t >= t_start
    if t_end is not None:
        keep &= t <= t_end
    keep = np.flatnonzero(keep)
    if len(keep) < 20:
        raise Exception(f'survey: only {len(keep)} usable samples. Were {LOG_VARIABLES} logged?')
    keep = keep[np.linspace(0, len(keep) - 1, min(len(keep), max_samples)).astype(int)]
    return d[keep], p[keep, :2], p[keep, 2] + ANTENNA_ABOVE_ZRANGER


def Survey(source, t_start=None, t_end=None):
    """Returns corners [[x, y, z]] * 4 for A, B, C, D, ready for grid.Grid()."""
    d, xy, z = load(source, t_start, t_end)
    guesses = [(-W / 2, OFFSET), (W / 2, OFFSET), (W / 2, OFFSET + H), (-W / 2, OFFSET + H)]

    corners, misfits = [], []
    for j, guess in enumerate(guesses):
        def residuals(q):
            return np.sqrt(((xy - q) ** 2).sum(axis=1) + (z - ANCHOR_Z) ** 2) - d[:, j]
        q = least_squares(residuals, guess, loss='soft_l1', f_scale=0.10).x  # soft_l1: ignores spikes
        corners.append([round(float(q[0]), 3), round(float(q[1]), 3), ANCHOR_Z])
        misfits.append(1.4826 * np.median(np.abs(residuals(q))))       # typical range error, m

    for name, c, m in zip('ABCD', corners, misfits):
        flag = '   <-- TOO HIGH, re-fly' if m > MAX_MISFIT else ''
        print(f'survey: {name} = ({c[0]:+.3f}, {c[1]:+.3f})  misfit {m * 100:.1f} cm{flag}')
    return corners
    