import json
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

from tools.myclients import POSITION, series


W, H = 1.2954, 1.2954           # m, A->D (across, y) and A->B (into the field, x), paced out
OFFSET = 0.61               # m, takeoff mark to edge AD (about 24 in)
Z = 0.50                    # m, survey height
ANCHOR_Z = 0.75681          # m, height of every tower's antenna above the floor
ANTENNA_INSET = 0.0405      # m, antenna sits this far inside its field corner, on the 45 deg diagonal
ANTENNA_ABOVE_ZRANGER = 0.015875  # m, LPS antenna above the z-ranger
RANGE_BIAS = -0.15            # m, constant UWB offset from a tape check (reading - true)
MAX_MISFIT = 0.20           # m, warn above this (abort in flight with strict)
MAX_SHIFT = 0.50            # m, solved corner this far from nominal means a bad survey
MAX_ANGLE_ERR = 15.0        # deg, a corner angle further than this from 90 is not rectangular enough
# s hovering over the mark before SURVEY START and after SURVEY END (origin for ranges only)
HOME_HOVER = (0.5, 1.5)

RANGES = [f'dlog.td{i}' for i in range(4)]
# must all be in the flight's variables
LOG_VARIABLES = POSITION + RANGES


def SurveyFlight(drone_client, speed=0.2, towers=None):
    # fly survey_path(towers) from where the drone is
    drone_client.followPath(survey_path(towers), v=speed)


def survey_path(towers=None):
    # two passes parallel to AB from just in front of AD to past BC, then back over the mark
    # built from nominal_corners(towers) so it follows the field when that changes
    A, B, C, D = np.asarray(nominal_corners(towers))[:, :2]
    near, far = (A[0] + D[0]) / 2 - 0.2, (B[0] + C[0]) / 2 + 0.4
    mid, half = (A[1] + D[1]) / 2, 0.3 * (A[1] - D[1])
    # left leg (A-B side) into the field, right leg (D-C side) back out, then over the mark
    return [[float(near), float(mid + half), Z], [float(far), float(mid + half), Z],
            [float(far), float(mid - half), Z], [float(near), float(mid - half), Z],
            [0.0, 0.0, Z]]


def load(source, t_start=None, t_end=None, max_samples=400):
    # ranges (n, 4), drone x, y (n, 2) and antenna height (n,) at survey height,
    # optionally only between t_start and t_end (drone clock, s)
    data = json.load(open(source))['drone'] if isinstance(source, str) else source
    t, _ = series(data, RANGES[0])
    d = np.column_stack([np.interp(t, *series(data, n)) for n in RANGES]) - RANGE_BIAS
    p = np.column_stack([np.interp(t, *series(data, n)) for n in POSITION])

    # at height, with every tower heard from
    keep = (p[:, 2] > Z - 0.10) & np.all(d > 0, axis=1)
    if t_start is not None:
        keep &= t >= t_start
    if t_end is not None:
        keep &= t <= t_end
    keep = np.flatnonzero(keep)
    if len(keep) < 20:
        raise Exception(f'survey: only {len(keep)} usable samples. Were {LOG_VARIABLES} logged?')
    keep = keep[np.linspace(0, len(keep) - 1, min(len(keep), max_samples)).astype(int)]
    return d[keep], p[keep, :2], p[keep, 2] + ANTENNA_ABOVE_ZRANGER


class SurveyFailed(Exception):
    pass


def nominal_corners(towers=None):
    # where A, B, C, D should be in the drone's frame: the base for the survey path, the solver's
    # start and its MAX_SHIFT check, and the field when there is no survey
    # towers is drone_client.tower_positions(), in the towers' own frame (set_truepos.yaml: A at
    # the origin, x along A -> D), offset here into the drone's frame: the takeoff mark OFFSET in
    # front of the middle of AD, +x along A -> B
    # without towers, from the paced out W, H and OFFSET
    if towers is None:
        return [[OFFSET, W / 2, ANCHOR_Z], [OFFSET + H, W / 2, ANCHOR_Z],
                [OFFSET + H, -W / 2, ANCHOR_Z], [OFFSET, -W / 2, ANCHOR_Z]]
    t = np.asarray(towers, dtype=float)
    A, B, C, D = t[:, :2]
    ex = (B - A) + (C - D)
    ex /= np.linalg.norm(ex)
    ey = np.array([-ex[1], ex[0]])
    mark = (A + D) / 2 - OFFSET * ex
    return [[round(float((p - mark) @ ex), 4), round(float((p - mark) @ ey), 4), float(z)]
            for p, z in zip(t[:, :2], t[:, 2])]


def corner_angles(corners):
    # interior angle at A, B, C, D in degrees (90 for a rectangle)
    c = np.asarray(corners, dtype=float)[:, :2]
    angles = []
    for i in range(4):
        a, b = c[i - 1] - c[i], c[(i + 1) % 4] - c[i]
        cos = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
        angles.append(float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0)))))
    return angles


def antennas_to_corners(antennas, inset=ANTENNA_INSET):
    # field corners from the solved antennas: each antenna sits inset m inside its corner on the
    # 45 deg diagonal, so move it out by inset / sqrt(2) along both of the corner's edges
    a = np.asarray(antennas, dtype=float)[:, :2]
    corners = []
    for i in range(4):
        e1 = a[i - 1] - a[i]
        e2 = a[(i + 1) % 4] - a[i]
        # along both edges, into the field
        inward = e1 / np.linalg.norm(e1) + e2 / np.linalg.norm(e2)
        c = a[i] - inset / np.sqrt(2) * inward
        corners.append([round(float(c[0]), 3), round(float(c[1]), 3), ANCHOR_Z])
    return corners


def Survey(source, t_start=None, t_end=None, strict=False, towers=None):
    # field corners [[x, y, z]] * 4 for A, B, C, D from ranges and the drone's position estimate
    # the ranges locate the antennas, and the corners are those moved out by ANTENNA_INSET
    # strict=True raises SurveyFailed instead of returning a bad field: a misfit above
    # MAX_MISFIT (noisy ranges), a corner more than MAX_SHIFT from nominal (usually tower IDs
    # in the wrong corners), or an angle more than MAX_ANGLE_ERR from 90 (NOT RECTANGULAR ENOUGH)
    d, xy, z = load(source, t_start, t_end)
    guesses = [c[:2] for c in nominal_corners(towers)]

    antennas, misfits = [], []
    for j, guess in enumerate(guesses):
        def residuals(q):
            return np.sqrt(((xy - q) ** 2).sum(axis=1) + (z - ANCHOR_Z) ** 2) - d[:, j]
        # soft_l1 ignores spikes
        q = least_squares(residuals, guess, loss='soft_l1', f_scale=0.10).x
        antennas.append([float(q[0]), float(q[1]), ANCHOR_Z])
        # typical range error, m
        misfits.append(1.4826 * np.median(np.abs(residuals(q))))
    return report(antennas, misfits, strict, towers)


def load_ranges(source, t_start, t_end, max_samples=400):
    # times (n,) and raw ranges (n, 4) from HOME_HOVER[0] s before t_start to HOME_HOVER[1] s
    # after t_end, with no RANGE_BIAS and no position estimate since SurveyRanges solves for both
    data = json.load(open(source))['drone'] if isinstance(source, str) else source
    t, _ = series(data, RANGES[0])
    d = np.column_stack([np.interp(t, *series(data, n)) for n in RANGES])
    keep = (t >= t_start - HOME_HOVER[0]) & (t <= t_end + HOME_HOVER[1]) & np.all(d > 0, axis=1)
    keep = np.flatnonzero(keep)
    if len(keep) < 50:
        raise Exception(f'survey: only {len(keep)} usable samples. Were {RANGES} logged?')
    keep = keep[np.linspace(0, len(keep) - 1, min(len(keep), max_samples)).astype(int)]
    return t[keep], d[keep]


def SurveyRanges(source, t_start, t_end, strict=False, towers=None):
    # same output as Survey() from the ranges alone, without p_x, p_y, p_z
    # every sample's (x, y), the four towers and one range bias per tower are solved together,
    # then put in the takeoff frame: origin at the hover over the mark before and after the
    # survey, +x along A -> B (so the drone must be placed facing A -> B)
    t, d = load_ranges(source, t_start, t_end)
    n = len(t)
    is_home = (t < t_start) | (t > t_end)
    dz2 = (ANCHOR_Z - (Z + ANTENNA_ABOVE_ZRANGER)) ** 2
    T0 = np.array([c[:2] for c in nominal_corners(towers)])

    # starting guess for every sample: linear trilateration from the nominal towers
    # horizontal range squared
    rh2 = np.clip((d - RANGE_BIAS) ** 2 - dz2, 0, None)
    rhs = (rh2[:, :1] - rh2[:, 1:]) + (T0[1:] ** 2).sum(1) - (T0[0] ** 2).sum()
    P0 = np.linalg.lstsq(2 * (T0[1:] - T0[0]), rhs.T, rcond=None)[0].T

    # unknowns: Bx, Cx, Cy, Dx, Dy, 4 biases, then x, y per sample. A is pinned and B shares
    # A's y, which only fixes where the answer sits (the frame is set from the home hover below)
    def unpack(v):
        T = np.array([T0[0], [v[0], T0[0, 1]], [v[1], v[2]], [v[3], v[4]]])
        return T, v[5:9], v[9:].reshape(n, 2)

    def residuals(v):
        T, b, P = unpack(v)
        return (np.sqrt(((P[:, None, :] - T[None]) ** 2).sum(-1) + dz2) + b - d).ravel()

    # which unknowns each residual sees
    S = lil_matrix((4 * n, 9 + 2 * n), dtype=int)
    tower_cols = {1: [0], 2: [1, 2], 3: [3, 4]}
    for i in range(n):
        for j in range(4):
            r = 4 * i + j
            S[r, 5 + j] = S[r, 9 + 2 * i] = S[r, 10 + 2 * i] = 1
            for c in tower_cols.get(j, []):
                S[r, c] = 1
    v0 = np.concatenate([[T0[1, 0], T0[2, 0], T0[2, 1], T0[3, 0], T0[3, 1]], [RANGE_BIAS] * 4, P0.ravel()])
    sol = least_squares(residuals, v0, jac_sparsity=S, loss='soft_l1', f_scale=0.10)
    T, bias, P = unpack(sol.x)
    misfits = 1.4826 * np.median(np.abs(residuals(sol.x).reshape(n, 4)), axis=0)

    # takeoff frame: origin at the home hover, +x along A -> B (averaged with D -> C), +y to the left
    ex = (T[1] - T[0]) + (T[2] - T[3])
    ex /= np.linalg.norm(ex)
    local = (T - P[is_home].mean(axis=0)) @ np.column_stack([ex, [-ex[1], ex[0]]])
    if local[0, 1] < local[3, 1]:
        raise SurveyFailed('SURVEY REJECTED: solution is mirrored, check which tower ID is in which corner')
    print('survey (ranges only): range bias A, B, C, D = ' + ', '.join(f'{b * 100:+.1f}' for b in bias) + ' cm')
    antennas = [[float(x), float(y), ANCHOR_Z] for x, y in local]
    return report(antennas, misfits, strict, towers)


def report(antennas, misfits, strict, towers=None):
    # field corners from the solved antennas, printed and checked against nominal_corners(towers)
    # (see Survey)
    corners = antennas_to_corners(antennas)
    guesses = [c[:2] for c in nominal_corners(towers)]
    problems = []
    for name, c, m, guess in zip('ABCD', corners, misfits, guesses):
        shift = float(np.hypot(c[0] - guess[0], c[1] - guess[1]))
        flag = ''
        if m > MAX_MISFIT:
            flag += '   <-- MISFIT TOO HIGH'
            problems.append(f'{name} misfit {m * 100:.1f} cm')
        if shift > MAX_SHIFT:
            flag += f'   <-- {shift:.2f} m FROM NOMINAL'
            problems.append(f'{name} is {shift:.2f} m from nominal')
        print(f'survey: {name} = ({c[0]:+.3f}, {c[1]:+.3f})  misfit {m * 100:.1f} cm{flag}')

    angles = corner_angles(corners)
    print('survey: corner angles ' + ', '.join(f'{n} {a:.0f}' for n, a in zip('ABCD', angles)))
    bent = [f'{n} is {a:.0f} deg' for n, a in zip('ABCD', angles) if abs(a - 90) > MAX_ANGLE_ERR]
    # checked first since these name the cause (noisy ranges, towers in the wrong corners)
    if strict and problems:
        raise SurveyFailed('SURVEY REJECTED: ' + ', '.join(problems))
    if strict and bent:
        raise SurveyFailed('NOT RECTANGULAR ENOUGH: ' + ', '.join(bent))
    return corners