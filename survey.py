"""
survey.py: survey flight, then solve for the anchor corners A, B, C, D.

Setup: drone on the tape mark OFFSET m out from edge AB, centered, +x pointing A -> B.
Anchors labeled counter-clockwise from above, anchor IDs 0-3 = A, B, C, D:
    D ---- C
    |      |        corners come out relative to the takeoff mark (0, 0), +x along A -> B
    A ---- B
        x  <- takeoff mark

Flight script:  drone_client.stop(2.0)      # 2 s sitting on the mark: ranges the takeoff spot
                fly.Takeoff(drone_client); survey.SurveyFlight(drone_client); fly.Land(drone_client)
                (add survey.LOG_VARIABLES to `variables`)
Afterwards:     c_A, c_B, c_C, c_D = survey.Survey('m1t6_.json')    -> feed into grid.Grid()
                or from the command line: python survey.py m1t6_.json
"""
import json
import sys

import numpy as np
from scipy.optimize import least_squares

W, H = 3.0, 2.0            # m, rough A->B and A->D (paced out)
OFFSET = 0.61              # m, takeoff mark distance out from AB (24 in)
Z = 0.50                   # m, survey height
ANCHOR_Z = 0.50            # m, all anchor antennas
RANGE_BIAS = 0.0           # m, constant UWB offset from a tape check (reading - true)
ZRANGER_TO_ANTENNA = 0.03  # m, LPS antenna height above the Z-ranger
GROUND_Z = 0.05            # m, LPS antenna height with the drone sitting on the floor (measure)

RANGE_VARS = [f"ranging.distance{i}" for i in range(4)]
ZRANGE_VAR = "range.zrange"                     # mm
POS_VARS = ["ae483log.p_x", "ae483log.p_y"]     # the estimate the drone flies on
LOG_VARIABLES = RANGE_VARS + [ZRANGE_VAR] + POS_VARS


def SurveyFlight(drone_client, speed=0.3):
    """Two passes parallel to AD, past both edges. Starts and ends over the takeoff mark.
    The takeoff mark itself is ranged before takeoff, while the drone sits on it."""
    bottom, top = OFFSET - 0.2, OFFSET + H + 0.3
    path = [(0, 0), (-0.3 * W, bottom), (-0.3 * W, top), (0.3 * W, top), (0.3 * W, bottom), (0, 0)]
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        drone_client.move_smooth([x0, y0, Z], [x1, y1, Z], 0.0, speed)


def load(source):
    """Flight data file name, or drone_client.data -> ranges (n, 4), antenna height (n,), drone's own x, y (n, 2).
    Row 0 is the drone sitting on the takeoff mark before takeoff, medianed into one sample.
    The rest: cruise height only, thinned to at most 300 samples so the solve takes a few seconds."""
    drone = json.load(open(source))["drone"] if isinstance(source, str) else source
    t = np.array(drone[RANGE_VARS[0]]["time"], float)
    get = lambda v: np.interp(t, drone[v]["time"], drone[v]["data"])
    d = np.column_stack([get(v) for v in RANGE_VARS]) - RANGE_BIAS
    z = get(ZRANGE_VAR) / 1000 + ZRANGER_TO_ANTENNA
    f = np.column_stack([get(v) for v in POS_VARS])
    cruise = z > Z - 0.15
    ground = (z < 0.15) & (np.arange(len(t)) < np.argmax(cruise))       # on the mark, before takeoff
    keep = np.flatnonzero(cruise)
    keep = keep[np.linspace(0, len(keep) - 1, min(len(keep), 300)).astype(int)]
    return (np.vstack([np.median(d[ground], 0), d[keep]]),
            np.r_[GROUND_Z, z[keep]],
            np.vstack([[0.0, 0.0], f[keep]]))


def Survey(source):
    """Least squares over the corners and every sample position at once.
    Unknowns: Bx, Cx, Cy, Dx, Dy (A fixed at origin, B on +x) + x, y of each sample.
    Ranges only fix the field's shape, so the solve needs A pinned like that; the answer is
    then shifted so the takeoff mark is (0, 0), the same frame the drone flies in.
    source: flight data file name, or drone_client.data.
    Returns c_A, c_B, c_C, c_D as [x, y, z] relative to the takeoff mark, ready for grid.Grid()."""
    d, z, f = load(source)

    def residuals(p):
        corners = np.array([[0, 0], [p[0], 0], [p[1], p[2]], [p[3], p[4]]])
        xy = p[5:].reshape(-1, 2)
        horiz2 = ((xy[:, None] - corners[None]) ** 2).sum(axis=2)          # (n, 4)
        return (np.sqrt(horiz2 + (z[:, None] - ANCHOR_Z) ** 2) - d).ravel()

    # starting guess: rough field, samples where the drone thinks it was, shifted to the corner frame
    p0 = np.r_[W, W, H, 0.0, H, (f + [W / 2, -OFFSET]).ravel()]
    p = least_squares(residuals, p0, loss="soft_l1", f_scale=0.10).x         # soft_l1: ignores spikes
    xy = p[5:].reshape(-1, 2)

    misfit = 1.4826 * np.median(np.abs(residuals(p)))                      # typical error, m
    print(f"survey misfit {misfit * 100:.1f} cm" + ("   <-- TOO HIGH, re-fly" if misfit > 0.10 else ""))

    mark = xy[0]                                                           # the on-the-mark sample
    c_A, c_B, c_C, c_D = [[round(float(x - mark[0]), 3), round(float(y - mark[1]), 3), ANCHOR_Z]
                          for x, y in [(0, 0), (p[0], 0), (p[1], p[2]), (p[3], p[4])]]
    return c_A, c_B, c_C, c_D


if __name__ == "__main__":
    for name, c in zip("ABCD", Survey(sys.argv[1])):
        print(f"    c_{name} = {c}")