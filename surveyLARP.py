"""
survey.py: survey flight log -> anchor positions A, B, C, D (+ takeoff frame) -> field.json

    python survey.py hardware_data.json

Field labels counter-clockwise from above, anchor frame A = (0, 0), B on +x:
     D ---- C
     |      |
     A ---- B
"""
import json
import sys

import numpy as np
from scipy.optimize import least_squares

# ---------------------------------------------------------------- settings
ANCHOR_Z = {"A": 0.50, "B": 0.50, "C": 0.50, "D": 0.50}   # m, antenna heights
ROUGH_LENGTH, ROUGH_WIDTH = 3.0, 2.0   # m, paced-out A->B and A->D (initial guess only)
INSET = 0.40               # m, takeoff spot is this far in from edges AB and AD
SURVEY_HEIGHT = 0.50       # m
RANGE_BIAS = 0.0           # m, constant UWB offset from a tape check (reading - true)
ZRANGER_TO_ANTENNA = 0.03  # m, LPS antenna height above the Z-ranger

RANGE_VARS = {k: f"ranging.distance{i}" for i, k in enumerate("ABCD")}   # anchor IDs 0-3
ZRANGE_VAR = "range.zrange"                                             # mm
POS_VARS = ("stateEstimate.x", "stateEstimate.y")   # the estimate flight.py flies on
LOG_VARIABLES = [*RANGE_VARS.values(), ZRANGE_VAR, *POS_VARS]


def load(path):
    """Log json {var: {"time": [...], "data": [...]}} -> arrays on anchor A's timestamps,
    keeping only cruise-height samples (drops takeoff and landing)."""
    raw = json.load(open(path))
    t = np.array(raw[RANGE_VARS["A"]]["time"], float)
    get = lambda v: np.interp(t, raw[v]["time"], raw[v]["data"])
    d = np.column_stack([get(RANGE_VARS[k]) for k in "ABCD"]) - RANGE_BIAS   # (n, 4) ranges
    z = get(ZRANGE_VAR) / 1000 + ZRANGER_TO_ANTENNA                          # (n,) antenna height
    f = np.column_stack([get(v) for v in POS_VARS])                          # (n, 2) drone's own x, y
    keep = np.flatnonzero(z > SURVEY_HEIGHT - 0.15)
    keep = keep[np.linspace(0, len(keep) - 1, min(len(keep), 300)).astype(int)]   # cap at 300: solve stays a few s
    return d[keep], z[keep], f[keep]


def solve(d, z, f):
    """Least squares over anchor positions and every sample position at once.
    Unknowns: Bx, Cx, Cy, Dx, Dy (A fixed at origin, B on +x) + x, y per sample."""
    az = np.array([ANCHOR_Z[k] for k in "ABCD"])

    def residuals(p):
        anchors = np.array([[0, 0], [p[0], 0], [p[1], p[2]], [p[3], p[4]]])
        xy = p[5:].reshape(-1, 2)
        horiz2 = ((xy[:, None, :] - anchors[None, :, :])**2).sum(axis=2)        # (n, 4)
        return (np.sqrt(horiz2 + (z[:, None] - az)**2) - d).ravel()

    # start: rough field, samples at the drone's own estimate shifted from takeoff frame to anchor frame
    p0 = np.r_[ROUGH_LENGTH, ROUGH_LENGTH, ROUGH_WIDTH, 0.0, ROUGH_WIDTH, (f + INSET).ravel()]
    p = least_squares(residuals, p0, loss="soft_l1", f_scale=0.10).x       # soft_l1: ignores spikes
    anchors = {"A": (0.0, 0.0), "B": (p[0], 0.0), "C": (p[1], p[2]), "D": (p[3], p[4])}
    spread = 1.4826 * np.median(np.abs(residuals(p)))                      # typical misfit, m
    return anchors, spread, p[5:].reshape(-1, 2)


def takeoff_frame(f, xy, hover_samples=20):
    """Rotation between the drone's own frame and the anchor frame (best fit over the survey),
    and where it ended: the final hover, which is where the next flight takes off."""
    fc, ac = f - f.mean(0), xy - xy.mean(0)
    U, _, Vt = np.linalg.svd(fc.T @ ac)
    R = (U @ Vt).T
    assert np.linalg.det(R) > 0, "frames mirrored: label anchors counter-clockwise"
    heading = np.arctan2(R[1, 0], R[0, 0])
    origin = xy[-hover_samples:].mean(0)
    return origin, heading


def M1Survey(path="M1Truth.txt"):
    """Stand-in for the real survey: returns the 4 known corners as a (4, 3) array, rows A B C D."""
    return np.loadtxt(path, comments="#")


if __name__ == "__main__":
    d, z, f = load(sys.argv[1])
    anchors, spread, xy = solve(d, z, f)
    origin, heading = takeoff_frame(f, xy)

    print(f"{len(d)} samples, typical misfit {spread*100:.1f} cm" + ("   <-- TOO HIGH, re-fly" if spread > 0.10 else ""))
    for k, (x, y) in anchors.items():
        print(f"  {k}: x={x:6.3f}  y={y:6.3f}  z={ANCHOR_Z[k]:.2f}")
    print(f"Next takeoff spot ({origin[0]:.3f}, {origin[1]:.3f}), heading {np.degrees(heading):+.1f} deg")

    json.dump({"anchors": {k: [x, y, ANCHOR_Z[k]] for k, (x, y) in anchors.items()},
               "takeoff_origin": origin.tolist(), "takeoff_heading_rad": float(heading)},
              open("field.json", "w"), indent=2)
    print("Wrote field.json")