import json
import os

import numpy as np

# data folder, where flights save their griddata files
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')

# the short side of the field gets SHORT_CELLS cells, the long side as many as keep the cells
# about square: round(SHORT_CELLS * long / short), so a 3.0 x 1.5 m field is 3 x 6
SHORT_CELLS = 3


def point(corners, u, v):
    # field point at (u, v), u along A -> B and v along A -> D, each 0 to 1
    A, B, C, D = np.asarray(corners, dtype=float)[:, :2]
    u = np.asarray(u, dtype=float)[..., None]
    v = np.asarray(v, dtype=float)[..., None]
    return (1 - u)*(1 - v)*A + u*(1 - v) * B + u*v*C + (1 - u)*v*D


def uv(corners, p):
    # inverse of point
    A, B, C, D = np.asarray(corners, dtype=float)[:, :2]
    p = np.asarray(p, dtype=float)[..., :2]
    u = np.full(p.shape[:-1], 0.5)
    v = np.full(p.shape[:-1], 0.5)
    for _ in range(6):
        r = point(corners, u, v) - p
        pu = (1 - v)[..., None] * (B - A) + v[..., None] * (C - D)
        pv = (1 - u)[..., None] * (D - A) + u[..., None] * (C - B)
        det = pu[..., 0] * pv[..., 1] - pu[..., 1] * pv[..., 0]
        u = u - (r[..., 0] * pv[..., 1] - r[..., 1] * pv[..., 0]) / det
        v = v - (pu[..., 0] * r[..., 1] - pu[..., 1] * r[..., 0]) / det
    return u, v


def cells_of(g, p):
    # which cells (row, col) the points [x, y, ...] are in, or -1 if outside the field
    u, v = uv(g['corners'], p)
    inside = (u >= 0) & (u < 1) & (v >= 0) & (v < 1)
    row = np.where(inside, np.floor(v * g['rows']), -1).astype(int)
    col = np.where(inside, np.floor(u * g['cols']), -1).astype(int)
    return row, col


def cell_of(g, p):
    # (row, col) of one position [x, y], or None if it is outside the field
    row, col = cells_of(g, np.asarray(p, dtype=float)[None, :2])
    return None if row[0] < 0 else (int(row[0]), int(col[0]))


def cell_counts(W, H, short=SHORT_CELLS):
    # (rows, cols): cols split W (the A->B direction, u), rows split H (the A->D direction, v)
    if W <= H:
        return max(short, int(round(short * H / W))), short
    return short, max(short, int(round(short * W / H)))


def Grid(corners, filename=None, rows=None, cols=None):
    # build a grid from the four corners, u runs A -> B (cols) and v runs A -> D (rows)
    c = np.asarray(corners, dtype=float)
    A, B, C, D = c[:, :2]
    W = (np.linalg.norm(B - A) + np.linalg.norm(C - D)) / 2
    H = (np.linalg.norm(D - A) + np.linalg.norm(C - B)) / 2
    if rows is None or cols is None:
        rows, cols = cell_counts(W, H)

    cells = []
    for col in range(cols): 
        for row in (range(rows) if col % 2 == 0 else reversed(range(rows))):
            u0, u1, v0, v1 = col / cols, (col + 1) / cols, row / rows, (row + 1) / rows
            cells.append({
                'row': row,
                'col': col,
                'center': point(c, (u0 + u1) / 2, (v0 + v1) / 2).tolist(),
                'corners': [point(c, u, v).tolist() for u, v in [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]],
            })

    g = {
        'rows': rows,
        'cols': cols,
        'corners': c.tolist(),
        'size': [float(W), float(H)],
        'cells': cells,
    }
    if filename is not None:
        with open(filename, 'w') as f:
            json.dump(g, f, indent=2)
    return g


def load(filename):
    # grid from a saved griddata file
    with open(filename) as f:
        saved = json.load(f)
    return Grid(saved['corners'], rows=saved.get('rows'), cols=saved.get('cols'))


# def GridFlight(drone_client, centers, z=0.5, speed=0.20, hover=0.5, takeoff_xy=(0.0, 0.0)):
#     # special flight for milestone 1 test and milestone 2 RMS goal (legacy/ only)
#     # centers is now [c['center'] for c in g['cells']], and followPath starts from here()
#     home = (0.0, 0.0, z)
#     ox, oy = takeoff_xy
#     prev = home
#     for x, y in centers:
#         wp = (x - ox, y - oy, z)
#         drone_client.followPath([prev, wp], v=speed)
#         drone_client.hover(hover)
#         prev = wp
#     drone_client.followPath([prev, home], v=speed)