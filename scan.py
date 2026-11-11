import numpy as np
import crops
import grid

Z = 0.5
PATTERN = 'cells'
SPACING = 0.15

SPEED = 0.2
WATER_SPEED = 0.2

HOME = (0.0, 0.0)
POSITION = ['ae483log.p_x', 'ae483log.p_y']


def passes(g, spacing=SPACING):
    """Waypoints [x, y]: back-and-forth passes parallel to AB, half a spacing inside every edge."""
    W, H = g['size']
    mu, mv = spacing / 2 / W, spacing / 2 / H
    n = int(np.ceil((H - spacing) / spacing - 1e-9)) + 1     # enough passes that the gaps are <= spacing
    path = []
    for k, v in enumerate(np.linspace(mv, 1 - mv, n)):
        a, b = grid.point(g['corners'], mu, v), grid.point(g['corners'], 1 - mu, v)
        path += [a, b] if k % 2 == 0 else [b, a]
    return path


def cell_path(g, cell, spacing=SPACING):
    """Waypoints [x, y] for one cell: center -> zigzag to the bottom-right corner ->
    back to center -> zigzag to the top-left corner. Passes are parallel to the cell's
    diagonal (bottom-left to top-right), `spacing` m apart, half a spacing inside the edges."""
    W, H = g['size']
    w, h = W / g['cols'], H / g['rows']               # cell size [m]
    mu, mv = spacing / 2 / w, spacing / 2 / h          # margin, as a fraction of the cell
    wi, hi = w - spacing, h - spacing                  # inside the margin [m]
    dc = spacing * np.hypot(wi, hi) / (wi * hi)        # pass spacing in unit-square coords

    # Green half in a unit square: passes are the lines a - b = k*dc, each running
    # between the bottom edge and the right edge, alternating direction.
    green = [(0.5, 0.5), (1.0, 1.0)]                   # center, then up the diagonal
    k = 1
    while k * dc < 1 - 1e-9:
        bottom, right = (k * dc, 0.0), (1.0, 1.0 - k * dc)
        green += [right, bottom] if k % 2 else [bottom, right]
        k += 1
    green.append((1.0, 0.0))                           # bottom-right corner
    blue = [(1 - a, 1 - b) for a, b in green]          # same, rotated 180 degrees; starts at center

    # Unit square -> this cell (inside its margin) -> field coordinates -> floor
    u = (cell['col'] + mu + np.array([a for a, _ in green + blue]) * (1 - 2 * mu)) / g['cols']
    v = (cell['row'] + mv + np.array([b for _, b in green + blue]) * (1 - 2 * mv)) / g['rows']
    return list(grid.point(g['corners'], u, v))


def path(g):
    """The whole scan, for the chosen PATTERN."""
    if PATTERN == 'sweep':
        return passes(g)
    return [p for cell in g['cells'] for p in cell_path(g, cell)]


def series(data, name):
    """(time, values) for one logged variable, trimmed to equal length (safe while still logging)."""
    t, y = data[name]['time'], data[name]['data']
    n = min(len(t), len(y))
    return np.array(t[:n], dtype=float), np.array(y[:n], dtype=float)


def classify(data, g, t_start=None, t_end=None):
    """One result per cell, in flight order: row, col, crop (None if bare), height, center [x, y]."""
    t, h = series(data, 'crop.height')
    keep = np.ones(len(t), bool)
    if t_start is not None:
        keep &= t >= t_start
    if t_end is not None:
        keep &= t <= t_end
    t, h = t[keep], h[keep]
    xy = np.column_stack([np.interp(t, *series(data, n)) for n in POSITION])
    row, col = grid.cells_of(g, xy)

    results = []
    for cell in g['cells']:
        here = (row == cell['row']) & (col == cell['col'])
        seen = here & (h >= crops.BLOCK_HEIGHT / 2)       # samples that saw something
        result = {'row': cell['row'], 'col': cell['col'], 'crop': None, 'height': 0.0, 'center': None}
        if seen.any():
            result['height'] = float(h[seen].max())
            result['crop'] = crops.identify(result['height'])
            result['center'] = xy[seen].mean(axis=0).tolist()
        results.append(result)
    return results


def fly(drone_client, path, v):
    """Fly through [x, y] waypoints at height Z, starting from the last commanded point."""
    p = drone_client.here()
    for xy in path:
        q = [float(xy[0]), float(xy[1]), Z]
        drone_client.move_smooth(p, q, 0.0, v)
        p = q


def refill(drone_client):
    drone_client.time_log('REFILL: going home')
    drone_client.home(*HOME)
    drone_client.activate_scan(False)   # safe only because HOME is bare floor
    drone_client.land()
    drone_client.stop(1.0)
    crops.refill()

    drone_client.takeoff(z=Z)
    drone_client.activate_scan(True)
    drone_client.time_log(f'REFILL: done, water {crops.water:.3f}')


def water(drone_client, results):
    """Visit every identified crop in flight order: bob over it and spend its water."""
    for r in results:
        name = r['crop']
        if name not in crops.CROPS:   # bare (None) or 'unknown'
            continue
        if crops.water < crops.CROPS[name]['water']:
            refill(drone_client)
        fly(drone_client, [r['center']], WATER_SPEED)
        drone_client.bob()
        crops.use_water(name)
        drone_client.time_log(f'WATERED {name} in cell ({r["row"]}, {r["col"]}), water left {crops.water:.3f}')


def run(drone_client, g):
    t0 = drone_client.time_log('SCAN START')['t_drone']
    fly(drone_client, path(g), SPEED)
    t1 = drone_client.time_log('SCAN DONE')['t_drone']

    results = classify(drone_client.data, g, t0, t1)
    for r in results:
        print(f'cell ({r["row"]}, {r["col"]}): {r["crop"]}  (max height {r["height"]:.3f} m)')

    water(drone_client, results)
    return results