import numpy as np
import crops

# FIXME: your field
FIELD_ORIGIN = (0.0, 0.0)  # bottom-left field corner [m]
CELL = 0.5                 # cell size [m]
N = 3                      # cells per side
Z = 0.5                    # cruise height [m] (Corn is 0.203 m)
SPACING = 0.10             # distance between passes = spray width [m]
SPEED = 0.2                # [m/s]
HOME = (0.0, 0.0)          # FIXME: bare floor OUTSIDE the field, away from the towers

# Up column 0, down column 1, up column 2
ORDER = [(col, row) for col in range(N)
         for row in (range(N) if col % 2 == 0 else reversed(range(N)))]


def cell_path(cell):
    """Waypoints [x, y] for one cell."""
    margin = SPACING / 2               # outer passes sit half a swath inside the edges
    size = CELL - 2 * margin
    dc = SPACING * np.sqrt(2) / size   # pass spacing in units of the (unit-square) cell

    # Green half in unit-square coords. Passes are the lines u - v = k*dc; each
    # one runs between the bottom edge (a) and the right edge (b), alternating.
    green = [(0.5, 0.5), (1.0, 1.0)]   # center, then up the diagonal
    k = 1
    while k * dc < 1 - 1e-9:
        a, b = (k * dc, 0.0), (1.0, 1.0 - k * dc)
        green += [b, a] if k % 2 else [a, b]
        k += 1
    green.append((1.0, 0.0))           # bottom-right corner

    blue = [(1 - u, 1 - v) for u, v in green]   # green rotated 180 degrees; starts at center

    x0 = FIELD_ORIGIN[0] + cell[0] * CELL + margin
    y0 = FIELD_ORIGIN[1] + cell[1] * CELL + margin
    return [np.array([x0 + u * size, y0 + v * size]) for u, v in green + blue]


def cell_of(p):
    """Which cell (column, row) the point [x, y, ...] is in, or None if outside the field."""
    col = int(np.floor((p[0] - FIELD_ORIGIN[0]) / CELL))
    row = int(np.floor((p[1] - FIELD_ORIGIN[1]) / CELL))
    return (col, row) if 0 <= col < N and 0 <= row < N else None


def fly_cell(client, cell):
    """Fly one cell's pattern, starting from wherever the drone is."""
    print(f'Scan: cell {cell}')
    p = client.position()
    for xy in cell_path(cell):
        q = np.array([xy[0], xy[1], Z])
        if np.linalg.norm(q - p) > 1e-3:   # move_smooth can't do a zero-length move
            client.move_smooth(p, q, 0.0, SPEED)
        p = q


def refill_at_home(client):
    client.home(*HOME, v=SPEED)
    client.activate_scan(False)            # safe only because HOME is bare floor
    client.land()
    client.stop(1.0)
    client.time_log('Refilling')
    crops.refill()                         # FIXME: whatever refilling physically is
    client.takeoff(z=Z)
    client.activate_scan(True)
    client.time_log('Refilled')


def spray(client, name, center):
    """FIXME: spray. For now, fly over the crop's center."""
    client.move_smooth(client.position(), [center[0], center[1], Z], 0.0, SPEED)


def run_mission(client):
    """Scan every cell, identify its crop, water it, refill when low. Returns {cell: result}."""
    results = {}
    for cell in ORDER:
        if crops.water < crops.max_water():   # might not cover the next crop
            print(f'Water {crops.water:.3f} < {crops.max_water():.3f}: refilling')
            refill_at_home(client)

        n0 = len(client.crop_events)
        fly_cell(client, cell)

        # Only edges seen inside THIS cell (the leg in starts in the previous one)
        mine = [e for e in client.crop_events[n0:]
                if e['p_onset'][0] is not None and cell_of(e['p_onset']) == cell]
        name, center = crops.classify_cell(mine)

        if name in crops.CROPS:
            spray(client, name, center)
            crops.use_water(name)
        results[cell] = {'crop': name, 'center': None if center is None else center.tolist()}
        client.time_log(f'Cell {cell}: {name}, water left {crops.water:.3f}')
    return results