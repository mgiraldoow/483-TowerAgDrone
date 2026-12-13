import threading

import numpy as np
import crops
import grid
import hud
from tools.myclients import POSITION, series

Z = 0.5
PATTERN = 'cells'
SPACING = 0.15

SPEED = 0.1
WATER_SPEED = 0.2

HOME = (0.0, 0.0)

# m, how far inside each cell edge the scan stays
EDGE_MARGIN = SPACING / 2
# m, a crop found this close to one already recorded is the same crop (0.15 double counted in sim)
MERGE_RADIUS = 0.25
# crop.height samples in a row (100 Hz) before a run counts as a crop
MIN_SAMPLES = 3


def passes(g, spacing=SPACING):
    # [x, y] waypoints for back and forth passes parallel to AB, half a spacing inside every edge
    W, H = g['size']
    mu, mv = spacing / 2 / W, spacing / 2 / H
    # enough passes that the gaps are <= spacing
    n = int(np.ceil((H - spacing) / spacing - 1e-9)) + 1
    path = []
    for k, v in enumerate(np.linspace(mv, 1 - mv, n)):
        a, b = grid.point(g['corners'], mu, v), grid.point(g['corners'], 1 - mu, v)
        path += [a, b] if k % 2 == 0 else [b, a]
    return path


def cell_path(g, cell, start, spacing=SPACING):
    # [x, y] waypoints for one cell, zigzagging from the corner nearest start to the opposite one
    # passes are spacing m apart and stay EDGE_MARGIN inside the edges
    W, H = g['size']
    # cell size, margin as a fraction of the cell, and size inside the margin
    w, h = W / g['cols'], H / g['rows']
    mu, mv = EDGE_MARGIN / w, EDGE_MARGIN / h
    wi, hi = max(w - 2 * EDGE_MARGIN, 1e-6), max(h - 2 * EDGE_MARGIN, 1e-6)
    # pass spacing in unit square coords
    dc = spacing * np.hypot(1 / wi, 1 / hi)

    # in a unit square from (0, 0) to (1, 1) the passes are the lines a + b = c,
    # alternating between the bottom/right edges (e1) and the left/top edges (e2)
    n = max(1, int(np.ceil(2 / dc - 1e-9)))
    unit = [(0.0, 0.0)]
    for k in range(1, n):
        c = 2 * k / n
        e1 = (c, 0.0) if c <= 1 else (1.0, c - 1)
        e2 = (0.0, c) if c <= 1 else (c - 1, 1.0)
        unit += [e1, e2] if k % 2 else [e2, e1]
    unit.append((1.0, 1.0))

    def to_field(points):
        a = np.array([p[0] for p in points])
        b = np.array([p[1] for p in points])
        u = (cell['col'] + mu + a * (1 - 2 * mu)) / g['cols']
        v = (cell['row'] + mv + b * (1 - 2 * mv)) / g['rows']
        return grid.point(g['corners'], u, v)

    # start at the corner of this cell nearest start (where the last cell ended)
    corners_unit = [(0, 0), (1, 0), (0, 1), (1, 1)]
    nearest = int(np.argmin(np.linalg.norm(to_field(corners_unit) - np.asarray(start, float)[:2], axis=1)))
    fa, fb = corners_unit[nearest]
    return list(to_field([(abs(fa - a), abs(fb - b)) for a, b in unit]))


def segments(g, start=HOME):
    # the scan as point lists, one per cell (one for a sweep), each starting where the last ended
    if PATTERN == 'sweep':
        return [passes(g)]
    out, here = [], np.asarray(start, float)[:2]
    for cell in g['cells']:
        out.append(cell_path(g, cell, here))
        here = out[-1][-1]
    return out


def path(g, start=HOME):
    # the whole scan as one list of points
    return [p for points in segments(g, start) for p in points]


def _xy(points):
    # [[x, y], ...] as plain floats, since send_hud quietly drops a packet holding numpy arrays
    return [[float(p[0]), float(p[1])] for p in points]


class CropDetector:
    # finds crops in crop.height as it arrives: a crop is a run of samples at least half a block
    # high, recorded when the drone leaves it. the max height names it, the average position is
    # where to water, and a run within MERGE_RADIUS of a recorded crop updates that one instead

    def __init__(self, merge_radius=None, on_new=None, on_change=None):
        self.merge_radius = MERGE_RADIUS if merge_radius is None else merge_radius
        self.on_new, self.on_change = on_new, on_change
        self.found = []
        self.run = []

    def feed(self, h, x, y):
        if h >= crops.BLOCK_HEIGHT / 2:
            self.run.append((h, x, y))
        else:
            self.close()

    def close(self):
        run, self.run = self.run, []
        if len(run) < MIN_SAMPLES:
            return
        height = max(r[0] for r in run)
        center = np.mean([r[1:] for r in run], axis=0)
        for crop in self.found:
            if np.hypot(*(np.asarray(crop['center']) - center)) < self.merge_radius:
                crop['runs'] += 1
                crop['center'] = ((np.asarray(crop['center']) * (crop['runs'] - 1) + center) / crop['runs']).tolist()
                if height > crop['height']:
                    crop['height'] = float(height)
                    crop['crop'] = crops.identify(height)
                if self.on_change:
                    self.on_change(crop)
                return
        crop = {'crop': crops.identify(height), 'height': float(height), 'center': center.tolist(), 'runs': 1}
        self.found.append(crop)
        if self.on_new:
            self.on_new(crop)


class LiveDetector:
    # feeds new crop.height samples to a CropDetector from a background thread during the scan

    def __init__(self, drone_client, detector, period=0.05):
        self.client, self.detector, self.period = drone_client, detector, period
        self.done = threading.Event()
        # only samples from now on
        self.next = len(drone_client.data['crop.height']['time'])
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _step(self):
        data = self.client.data
        t_all, h_all = data['crop.height']['time'], data['crop.height']['data']
        n = min(len(t_all), len(h_all))
        if n <= self.next:
            return
        t = np.array(t_all[self.next:n], dtype=float)
        h = np.array(h_all[self.next:n], dtype=float)
        self.next = n
        x, y = (np.interp(t, *series(data, name, since=t[0])) for name in POSITION[:2])
        for hi, xi, yi in zip(h, x, y):
            self.detector.feed(hi, xi, yi)

    def _loop(self):
        while not self.done.is_set():
            self._step()
            self.done.wait(self.period)

    def stop(self):
        self.done.set()
        self.thread.join()
        self._step()
        self.detector.close()
        return self.detector.found


def detect(data, t_start=None, t_end=None, merge_radius=None):
    # the same detection afterwards from a saved flight's drone data, for analysis
    t, h = series(data, 'crop.height')
    keep = np.ones(len(t), bool)
    if t_start is not None:
        keep &= t >= t_start
    if t_end is not None:
        keep &= t <= t_end
    t, h = t[keep], h[keep]
    x, y = (np.interp(t, *series(data, name)) for name in POSITION[:2])
    detector = CropDetector(merge_radius)
    for hi, xi, yi in zip(h, x, y):
        detector.feed(hi, xi, yi)
    detector.close()
    return detector.found


def scan(drone_client, g):
    # fly the scan, recording crops as they are found, and return them in discovery order
    detector = CropDetector()

    def show():
        hud.show(crops=[[c['center'][0], c['center'][1], c['crop']] for c in detector.found])

    def on_new(crop):
        show()
        # the HUD shows the name for 3 s
        hud.show(found={'n': len(detector.found), 'name': crop['crop']})
        x, y = crop['center']
        drone_client.time_log(f'FOUND {crop["crop"]} at ({x:.2f}, {y:.2f}), height {crop["height"]:.3f} m')

    detector.on_new, detector.on_change = on_new, lambda crop: show()
    found = detector.found
    hud.show(state='scan')
    live = LiveDetector(drone_client, detector).start()
    here = drone_client.here()
    for points in segments(g, here):
        # planned path on the HUD: just this cell (the whole sweep for PATTERN 'sweep')
        hud.show(path=_xy([here] + points))
        drone_client.followPath(points, v=SPEED)
        here = points[-1]
    live.stop()
    # planned path: back home to land
    hud.show(path=_xy([drone_client.here(), HOME]))
    show()
    for c in found:
        print(f'crop: {c["crop"]} at ({c["center"][0]:+.2f}, {c["center"][1]:+.2f}), '
              f'max height {c["height"]:.3f} m, seen on {c["runs"]} pass(es)')
    return found


def refill(drone_client):
    hud.show(state='refill')
    drone_client.time_log('REFILL: going home')
    drone_client.land_at_home(*HOME, stop_s=3.0)
    crops.refill()
    drone_client.takeoff(z=Z, scan=True)
    drone_client.time_log(f'REFILL: done, water {crops.WATER:.3f}')
    hud.show(state='water')


def trip(todo):
    # the crops at the front of todo that the water left now covers, one trip from home
    w, out = crops.WATER, []
    for c in todo:
        if w < crops.CROPS[c['crop']]['water']:
            break
        out.append(c)
        w -= crops.CROPS[c['crop']]['water']
    return out


def show_trip(start, todo):
    # planned path: this tank's trip, ending at home (to refill, or to land after the last)
    hud.show(path=_xy([start] + [c['center'] for c in trip(todo)] + [HOME]))


def water(drone_client, found):
    # visit every crop in discovery order, bob over it and spend its water
    # skips 'unknown'
    todo = [c for c in found if c['crop'] in crops.CROPS]
    hud.show(state='water')
    show_trip(drone_client.here(), todo)
    for i, c in enumerate(todo):
        name = c['crop']
        if crops.WATER < crops.CROPS[name]['water']:
            refill(drone_client)
            show_trip(HOME, todo[i:])
        hud.show(crop=name)
        drone_client.followPath([c['center']], v=WATER_SPEED)
        drone_client.bob()
        crops.use_water(name)
        x, y, z = drone_client.position()
        drone_client.time_log(f'WATERED {name} at ({x:.2f}, {y:.2f}, {z:.2f}), water left {crops.WATER:.3f}')