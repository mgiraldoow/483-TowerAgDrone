import os

import crops
import grid
import scan

LINE_LENGTH = 1.0
# test field
STRIP_HALF_WIDTH = 0.25
griddata_path = os.path.join(grid.DATA_DIR, 'scantestflightnohud_griddata.json')

# the scan path is swapped for one straight line
if not hasattr(scan, 'segments'):
    raise Exception('scan.py has no segments() to replace; this test needs updating')
scan.segments = lambda g, start: [[[LINE_LENGTH, 0.0]]]

# a thin strip around the line, so the scan code has a grid to label crops with
field = [[0.0, STRIP_HALF_WIDTH, 0.0], [LINE_LENGTH, STRIP_HALF_WIDTH, 0.0],
         [LINE_LENGTH, -STRIP_HALF_WIDTH, 0.0], [0.0, -STRIP_HALF_WIDTH, 0.0]]


def fly(drone_client, results):

    results.update(grid=None, crops=None)
    g = results['grid'] = grid.Grid(field, griddata_path)

    drone_client.arm()
    drone_client.cf.param.set_value('ae483par.reset_observer', 1)   # clear floor drift
    drone_client.stop(2.0)
    drone_client.setpoint = [0.0, 0.0, 0.0]
    crops.tolerance(drone_client)

    drone_client.time_log('START')

    # flight 1: 1 m straight forward with crop scanning, then land at home
    drone_client.takeoff(z=scan.Z, scan=True)
    drone_client.time_log('SCAN START')
    found = results['crops'] = scan.scan(drone_client, g)
    drone_client.land_at_home(*scan.HOME, stop_s=1.0)
    drone_client.time_log('SCAN END')
    print(f'found {len(found)} crop(s)')

    # flight 2: water every crop in discovery order, refilling when needed
    drone_client.time_log('WATER START')
    drone_client.takeoff(z=scan.Z, scan=True)
    scan.water(drone_client, found)
    drone_client.land_at_home(*scan.HOME, stop_s=1.0)
    drone_client.time_log('WATER END')
    drone_client.time_log('DONE')
