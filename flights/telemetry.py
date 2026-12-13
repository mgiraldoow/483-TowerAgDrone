import time
from collections import deque

import numpy as np

PM_STATES = {0: 'On Battery', 1: 'Charging', 2: 'Charged', 3: 'Low power', 4: 'Shutdown'}

duration = None
row_period = 0.5
num_rows = 10

### table making

HEADER = (f'{"t":>8} | {"p_x":>7} {"p_y":>7} {"p_z":>7} | '
          f'{"psi":>7} {"theta":>7} {"phi":>7} | '
          f'{"d0":>6} {"d1":>6} {"d2":>6} {"d3":>6} | '
          f'{"vbat":>5} {"level":>5} {"state":>9}')
UNITS = (f'{"[s]":>8} | {"[m]":>7} {"[m]":>7} {"[m]":>7} | '
         f'{"[deg]":>7} {"[deg]":>7} {"[deg]":>7} | '
         f'{"[m]":>6} {"[m]":>6} {"[m]":>6} {"[m]":>6} | '
         f'{"[V]":>5} {"[%]":>5} {"":>9}')


def make_row(client):
    t, x = client.latest('ae483log.p_x')
    _, y = client.latest('ae483log.p_y')
    _, z = client.latest('ae483log.p_z')
    _, psi = client.latest('ae483log.psi')
    _, theta = client.latest('ae483log.theta')
    _, phi = client.latest('ae483log.phi')
    _, vbat = client.latest('pm.vbat')
    _, level = client.latest('pm.batteryLevel')
    _, state = client.latest('pm.state')
    d = [client.latest(f'dlog.td{i}')[1] for i in range(4)]
    return (t, x, y, z, np.degrees(psi), np.degrees(theta), np.degrees(phi), d, vbat, level, state)


def format_row(row):
    t, x, y, z, psi, theta, phi, d, vbat, level, state = row
    t_str = f'{t:8.2f}' if t is not None else f'{"---":>8}'
    d_str = ' '.join(f'{di:6.3f}' for di in d)
    return (f'{t_str} | {x:7.3f} {y:7.3f} {z:7.3f} | '
            f'{psi:7.1f} {theta:7.1f} {phi:7.1f} | {d_str} | '
            f'{vbat:5.2f} {level:5.0f} {PM_STATES.get(state, "?"):>9}')


def format_towers(towers, error=None):
    lines = ['Tower pos']
    if towers is None:
        lines.append(f'  not available: {error}')
        return '\n'.join(lines)
    lines.append(f'{"anchor":>6} {"x [m]":>8} {"y [m]":>8} {"z [m]":>8}')
    for i, (x, y, z) in enumerate(towers):
        lines.append(f'{i:>6} {x:8.3f} {y:8.3f} {z:8.3f}')
    return '\n'.join(lines)


def fly(drone_client, results):
    results['towers'] = None
    # trys towers but keeps going so loco doesnt need to be set up
    try:
        true_pos = drone_client.tower_positions()
        results['towers'] = true_pos.tolist()
        tower_text = format_towers(true_pos)
    except Exception as e:
        tower_text = format_towers(None, e)

    rows = deque(maxlen=num_rows)
    start = time.time()
    while duration is None or time.time() - start < duration:
        rows.append(make_row(drone_client))
        frame = [tower_text, '', HEADER, UNITS, '-' * len(HEADER)]
        frame += [format_row(r) for r in rows]

        # Clear the screen and redraw from the top left
        print('\x1b[H\x1b[J' + '\n'.join(frame), flush=True)
        time.sleep(row_period)

    # Pause after landing
    drone_client.stop(1.0)
