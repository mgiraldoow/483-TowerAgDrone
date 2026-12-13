import os

import crops
import grid
import scan
import survey

use_towers = True
griddata_path = os.path.join(grid.DATA_DIR, 'surveytestflightnohud_griddata.json')


def fly(drone_client, results):
    results.update(grid=None, corners_ranges_only=None, corners_position_based=None, towers=None)
    towers = drone_client.tower_positions() if use_towers else None
    if towers is not None:
        results['towers'] = towers.tolist()

    drone_client.arm()
    drone_client.stop(2.0)
    drone_client.setpoint = [0.0, 0.0, 0.0]
    crops.tolerance(drone_client)

    drone_client.time_log('START')

    drone_client.takeoff(z=scan.Z, scan=True)
    t0 = drone_client.time_log('SURVEY START')['t_drone']
    survey.SurveyFlight(drone_client, towers=towers)
    
    t1 = drone_client.time_log('SURVEY END')['t_drone']
    # the hover over the mark in land_at_home is the origin for the ranges only solve
    drone_client.land_at_home(*scan.HOME, stop_s=1.0)
    drone_client.time_log('DONE')

    print('\n--- ranges only ---')
    corners = results['corners_ranges_only'] = survey.SurveyRanges(drone_client.data, t0, t1, strict=False, towers=towers)
    g = results['grid'] = grid.Grid(corners, griddata_path)
    print(f'grid: {g["rows"]} x {g["cols"]} cells, field {g["size"][1]:.2f} x {g["size"][0]:.2f} m')

    print('\n--- position based (old), same log ---')
    try:
        results['corners_position_based'] = survey.Survey(drone_client.data, t0, t1, strict=False, towers=towers)
    except Exception as e:
        print(f'old survey failed: {e}')
