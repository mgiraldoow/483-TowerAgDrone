import os

import crops
import grid
import scan
import survey

use_towers = True
# skip survey and fly the base corners
do_survey = True
griddata_path = os.path.join(grid.DATA_DIR, 'trueflight_griddata.json')


def fly(drone_client, results):
    results.update(grid=None, corners_surveyed=None, corners_true=None, towers=None, crops=None)

    # the base corners, from the towers' own positions or else the paced out values
    towers = drone_client.tower_positions() if use_towers else None
    base = survey.nominal_corners(towers)
    if towers is not None:
        results.update(towers=towers.tolist(), corners_true=base)

    drone_client.arm()
    # clear anything from the floor
    drone_client.cf.param.set_value('ae483par.reset_observer', 1)
    drone_client.stop(2.0)
    drone_client.setpoint = [0.0, 0.0, 0.0]
    crops.tolerance(drone_client)

    drone_client.time_log('START')

    # survey flight, land, solve on the ground from the tower ranges alone
    if do_survey:
        drone_client.takeoff(z=scan.Z, scan=True)
        t0 = drone_client.time_log('SURVEY START')['t_drone']
        survey.SurveyFlight(drone_client, towers=towers)
        t1 = drone_client.time_log('SURVEY END')['t_drone']
        drone_client.land_at_home(*scan.HOME, stop_s=2.0)
        corners = survey.SurveyRanges(drone_client.data, t0, t1, strict=False, towers=towers)
    else:
        corners = base
    results['corners_surveyed'] = corners
    g = results['grid'] = grid.Grid(corners, griddata_path)
    print(f'grid: {g["rows"]} x {g["cols"]} cells, field {g["size"][1]:.2f} x {g["size"][0]:.2f} m')

    # scan flight, scan, recording crops as they are found, then land
    drone_client.takeoff(z=scan.Z, scan=True)
    drone_client.time_log('SCAN START')
    found = results['crops'] = scan.scan(drone_client, g)

    drone_client.land_at_home(*scan.HOME, stop_s=2.0)
    drone_client.time_log('SCAN END')

    # water flight, visit every crop in discovery order, refilling when needed
    drone_client.time_log('WATER START')
    drone_client.takeoff(z=scan.Z, scan=True)

    scan.water(drone_client, found)

    drone_client.land_at_home(*scan.HOME, stop_s=1.0)
    drone_client.time_log('WATER END')
    drone_client.time_log('DONE')
