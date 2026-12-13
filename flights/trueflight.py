import os

import crops
import grid
import hud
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

    # open the HUD with no field (empty until the survey is solved) and wait for Start
    hud.show(state='idle')
    hud.launch_hud()
    hud.start_stream(drone_client, results)
    hud.wait_for_start()

    drone_client.arm()
    # clear anything from the floor
    drone_client.cf.param.set_value('ae483par.reset_observer', 1)
    drone_client.stop(2.0)
    drone_client.setpoint = [0.0, 0.0, 0.0]
    crops.tolerance(drone_client)

    drone_client.time_log('START')

    # survey flight, land, solve on the ground from the tower ranges alone
    if do_survey:
        hud.show(path=[[0.0, 0.0]] + [p[:2] for p in survey.survey_path(towers)])
        drone_client.takeoff(z=scan.Z, scan=True)
        hud.show(state='survey')
        t0 = drone_client.time_log('SURVEY START')['t_drone']
        survey.SurveyFlight(drone_client, towers=towers)
        t1 = drone_client.time_log('SURVEY END')['t_drone']
        hud.show(state='home')
        drone_client.land_at_home(*scan.HOME, stop_s=2.0)
        hud.show(state='solve', path=None)
        corners = survey.SurveyRanges(drone_client.data, t0, t1, strict=False, towers=towers)
    else:
        corners = base
    results['corners_surveyed'] = corners
    g = results['grid'] = grid.Grid(corners, griddata_path)
    print(f'grid: {g["rows"]} x {g["cols"]} cells, field {g["size"][1]:.2f} x {g["size"][0]:.2f} m')
    hud.show(field=hud.field(g))
    if towers is not None:
        hud.show(true_corners=[c[:2] for c in base])

    # scan flight, scan, recording crops as they are found, then land
    drone_client.takeoff(z=scan.Z, scan=True)
    drone_client.time_log('SCAN START')
    found = results['crops'] = scan.scan(drone_client, g)
    hud.show(state='home')
    drone_client.land_at_home(*scan.HOME, stop_s=2.0)
    drone_client.time_log('SCAN END')

    # water flight, visit every crop in discovery order, refilling when needed
    drone_client.time_log('WATER START')
    drone_client.takeoff(z=scan.Z, scan=True)
    hud.show(state='water')
    scan.water(drone_client, found)
    hud.show(state='home')
    drone_client.land_at_home(*scan.HOME, stop_s=1.0)
    drone_client.time_log('WATER END')
    drone_client.time_log('DONE')
