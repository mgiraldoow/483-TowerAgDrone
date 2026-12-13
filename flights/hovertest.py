import numpy as np

import crops
import scan

def fly(drone_client, results):
    drone_client.arm()
    # clear anything from the floor
    drone_client.cf.param.set_value('ae483par.reset_observer', 1)
    drone_client.stop(2.0)
    drone_client.setpoint = [0.0, 0.0, 0.0]
    crops.tolerance(drone_client)

    drone_client.time_log('START')

    # take off, hold over the mark, land
    drone_client.takeoff(z=scan.Z)
    t_h0 = drone_client.time_log('HOVER START')['t_drone']
    drone_client.move(0.0, 0.0, scan.Z, 0.0, 10.0)
    t_h1 = drone_client.time_log('HOVER END')['t_drone']
    drone_client.land()
    drone_client.stop(2.0)
    drone_client.time_log('DONE')
