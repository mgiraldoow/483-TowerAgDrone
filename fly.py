import numpy as np


def Takeoff(drone_client, z = 0.5):
    # Graceful takeoff
    drone_client.move(0.0, 0.0, 0.2, 0.0, 1.0)
    drone_client.move_smooth([0., 0., 0.2], [0., 0., z], 0.0, 0.20)
    drone_client.move(0.0, 0.0, z, 0.0, 0.5)

    return None

def Land(drone_client, z = 0.5):
    # Graceful landing
    drone_client.move(0.0, 0.0, z, 0.0, 0.5)
    drone_client.move_smooth([0., 0., z], [0., 0., 0.20], 0.0, 0.20)
    drone_client.move(0.0, 0.0, 0.20, 0.0, 1.0)
    
    return None

# want gohome at current z whatever it is, and maybe a from wherever to smooth flight
def goHome(drone_client, z = 0.5):
    drone_client.move(0.0, 0.0, z, 0.0, 3)

    return None