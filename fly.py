# helpers for flight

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


def Home(drone_client, x, y, z = 0.5, time = 3):
    # want gohome at current z whatever it is, and maybe a from wherever to smooth flight
    #drone_client.move(0.0, 0.0, z, 0.0, 3)
    drone_client.move_smooth([x, y, z], [0., 0., 0.50], 0.0, time)
    Land(drone_client, z)
    return None