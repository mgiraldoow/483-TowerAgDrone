add_variables = ['ae483log.e_x', 'ae483log.e_y', 'ae483log.e_z']


num_squares = 3

def fly(drone_client, results):
    drone_client.arm()
    drone_client.stop(2.0)

    # drone_client.move(0.0, 0.0, 0.35, 0.0, 2.0)
    # drone_client.move(0.0, 0.0, 0.20, 0.0, 2.0)

    # # Graceful takeoff
    # drone_client.move(0.0, 0.0, 0.20, 0.0, 1.0)
    # drone_client.move(0.0, 0.0, 0.35, 0.0, 1.0)
    # drone_client.move(0.0, 0.0, 0.50, 0.0, 1.0)

    # # Hover for ten seconds
    # drone_client.move(0.0, 0.0, 0.50, 0.0, 10.0)

    # # Graceful landing
    # drone_client.move(0.0, 0.0, 0.50, 0.0, 1.0)
    # drone_client.move(0.0, 0.0, 0.35, 0.0, 1.0)
    # drone_client.move(0.0, 0.0, 0.20, 0.0, 1.0)

    # Graceful takeoff
    drone_client.move(0.0, 0.0, 0.2, 0.0, 1.0)
    drone_client.move_smooth([0., 0., 0.2], [0., 0., 0.5], 0.0, 0.20)
    drone_client.move(0.0, 0.0, 0.5, 0.0, 1.0)

    # Move in a square num_squares times (with a pause at each corner)
    for i in range(num_squares):
        drone_client.move_smooth([0.0, 0.0, 0.5], [0.5, 0.0, 0.5], 0.0, 0.20)
        drone_client.move(0.5, 0.0, 0.5, 0.0, 1.0)
        drone_client.move_smooth([0.5, 0.0, 0.5], [0.5, 0.5, 0.5], 0.0, 0.20)
        drone_client.move(0.5, 0.5, 0.5, 0.0, 1.0)
        drone_client.move_smooth([0.5, 0.5, 0.5], [0.0, 0.5, 0.5], 0.0, 0.20)
        drone_client.move(0.0, 0.5, 0.5, 0.0, 1.0)
        drone_client.move_smooth([0.0, 0.5, 0.5], [0.0, 0.0, 0.5], 0.0, 0.20)
        drone_client.move(0.0, 0.0, 0.5, 0.0, 1.0)

    # Graceful landing
    drone_client.move_smooth([0., 0., 0.50], [0., 0., 0.20], 0.0, 0.20)
    drone_client.move(0.0, 0.0, 0.20, 0.0, 1.0)

    # Pause after landing
    drone_client.stop(1.0)
