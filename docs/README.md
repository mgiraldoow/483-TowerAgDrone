# 483-TowerAgDrone

# Requirements
483

# Use

Setup: drone on the takeoff mark and roughly centered on AD, with its +x (front) pointing A -> B, into the field. Tower IDs must match the corners:
0 = A, 1 = B, 2 = C, 3 = D.

Field
+x, A-B (into the field)
+y, D-A (the drone's left)

    B ---- C
    |      |
    A ---- D
        |  <- about 24 in
        x  <- takeoff


Set FLIGHT at the top of flight.py to a file in flights/ and run flight.py. Each flight is a
fly(drone_client, results) function that runs inside flight.py's try; flight.py connects, sends
the gains, and saves everything (plus whatever the flight put in results) to data/FLIGHT_HHMMSS.json.