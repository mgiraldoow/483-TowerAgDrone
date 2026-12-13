###################################
# IMPORTS

import importlib
import json
import os
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from ae483.clients import QualisysClient
from tools.myclients import MyCrazyflieClient


###################################
# PARAMETERS

# which file in flights/ to fly
FLIGHT = 'trueflight'

# Specify the uri, market deck, and mocap IDs of the drone to which you want to connect
uri = 'radio://0/55/2M/E7E7E7E7E7'
marker_deck_name = 'marker_deck_50'
marker_deck_ids = [51, 52, 53, 54]

# uri = 'radio://0/25/2M/E7E7E7E7E7'
# marker_deck_name = 'marker_deck_20'
# marker_deck_ids = [21, 22, 23, 24]


use_mocap = False

use_controller = True
use_observer = True

# Specify the name of the file in which to save flight data
data_dir = os.path.join(ROOT, 'data')
data_filename = f'{FLIGHT}_{time.strftime("%H%M%S")}.json'


gains_filename = os.path.join(ROOT, 'gains.json') if use_controller else None

# Specify the variables you want to log at 100 Hz from the drone
# a flight can add more with its own add_variables list
variables = [
    # State estimates (custom observer)
    'ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z',
    'ae483log.psi', 'ae483log.theta', 'ae483log.phi',
    'ae483log.v_x', 'ae483log.v_y', 'ae483log.v_z',

    # State estimates (default observer)
    'stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z',
    'stateEstimate.yaw', 'stateEstimate.pitch', 'stateEstimate.roll',
    'stateEstimate.vx', 'stateEstimate.vy', 'stateEstimate.vz',

    # Measurements
    'ae483log.w_x', 'ae483log.w_y', 'ae483log.w_z',
    'ae483log.n_x', 'ae483log.n_y',
    'ae483log.r',
    'ae483log.a_z',

    # Desired position (custom controller)
    'ae483log.p_x_des', 'ae483log.p_y_des', 'ae483log.p_z_des',

    # Desired position (default controller)
    'ctrltarget.x', 'ctrltarget.y', 'ctrltarget.z',

    # Motor power commands
    'ae483log.m_1', 'ae483log.m_2', 'ae483log.m_3', 'ae483log.m_4',

    # bat
    'pm.vbat', 'pm.state', 'pm.batteryLevel',

    # distances
    'dlog.td0', 'dlog.td1', 'dlog.td2', 'dlog.td3',

    # crops
    'crop.height', 'crop.hold', 'crop.raw',
]

###################################
# FLIGHT CODE

# the flight to run, loaded here so a typo in FLIGHT fails to save time
flight = importlib.import_module(f'flights.{FLIGHT}')
variables += getattr(flight, 'EXTRA_VARIABLES', [])
os.makedirs(data_dir, exist_ok=True)

# Read control gains, if this flight uses a custom controller. The date is
# printed so that you notice if you are about to fly with gains from an
# earlier design that you forgot to export.
gains = None
gains_created = None
if gains_filename is not None:
    with open(gains_filename, 'r') as f:
        gains_file = json.load(f)
    gains = gains_file['gains']
    gains_created = gains_file['created']
    print(f'Using {len(gains)} gains from {gains_filename}, written {gains_created}')

# Create and start the client that will connect to the drone
drone_client = MyCrazyflieClient(
    uri,
    use_controller=use_controller,
    use_observer=use_observer,
    marker_deck_ids=marker_deck_ids if use_mocap else None,
    variables=variables,
)

# Create this now so that it always exists, even if we never get far enough to
# connect to the motion capture system
mocap_client = None

# filled in by the flight as it goes (grid, crops, ...), so it is saved even if
# the flight stops partway
results = {}

# Everything from here until "finally" is what happens during your flight. If
# anything goes wrong - including if you press Ctrl-C - the code in the
# "finally" block still runs, stopping the motors, disarming the drone, and
# disconnecting.
try:
    # Wait until the client is fully connected to the drone and until the state
    # estimate has had time to converge
    drone_client.wait_until_ready()

    # Send the control gains to the drone and confirm they arrived
    drone_client.set_gains(gains)

    # Create and start the client that will connect to the motion capture system
    if use_mocap:
        mocap_client = QualisysClient([{'name': marker_deck_name, 'callback': None}])

    # from flights/<FLIGHT>.py
    flight.fly(drone_client, results)

except KeyboardInterrupt:
    print('\nInterrupted - stopping the motors and saving whatever data were collected.')

finally:
    # Stop the motors, disarm, and disconnect from the drone. Each step is
    # guarded so that a failure in one of them cannot prevent the others - and,
    # in particular, cannot prevent your flight data from being saved.
    try:
        drone_client.close()
    except Exception as e:
        print(f'Error while closing the connection to the drone: {e}')

    # Disconnect from the motion capture system
    if mocap_client is not None:
        try:
            mocap_client.close()
        except Exception as e:
            print(f'Error while closing the connection to the motion capture system: {e}')

    # Assemble flight data from both clients. The gains are saved along with the
    # data, so that every flight says for itself which controller flew it.
    data = {}
    data['flight'] = FLIGHT
    data['gains'] = drone_client.gains
    data['gains_created'] = gains_created if drone_client.gains is not None else None
    data['use_controller'] = use_controller
    data['drone'] = drone_client.data
    data['mocap'] = mocap_client.data.get(marker_deck_name, {}) if use_mocap and mocap_client is not None else {}
    data['bodies'] = mocap_client.data if use_mocap and mocap_client is not None else {}
    data['events'] = drone_client.events
    # whatever the flight recorded (grid, crops, corners, ...)
    data.update(results)

    # Write flight data to a file. We write to a temporary file first and then
    # rename it, which is an operation the operating system does all at once.
    # That way, if anything interrupts the writing, you are left with your
    # previous data file rather than with a half-written one that cannot be
    # read at all.
    data_path = os.path.join(data_dir, data_filename)
    temporary_filename = data_path + '.partial'
    with open(temporary_filename, 'w') as outfile:
        json.dump(data, outfile, sort_keys=False)
    os.replace(temporary_filename, data_path)
    print(f'Wrote flight data to {data_path}')


    # usbipd attach -w -i 1915:7777 --auto-attach
    # uv run ae483-flash "radio://0/55/2M/E7E7E7E7E7"
    # uv run ae483-reboot "radio://0/55/2M/E7E7E7E7E7"


    # uv run ae483-flash "radio://0/25/2M/E7E7E7E7E7" --brushless
    # uv run ae483-reboot "radio://0/25/2M/E7E7E7E7E7"

    # uv run cfclient