###################################
# IMPORTS

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = HERE if os.path.exists(os.path.join(HERE, 'grid.py')) else os.path.dirname(HERE)
sys.path.insert(0, ROOT)

data_dir = os.path.join(ROOT, 'data')

import json
import time
from ae483.clients import QualisysClient
from tools.myclients import MyCrazyflieClient

import crops

os.makedirs(data_dir, exist_ok=True)

data_filename = 'm2t12.json'
griddata_filename = 'm2t12_griddata.json'
data_path = os.path.join(data_dir, data_filename)
griddata_path = os.path.join(data_dir, griddata_filename)

###################################
# PARAMETERS

uri = 'radio://0/55/2M/E7E7E7E7E7'
marker_deck_name = 'marker_deck_50'
marker_deck_ids = [51, 52, 53, 54]

use_mocap = False

use_controller = True
use_observer = True


gains_filename = os.path.join(ROOT, 'gains.json') if use_controller else None

# Specify the variables you want to log at 100 Hz from the drone
variables = [
    # WHEN RUNNING DEFAULT CONTROLLER
    # State estimates (custom observer)
    'ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z',
    'ae483log.psi', 'ae483log.theta', 'ae483log.phi',
    'ae483log.v_x', 'ae483log.v_y', 'ae483log.v_z',

    # # State estimates (default observer)
    # 'stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z',
    # 'stateEstimate.yaw', 'stateEstimate.pitch', 'stateEstimate.roll',
    # 'stateEstimate.vx', 'stateEstimate.vy', 'stateEstimate.vz',

    # Measurements
    'ae483log.w_x', 'ae483log.w_y', 'ae483log.w_z',
    'ae483log.n_x', 'ae483log.n_y',
    'ae483log.r',
    'ae483log.a_z',

    # Desired position (custom controller)
    'ae483log.p_x_des', 'ae483log.p_y_des', 'ae483log.p_z_des',

    # # Desired position (default controller)
    # 'ctrltarget.x', 'ctrltarget.y', 'ctrltarget.z',

    # Motor power commands
    'ae483log.m_1', 'ae483log.m_2', 'ae483log.m_3', 'ae483log.m_4',

    # bat
    'pm.vbat', 'pm.state', 'pm.batteryLevel',

    # # true tower pos
    # 'trueposlog.tx0', 'trueposlog.ty0', 'trueposlog.tz0',
    # 'trueposlog.tx1', 'trueposlog.ty1', 'trueposlog.tz1',
    # 'trueposlog.tx2', 'trueposlog.ty2', 'trueposlog.tz2',
    # 'trueposlog.tx3', 'trueposlog.ty3', 'trueposlog.tz3',

    # distances
    'dlog.td0', 'dlog.td1', 'dlog.td2', 'dlog.td3',

    # crops
    'crop.height', 'crop.hold', 'crop.raw',
]

###################################
# FLIGHT CODE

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

mocap_client = None

try:
    drone_client.wait_until_ready()
    drone_client.set_gains(gains)
    # Create and start the client that will connect to the motion capture system
    if use_mocap:
        mocap_client = QualisysClient([{'name': marker_deck_name, 'callback': None}])

    crops.tolerance(drone_client)
    drone_client.activate_scan(True)
    drone_client.time_log('BENCH START')
 
    def latest(name):
        d = drone_client.data[name]['data']
        return d[-1] if d else float('nan')
 
    z_ref = 0.5          # cruise height [m], same as scan.Z
    # True:  water follows "as crop" (lift and lower the drone by hand)
    # False: water follows the firmware detection (hold still, slide crops under)
    lift_test = True
    print(f'\n{"time":>7} {"raw":>7} {"p_z":>7} {"r":>7} {"crop":>7} hold {"water":>6}  {"crop name":10s}'
          f' {"drop":>6}  as crop')
    last, tallest, t_start = None, 0.0, time.time()
    while True:
        h = latest('crop.height')
        raw = latest('crop.raw')
        if h != h or raw != raw:
            time.sleep(0.2)
            continue
        name = crops.identify(h)
        drop = z_ref - raw
        h_test = drop if lift_test else h        # the height the water logic uses
        name_test = crops.identify(h_test)
        print(f'{time.time() - t_start:7.1f} {raw:7.3f} {latest("ae483log.p_z"):7.3f} '
              f'{latest("ae483log.r"):7.3f} {h:7.3f} {latest("crop.hold"):4.0f}  {crops.WATER:6.3f}  {str(name):10s}'
              f' {drop:6.3f}  {crops.identify(drop)}')
 
        if last is not None and h != last:
            drone_client.time_log(f'EDGE {last:.3f} -> {h:.3f} m ({name})')
        last = h
 
        if name_test is not None:
            tallest = max(tallest, h_test)
        elif tallest > 0:
            found = crops.identify(tallest)
            if found in crops.CROPS:
                if crops.WATER < crops.CROPS[found]['water']:
                    crops.refill()
                    drone_client.time_log(f'REFILL, water {crops.WATER:.3f}')
                crops.use_water(found)
                drone_client.time_log(f'FOUND {found} (tallest {tallest:.3f} m), water left {crops.WATER:.3f}')
            else:
                drone_client.time_log(f'FOUND something {tallest:.3f} m tall ({found}): no water')
            tallest = 0.0
        time.sleep(0.2)
    # drone_client.arm()
    # crops.tolerance(drone_client)
    # drone_client.activate_scan(True)
    # drone_client.time_log('BENCH START')
 
    # def latest(name):
    #     d = drone_client.data[name]['data']
    #     return d[-1] if d else float('nan')
 
    # print(f'\n{"time":>7} {"raw":>7} {"p_z":>7} {"r":>7} {"crop":>7} hold {"water":>6}  crop name')
    # last, tallest, t_start = None, 0.0, time.time()
    # while True:
    #     h = latest('crop.height')
    #     if h != h:                           # NaN: nothing logged yet
    #         time.sleep(0.2)
    #         continue
    #     name = crops.identify(h)
    #     print(f'{time.time() - t_start:7.1f} {latest("crop.raw"):7.3f} {latest("ae483log.p_z"):7.3f} '
    #           f'{latest("ae483log.r"):7.3f} {h:7.3f} {latest("crop.hold"):4.0f}  {crops.WATER:6.3f}  {name}')
 
    #     if last is not None and h != last:
    #         drone_client.time_log(f'EDGE {last:.3f} -> {h:.3f} m ({name})')
    #     last = h
 
    #     if name is not None:
    #         tallest = max(tallest, h)
    #     elif tallest > 0:
    #         found = crops.identify(tallest)
    #         if found in crops.CROPS:
    #             if crops.WATER < crops.CROPS[found]['water']:
    #                 crops.refill()
    #                 drone_client.time_log(f'REFILL, water {crops.WATER:.3f}')
    #             crops.use_water(found)
    #             drone_client.time_log(f'FOUND {found} (tallest {tallest:.3f} m), water left {crops.WATER:.3f}')
    #         else:
    #             drone_client.time_log(f'FOUND something {tallest:.3f} m tall ({found}): no water')
    #         tallest = 0.0
    #     time.sleep(0.2)

    # # Pause after landing
    # drone_client.stop(1.0)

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
    data['gains'] = drone_client.gains
    data['gains_created'] = gains_created if drone_client.gains is not None else None
    data['use_controller'] = use_controller
    data['drone'] = drone_client.data
    data['mocap'] = mocap_client.data.get(marker_deck_name, {}) if use_mocap and mocap_client is not None else {}
    data['bodies'] = mocap_client.data if use_mocap and mocap_client is not None else {}
    data['events'] = drone_client.events


    # Write flight data to a file. We write to a temporary file first and then
    # rename it, which is an operation the operating system does all at once.
    # That way, if anything interrupts the writing, you are left with your
    # previous data file rather than with a half-written one that cannot be
    # read at all.

    # write to data folder for cleaner structure

    temporary_filename = data_path + '.partial'
    with open(temporary_filename, 'w') as outfile:
        json.dump(data, outfile, sort_keys=False)
    os.replace(temporary_filename, data_path)
    print(f'Wrote flight data to {data_path}')


    # uv run ae483-flash "radio://0/25/2M/E7E7E7E7E7" --brushless
    # uv run ae483-reboot "radio://0/25/2M/E7E7E7E7E7"
