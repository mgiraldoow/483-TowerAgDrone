import json
import sys

import numpy as np
from scipy.optimize import least_squares

TOWERS = [[f'trueposlog.t{ax}{i}' for ax in 'xyz'] for i in range(4)]

def towersTrue(drone_client):
    # latest [x, y, z] for each tower in list for truth reference and m2survey
    return [[drone_client.data[n]['data'][-1] for n in tower] for tower in TOWERS]

def M2Survey(drone_client):
    c_A, c_B, c_C, c_D = towersTrue(drone_client)
    return c_A, c_B, c_C, c_D



    