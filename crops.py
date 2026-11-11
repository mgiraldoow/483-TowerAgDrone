import numpy as np


# resource meter
WATER_TANK = 1.0
WATER = WATER_TANK
CROP_TOL = 0.025
# 4x4x2 blocks
BLOCK_HEIGHT = 2.0*0.0254 # in to m

WATER_BASE = 0.2
# Params
CROPS = {
    "Cotton": {
        "water": 1*WATER_BASE,
        "height": 2*BLOCK_HEIGHT
    },
    "Corn": {
        "water": 0.425*WATER_BASE,
        "height": 4*BLOCK_HEIGHT
    },
    "Cabbage": {
        "water": 0.650*WATER_BASE,
        "height": 1*BLOCK_HEIGHT
    }
}

def max_water():
    # max water of a crop
    return max(c["water"] for c in CROPS.values())

def identify(measured_height, max_err = BLOCK_HEIGHT / 2):
    # closest crop by height
    if measured_height < BLOCK_HEIGHT / 2:
        return None
    tall_enough = [n for n in CROPS if CROPS[n]["height"] >= measured_height - max_err]
    if not tall_enough:
        return "unknown"
    return min(tall_enough, key=lambda n: CROPS[n]["height"])

def tolerance(drone_client, tol = CROP_TOL):
    drone_client.cf.param.set_value('ae483par.crop_tol', tol)
 
def use_water(name):
    # uses table of water usage for each crop
    global WATER
    if name in CROPS:
        WATER -= CROPS[name]["water"]
    return WATER 
 
def refill():
    global WATER
    WATER = WATER_TANK
    return WATER
