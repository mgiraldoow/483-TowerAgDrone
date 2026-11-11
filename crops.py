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

def identify(measured_height):
    # closest crop by height
    return min(CROPS, key=lambda name: abs(CROPS[name]["height"] - measured_height))

def identify(measured_height, max_err=BLOCK_HEIGHT / 2):
    # closest crop by height
    if measured_height < BLOCK_HEIGHT / 2:
        return None
    name = min(CROPS, key=lambda n: abs(CROPS[n]["height"] - measured_height))
    if abs(CROPS[name]["height"] - measured_height) > max_err:
        return "unknown"
    return name

def tolerance(drone_client, tol = CROP_TOL):
    drone_client.cf.param.set_value('ae483par.crop_tol', tol)



def classify_cell(events):
    """
    Decide what is in ONE cell from the crop edges recorded while flying it.
 
    The zigzag crosses the same crop many times, so a single crop makes many
    edges (on, off, on, off, ...). Use all of them:
      - crop:   identify() of the median height of every "onto a crop" edge
      - center: average of every edge position onto or off that crop, which
                averages out the sensor seeing edges early in each direction
    Returns (name, center_xy). (None, None) if the cell is bare.
    """
    heights = [e["to"] for e in events if identify(e["to"]) is not None]
    if not heights:
        return None, None
    name = identify(float(np.median(heights)))
    pts = [e["p_onset"][:2] for e in events
           if identify(e["to"]) is not None or identify(e["from"]) is not None]
    center = np.mean(np.array(pts, dtype=float), axis=0) if pts else None
    return name, center
 
 
def use_water(name):
    """Take the water for one crop out of the tank."""
    global WATER
    if name in CROPS:
        WATER -= CROPS[name]["water"]
    return WATER
 
 
def refill():
    global WATER
    WATER = WATER_TANK
    return WATER
