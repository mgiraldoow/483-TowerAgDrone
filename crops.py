import numpy as np


# resource meter
WATER = 1.0

# 4x4x2 blocks
block_height = 2.0*0.3048 # in to m

water_base = 0.2
# Params
CROPS = {
    "Cotton": {
        "water": 1*water_base,
        "height": 2*block_height
    },
    "Corn": {
        "water": 0.425*water_base,
        "height": 4*block_height
    },
    "Cabbage": {
        "water": 0.650*water_base,
        "height": 1*block_height
    }
}

def identify(measured_height):
    # closest crop by height
    return min(CROPS, key=lambda name: abs(CROPS[name]["height"] - measured_height))


