# Crop height system; determining if we can/does it make sense to have multiple crops identifiable by height,
#  what exactly will be used to represent the crop and be the change in height, 
# creating a parameter list of potential crops and “watering” height. 
# Determine how this will be arranged and establish a configuration that is repeatable and easy to set up.

import numpy as np

# Params
crop = {
    "cotton": {
        "water": 1,
        "height": 0.5
    },
    "corn": {
        "water": 0.425,
        "height": 1
    },
    "cabbage": {
        "water": 0.650,
        "height": 0.25
    }
}
