# 483-TowerAgDrone

# Requirements
483

# Use

Setup: drone on the tape mark OFFSET m out from edge AB, centeredish, +x pointing A -> B.

    D ---- C
    |      |        
    A ---- B
        x

Initial position at x about 24in away

corners come out with A = (0, 0), B on +x
survey.py: survey flight, then solve for the anchor corners A, B, C, D.


# TODO

Add warning for not square enough
(^* Make legal for rectangles too if detected as rectangleish shape)

Z ranger tolerance +- addition of block height rather than injection 


Make it so it logs during survey and then lands and does computer does the corner calcs before taking off again. 

Live updating on HUD
- _logData
- move function timeout
- append to thing for matplotlib

Changing/Sending XYZ of corners to the crazyflie software? for having our true position?(or actually just do by hand and to then compare the calcs against that true position)

