# Milestone 2

## MILESTONE FOR NOVEMBER 7

### Between Oct. 23 and Nov. 6 the team will implement:
### 1) Detect crop height; moving our controller/observer to use the z accelerometer estimate of the drone, to then use the z ranger to determine block heights.
    Shown with crops.py
  
### 2) Water resource meter; added feature of “water tank” to print out current value in flight in console after go-to console log, and auto-decrease during scanning portion.
    Shown in crops.py

### 3) Improve controller/observer; achieve RMS accuracy of mu_max < 1.5 of default controller/observer during test GridFlight.
    RMS table below, and in \results

| GridFlight | RMSE in $p_x$ | RMSE in $p_y$ | RMSE in $p_z$ | RMSE in $\psi$ | RMSE in $\theta$ | RMSE in $\phi$ |
| :--: | :--: | :--: | :--: | :--: | :--: | :--: |
| BENCHMARK | 0.016 | 0.023 | 0.041 | 0.056 | 0.016 | 0.021 |
| CUSTOM | 0.030 | 0.039 | 0.053 | 0.017 | 0.012 | 0.009 |

### 4) Use 4 anchor data; create a grid for plotting using a calibrated field of 4 placed anchors.
    Demonstration in checkoff meeting, grid from grid.py

### 5) Make 1 tower; Print all mounts and components designed, purchase sand + PVC and assemble in full. 
    Shown physically in checkoff meeting