# Milestone 3

## MILESTONE FOR NOVEMBER 20

### Between Nov. 6 and Nov. 20 the team will implement:
### 1) Improve controller/observer; for full flight, achieve RMS accuracy of mu_max < 1 of previous RMS gains from grid flight.
    RMS table below, and in \results

| TrueFlight | RMSE in $p_x$ | RMSE in $p_y$ | RMSE in $p_z$ | RMSE in $\psi$ | RMSE in $\theta$ | RMSE in $\phi$ |
| :--: | :--: | :--: | :--: | :--: | :--: | :--: |
| PREVIOUS | 0.064 | 0.086 | 0.014 | 0.055 | 0.012 | 0.010 |
| CURRENT | 0.030 | 0.039 | 0.010 | 0.017 | 0.012 | 0.009 |
  
$\mu_{max}$: 1.0

### 2) Reduce flight time; make sure to achieve full flight within 60-120 sec. 
    Shown in m3results.ipynb

### 3) Crops with refueling; add drone “bob up/down” to indicate watering, and decrease water level from water resource accordingly. If it is determined that water is too low to water a crop, go to home and “refuel” and return and continue flight.
    Demonstration in checkoff meeting, trueflight.py, crops.py, and scan.py 

### 4) Add a HUD; create a heads-up display that displays the drone position, and position in the grid, the plant in the current scanned cell, and the current water level onboard.
    HUD screenshot in \results + demo for 5)

### 5) Full demo; execute the full flight, with the drone flying the grid, determining the crops within the field, watering correctly, and outputting position data, crop data, and water level data to HUD 
    Demonstration in checkoff meeting