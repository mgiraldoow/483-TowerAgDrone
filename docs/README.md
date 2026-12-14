# 483-TowerAgDrone

## Requirements
ae483: numpy, scipy, sympy, matplotlib, jupyter, cflib, cfclient, qtm-rt 

Additional:
pandas

use pip install pandas

## Usage

Setup: drone on the takeoff mark and roughly centered on AD, with its +x (front) pointing A -> B, into the field. Tower IDs must match the corners:
0 = A, 1 = B, 2 = C, 3 = D.

Field
+x, A-B (into the field)
+y, D-A (the drone's left)

    B ---- C
    |      |
    A ---- D
        |  <- about 24 in
        x  <- takeoff


Set FLIGHT at the top of flight.py to a file in `flights/` and run `flight.py`. Each flight is a
fly(drone_client, results) function that runs inside flight.py's try; flight.py connects, sends
the gains, and saves everything (plus whatever the flight put in results) to `data/FLIGHT_HHMMSS.json`.
 

If using the tower position verification, adjust `set_truepos.yaml` as needed and upload using cfclient software.

uv run cfclient -> 

Top bar -> View -> Tabs -> Loco Positioning -> 

Loco Positioning Tab -> (Anchor status) Configure positions -> Write to anchors

## Files and folders
 
### `/`

| File | Usage |
| - | - |
| `flight.py` | Select a flight from `flights/` (`FLIGHT`), radio channel, logged variables and gains, connects, and runs `fly()` and saves `data/FLIGHT_HHMMSS.json`|
| `survey.py` | Survey of the field from the tower ranges. `SurveyFlight` flies set path from estimate. `SurveyRanges`uses the ranges only. `Survey` uses the ranges and position estimate. Returns corners A, B, C, D in the takeoff frame and checks for misfit.|
| `grid.py` | From the corners creates the 3 x N cell grid from the side lengths. Made the grids in `data/` and `results/current_grid.png`. |
| `scan.py` | Has scan, detect and water. Per cell corner to corner zigzag or sweeping, live crop detection from `crop.height`. Water flight with refill logic. |
| `crops.py` | Crop table with height and water qty, `identify()` by height, the water tank.|
| `hud.py` | Display in its own process, includes field, grid, live position, planned path, found crops, water bar, and Start/Stop. |
| `gains.json` | Controller gains|
| `set_truepos.yaml` | Tower positions to load into the anchors with cfclient. |
| `FlightAnalysis.ipynb` | Survey, tracking and crop test analysis of the `trueflight` and `scantestflightnohud` logs. Needs pandas. |
| `.gitignore` | Ignores caches, `.vscode/` and `breaking/`, which was folder of WIP code to avoid committing. |
 
### `flights/`
 
Flight files to write and then run with `flight.py`. Uses `fly(drone_client, results)`. The data is now named after the flight, but some logs in `data/` were older and saved before change.
 
| File | Usage |
| - | - |
| `trueflight.py` | Survey, scan, water. |
| `trueflightnohud.py` | Same without the HUD. |
| `surveytestflightnohud.py` | Survey only, then solves with both `SurveyRanges` and `Survey`. |
| `scantestflightnohud.py` | Scan and water test on a 1 m straight line over a thin strip field. |
| `hovertest.py` | Take off, hold 10 s over the mark, land. |
| `flightobstest.py` | Three 0.5 m squares, added logs the integral error. |
| `telemetry.py` | Live table of position, attitude, tower ranges and battery, plus the tower positions. |
| `__init__.py` | Makes `flights` importable. |
 
### `tools/`
 
| File | Usage |
| - | - |
| `myclients.py` | Misc functions used in flights and some root files. |
| `brushed/controller_ae483.c` | Base firmware with custom observer with the added crop height detection, tower ranges, and setting anchor positions. |
| `brushless/controller_ae483.c` | Same but for brushless drone. |
| `__init__.py` | Makes `tools` importable. |
 
### `docs/`
 
| File | Usage |
| - | - |
| `README.md` | This file. |
| `Milestone1.md`, `Milestone2.md`, `Milestone3.md` | Milestone goals and how each was shown. |
 
### `hardware/`

Images and the CAD files for the towers. NOTE: Some of the tolerances are off, double check and adjust on SLDPRT before printing. 
 
| File | Usage |
| - | - |
| `cad/483_Tower_Assy.SLDASM` | CAD assembly of a tower. |
| `cad/483_LPSNode_Assy.SLDASM` | CAD assembly of the LPS node and its case. |
| `cad/Parts/` | Part files for both assemblies (printed parts, PVC, hardware, node, battery). |
| `images/` | Pictures of the towers, node case, crops and full setup. |
 
### `results/`
 
| File | Usage |
| - | - |
| `RMS_Tests.ipynb` | RMSE of estimate vs setpoint: default and custom, mu_max, and a flight view of `trueflightnohud_1`. |
| `plots.ipynb` | Draws the grid and plots position, attitude, motors and battery. |
| `current_grid.png` | Grid and numbered cell order from `plots.ipynb`. |
| `readme_tables.ipynb` | Turns the tables in this README into LaTeX tables for the report. |
| `readme_tables.tex` | Output of `readme_tables.ipynb`. |
 
### `legacy/`
 
Misc old scripts for Milestones for example, removed from submission but are in Git for referal. Do not run since imports have all been moved around.
 
### `data/`
 
Flight logs are JSON from `flight.py` or older flights and legacy scripts: `drone`, `mocap`, `gains`, `events`, `time_log` and individual flight results such as `corners_surveyed`, `corners_true`, `grid`, `crops`. `griddata.json`.

| File | Usage |
| - | - |
| `video/` | Videos of test flights: `croptest.MOV`, `scanflighttest.MOV`, `trueflighttestA.MOV`, `trueflighttestB.MOV`. |