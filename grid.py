import json
import sys
import numpy as np
import M1SurveyResults

ROWS, COLS = 3, 3

def point(corners, u, v):
    # fix weird placed corners
    A, B, C, D = corners[:, :2]
    return (1 - u) * (1 - v) * A + u * (1 - v) * B + u * v * C + (1 - u) * v * D

def cell_centers(corners, rows=ROWS, cols=COLS):
    # returns in order of flight test, bottom left to top left and shift over and snake
    out = []
    for col in range(cols):
        for row in (range(rows) if col % 2 == 0 else reversed(range(rows))):
            x, y = point(corners, (col + 0.5) / cols, (row + 0.5) / rows)
            out.append((row, col, x, y))
    return out


def Grid(corners, filename):
    data = {
        "rows": ROWS,
        "cols": COLS,
        "corners": np.asarray(corners).tolist(),
        "centers": [{"row": r, "col": c, "x": float(x), "y": float(y)}
                    for r, c, x, y in cell_centers(np.asarray(corners))],
    }
    with open(filename, "w") as f:
        json.dump(data, f, indent=2)
    return [[c["x"], c["y"]] for c in data["centers"]]


def GridFlight(drone_client, centers, z=0.5, speed=0.20, hover = 1.5, takeoff_xy=(0.0, 0.0)):
    start = [0.0, 0.0, z]
    for x, y in centers:
        end = [x - takeoff_xy[0], y - takeoff_xy[1], z]

        drone_client.move_smooth(start, end, 0.0, speed)
        drone_client.move(*end, 0.0, hover)
        start = end
    drone_client.move_smooth(start, [0.0, 0.0, z], 0.0, speed)


if __name__ == "__main__":
    corners = np.asarray(M1SurveyResults.M1Survey())
    for i, (row, col, x, y) in enumerate(cell_centers(corners), 1):
        print(f"{i}  r{row}c{col}  x={x:.3f}  y={y:.3f}")