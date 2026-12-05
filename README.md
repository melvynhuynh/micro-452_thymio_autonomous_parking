# Thymio autonomous parking

MICRO-452 project. A camera above a parking lot finds the cars, the Thymio and a red target. The Thymio plans a path to the target, drives it, and avoids obstacles added on the way.

**Status: final version.** The full explanation, measurements and results are in `report.ipynb`.

How we worked: each of us owned one file and wrote a few functions in it. The names of these functions, what they receive and what they give back are fixed below. Until someone's block was ready, the others used a fake version of it (a stub).

## The parking lot

- One A0 sheet (118.9 × 84.1 cm), landscape, printed from `print/parking_lot_A0.pdf`: a lot of **5 × 4 cells**, 100 × 80 cm, centred on the sheet.
- **Camera** fixed above, looking down, with the whole black border in the picture. It is placed so that the bottom of the lot is at the **bottom of the image**. It does not need to be perfectly straight, vision straightens the image with the four corners, but it must not be turned around: the corner at the bottom left of the image is the origin.
- Grid of **20 cm × 20 cm cells**, printed as thin blue lines.
- **Black band, 2 cm wide,** around the lot: the Thymio must never cross it. Its inside edge is the edge of the lot.
- **Cars** are black 3D boxes: black so the camera sees them, 3D so the Thymio's sensors see them. 15 × 15 cm, 6 cm high: smaller than a cell to leave room to turn. Pattern to print, cut and fold: `print/car_box_A3.pdf`, one A3 sheet per car.
- **Target** is a red square of paper, 10 × 10 cm: `print/target_A4.pdf`.
- **Thymio** carries a marker on its top: a coloured rectangle, long side along the driving direction, with a small dot of another colour at the **front** end. The rectangle gives the position, the dot gives the heading. The two colours must be none of black (cars, border), red (target), blue (lines) or white (paper). Green rectangle 8 × 3 cm, its centre right above the wheel axis; magenta dot 3 cm wide, apart from it, 3 mm in front of its front edge (it overhangs the Thymio's nose by about 2 cm). Six to cut out in `print/marker_A4.pdf`.
- **Added obstacle** must not be black, so that the camera does not take it for a car and only the sensors detect it. White or of one colour works best: the proximity sensors depend on the colour.
- Any free cell can be driven through, aisle or empty bay.

## Files

What you open most is at the root. All the code is in one folder, `src/`, with one file per block. No classes.

```
README.md                this page
report.ipynb             the report: one section per block, then the full run
main.py                  runs the full demo
requirements.txt         numpy, opencv-python, matplotlib, tdmclient
src/
    common.py            shared constants, two helper functions, the shared example
    stubs.py             fake version of every block
    vision.py            Joshua
    localization.py      Joshua     (the filter)
    global_nav.py        Melvyn
    visualization.py     Melvyn
    motion.py            Antoine
    robot.py             Antoine    (link with the Thymio)
    local_nav.py         Laurent
tests/                   measurements, simulations and checks, run from the root with python -m tests.<name>
    bench_global_nav.py  the four searches of global navigation on 500 random lots (report 4.2)
    calibrate.py         measures THYMIO_TO_MS and WHEEL_BASE on the real Thymio
    camera_noise.py      measures the camera noise R of the filter
    test_go_to.py        go_to on a few poses, by hand
    sim_go_to.py         go_to on a simulated robot (odometry.py)
    test_main.py         main.py and its states, without robot and camera (fake_world.py)
    sweep_avoid.py       where the robot gets past a box, in simulation
    thymio_check.py      guided check of robot.py on the real Thymio
    thymio_drive.py      go_to on the real Thymio, without the camera
    thymio_main.py       main.py on the real Thymio, without the camera
data/                    recordings and images used by the report (see data/README.md)
tools/                   small helper programs, run from the root with python -m tools.<name>
    make_print_pdfs.py   draws every PDF of print/ from the sizes in common.py
    make_test_lot.py     draws a fake camera image of a lot, to test vision
    camera_test.py       shows the camera image, press c to save one
    camera_timing.py     how long one camera read takes
    report_figures.py    figures of the report
print/                   what we print, always at 100 % (each sheet has a 10 cm bar to check)
    parking_lot_A0.pdf   the empty lot, one A0 sheet
    test_map_A0.pdf      the lot with the shared example printed on it: cars, Thymio, target
    car_box_A3.pdf       pattern of one car box
    car_top_A4.pdf       flat black car tops
    target_A4.pdf        the red target
    marker_A4.pdf        markers for the top of the Thymio
    calibration_straight_A4.pdf   ruler to measure THYMIO_TO_MS
    calibration_spin_A4.pdf       dial and pointer to measure WHEEL_BASE
```

The notebook holds the explanations, the measurements and the plots. The code stays in `src/`; the notebook and `main.py` import it the same way:

```python
from src import common, vision, global_nav
```

Always start the notebook and `main.py` from the root of the repository, so that this import works.

To get started, install the libraries, then run the demo:

```bash
pip install -r requirements.txt
```

```bash
python main.py
```
And for the notebook:

```bash
jupyter notebook report.ipynb
```

`main.py` needs Windows, the USB camera as camera 1 (camera 0 is the laptop webcam) with the whole black border in the picture, and Thymio Suite open with the Thymio connected. Stop it with Ctrl+C. Without the robot or the camera, see *Working alone with stubs* below. Every cell of the notebook runs without them, except the full run (section 8).

## Conventions

- **Units:** metres, radians, seconds. Wheel speeds are in Thymio units (about −500 to 500).
- **Bottom of the lot:** the side at the bottom of the camera image (y = 0). Stand on that side and look at the lot: this is the view of every drawing in this README, and of the camera image.
- **Frame:** origin at the bottom-left inside corner of the black border. The x axis runs along the bottom edge, to the right. The y axis runs along the left edge, up.
- **Heading:** `theta` is the angle between the x axis and the direction the robot faces. `theta = 0` points along +x, positive counter-clockwise, between −π and π.
- **Robot position:** the middle of the wheel axis, not the centre of the marker. Vision makes the correction if the marker is not right above it.
- **Not visible:** `None`. Never an old value, never `(0, 0)`.

Positions are real distances in metres, not a 0-to-1 scale and not cell numbers. `0.10` means 10 cm. On our lot of 5 × 4 cells, x goes from 0 to 1.00 and y from 0 to 0.80:

```
y (m)
0.80 ┌─────┬─────┬─────┬─────┬─────┐
     │     │     │     │     │ car │  row 0
0.60 ├─────┼─────┼─────┼─────┼─────┤
     │     │     │ car │     │GOAL │  row 1
0.40 ├─────┼─────┼─────┼─────┼─────┤
     │ car │     │ car │     │ car │  row 2
0.20 ├─────┼─────┼─────┼─────┼─────┤
     │ROBOT│     │     │     │     │  row 3
0.00 └─────┴─────┴─────┴─────┴─────┘
     0    0.20  0.40  0.60  0.80  1.00   x (m)
```

- The robot is at `(0.10, 0.10)`: the centre of the bottom-left cell, 10 cm from the left edge and 10 cm from the bottom.
- The goal is at `(0.90, 0.50)`: the centre of the cell in row 1, column 4.
- A pose has a third number, the heading: `0.0` faces right, about `1.57` (π/2) faces the top of the lot.

The four headings to remember:

| The robot faces | `theta` |
|---|---|
| right (+x) | `0` |
| the top of the lot (+y) | π/2 ≈ `1.57` |
| left (−x) | π ≈ `3.14` |
| the bottom of the lot (−y) | −π/2 ≈ `−1.57` |

Turning left makes `theta` grow, turning right makes it shrink.

How the heading is measured: it is the direction from the centre of the rectangle to the dot, `theta = atan2(y_dot - y_centre, x_dot - x_centre)`, with both points **already in metres**. Not in pixels: in an image the row number grows downwards, which flips the sign of the angle.

Quick test for vision: put the Thymio in the bottom-left cell facing right, `cam_pose` must be close to `(0.10, 0.10, 0.0)`. Turn it by hand to face the top of the lot: the third number must go to about `1.57`, not `−1.57`.

The grid is in cells because cars fill cells. Positions are in metres because the robot is almost never exactly at the centre of a cell, and the controller and the filter need to know by how much.

Shared constants in `src/common.py`:

| Constant | Meaning | Value |
|---|---|---|
| `CELL` | side of a cell, in m | `0.20` |
| `ROWS`, `COLS` | size of the grid | `4`, `5` |
| `THYMIO_TO_MS` | m/s per Thymio speed unit | `0.000299` (measured) |
| `WHEEL_BASE` | distance between the wheels, in m | `0.0964` (measured) |
| `WAYPOINT_TOL` | distance at which a waypoint counts as reached, in m | `0.02` |

Nobody converts between cells and metres by hand. `common.py` has the only two functions that do it:

```python
def cell_to_xy(row, col):    # centre of the cell, in metres
    return (col + 0.5) * CELL, (ROWS - row - 0.5) * CELL

def xy_to_cell(x, y):        # cell containing the point
    return ROWS - 1 - int(y // CELL), int(x // CELL)
```

## Data passed between blocks

Only plain Python values: tuples, lists and NumPy arrays.

| Name | Format | Example |
|---|---|---|
| `grid` | NumPy array, `ROWS × COLS`. `0` = free, `1` = car. `grid[row, col]`, row 0 at the top | see below |
| `cam_pose` | `(x, y, theta)`: the robot as seen by the camera | `(0.10, 0.10, 0.0)` |
| `pose` | `(x, y, theta)`: best estimate of where the robot is | `(0.10, 0.10, 0.0)` |
| `goal` | `(x, y)`: centre of the red paper | `(0.90, 0.50)` |
| `path` | list of `(x, y)` waypoints, in driving order | see below |
| `prox` | list of 7 numbers: horizontal proximity sensors | `[0, 0, 0, 0, 0, 0, 0]` |
| `ground` | list of 2 numbers: ground sensors, left then right | `[900, 900]` |
| `wheel_speeds` | `(left, right)`: speeds measured by the Thymio | `(100, 100)` |
| `cov` | 3 × 3 NumPy array: uncertainty of `pose` | `None` until the robot has been seen |

Rules that go with them:

- **`grid`**: a cell is `1` as soon as a box covers a real part of it; a box across two cells marks both. The robot and the red paper never produce a `1`. `None` when the camera is hidden.
- **`cam_pose`**: `None` when the marker is not found.
- **`goal`**: `None` when the red paper is not found, for example when the robot is on it.
- **`pose`**: `None` when the position is unknown; the robot then stops.
- **`path`**: does not contain the start. Waypoints are cell centres, except the last one, which is the exact goal. An empty list `[]` means no path.
- **`prox`**: Thymio order: front left, front centre-left, front centre, front centre-right, front right, back left, back right. `0` = nothing, larger = closer.
- **`ground`**: high on white paper, low on the black border.

## Functions of each block

Each file exposes exactly these functions. What happens inside is the owner's business.

| File | Function | Gives back |
|---|---|---|
| `vision.py` | `read_frame()` | the camera image, or `None` |
| `vision.py` | `detect(frame)` | `grid, cam_pose, goal` |
| `vision.py` | `to_pixels(x, y)` | `(u, v)`: the same point in the camera image, or `None` |
| `localization.py` | `update(cam_pose, wheel_speeds, dt)` | `pose, cov` |
| `global_nav.py` | `plan(grid, pose, goal)` | `path` |
| `motion.py` | `go_to(waypoint, pose)` | `left, right, reached` |
| `robot.py` | `connect()` | nothing |
| `robot.py` | `read()` | `prox, ground, wheel_speeds` |
| `robot.py` | `set_speed(left, right)` | nothing |
| `local_nav.py` | `avoid(prox, ground, threshold)` | `None`, or `(left, right)` |
| `visualization.py` | `show(frame, grid, goal, path, cam_pose, pose, cov)` | nothing; refreshes the display |

- **`detect`**: if `frame` is `None`, it gives back `None, None, None`.
- **`to_pixels`**: turns a position in metres into a pixel of the camera image (`u` = column, `v` = row), so that the display can draw on the image. `None` as long as the lot has never been seen.
- **`update`**: `dt` is the time since the last call, in seconds. An extended Kalman filter that predicts with `wheel_speeds` and corrects with `cam_pose` when it is not `None`.
- **`plan`**: gives back `[]` if the robot or the goal is outside the lot or on a car, or if no path exists.
- **`go_to`**: `left` and `right` are wheel speeds; `reached` is `True` when the robot is within `WAYPOINT_TOL` of the waypoint.
- **`avoid`**: `threshold` sets the sensor detection threshold.
  `None` means nothing is in the way. Wheel speeds mean local
  navigation takes over. On the black border it gives back `(0, 0)`.
  The main loop always passes `FOLLOW_THRESHOLD`; `PARKING_THRESHOLD`
  is calibrated but not used. It keeps a variable in its file
  between two calls, so that it does not give back `None` the
  instant the sensors lose an obstacle that is still beside the robot.
- **`show`**: draws over the camera image `frame`, not on a separate graph: grid, target, path, camera pose, filtered pose and its uncertainty `cov`. `frame` and `cov` can be `None`.

## How the blocks run together

```mermaid
flowchart LR
    C[Camera] --> V[vision]
    V -->|grid, goal| G[global_nav]
    V -->|cam_pose| L[localization]
    R[robot] -->|wheel_speeds| L
    L -->|pose| G
    L -->|pose| M[motion]
    G -->|path| M
    R -->|prox, ground| N[local_nav]
    M -->|speeds| R
    N -->|override speeds| R
```

One turn of the main loop, about ten times per second:

```python
frame                      = vision.read_frame()
grid, cam_pose, goal       = vision.detect(frame)
prox, ground, wheel_speeds = robot.read()
pose, cov                  = localization.update(cam_pose, wheel_speeds, dt)
override = local_nav.avoid(prox, ground, local_nav.FOLLOW_THRESHOLD)

# the state decides what goes to robot.set_speed(...)
visualization.show(frame, grid, goal, path, cam_pose, pose, cov)
```

The main loop remembers the last `grid` and the last `goal` that were not `None`. It never does that for the position: **every block uses `pose`, never `cam_pose`**. That is the shared "current location", and it is why the filter can arrive last without anyone else changing code.

| State | What happens | Next |
|---|---|---|
| `PLAN` | Robot stopped; `global_nav.plan` | path found → `FOLLOW` |
| `FOLLOW` | `motion.go_to` a point 10 cm ahead of the robot on the path | `override` not `None` → `AVOID` · grid or goal changed, or robot far from the path → `PLAN` · last waypoint reached → `DONE` |
| `AVOID` | `local_nav` has the wheels and steers away from the obstacle | `override` is `None` again → `FOLLOW`, on the same path · 4 avoidances in a row without progress → `STUCK` |
| `STUCK` | Robot stopped | grid or goal changed → `PLAN` |
| `DONE` | Robot stopped on the target | goal moved → `PLAN` |

In every state, `pose` is `None` → stop.

### When an obstacle is added

Local navigation never plans a path. It takes the wheels while something is in the way, then gives them back, and the robot goes on along the same path:

1. **Local navigation** sees the obstacle with the sensors: `avoid` gives back wheel speeds instead of `None`.
2. **The main loop** goes to `AVOID` and sends these speeds to the wheels.
3. **Local navigation** steers away until the sensors are clear for 5 readings in a row, then gives back `None` again.
4. **The main loop** goes back to `FOLLOW`. For 25 cm, the robot follows a line parallel to the path, 5 cm to the side it turned to (up to 6 cm if it sees the box again), so that the box stays beside it. Then it comes back onto the path.
5. **After 4 avoidances in a row without progress**, the robot stops in `STUCK` until the grid or the goal changes.

So `local_nav.py` never sees the grid or the path, `global_nav.py` never sees the sensors, and `plan` does not change.

Why no new plan: the camera does not see the added obstacle, so a new plan on the camera grid would go through it again. Aiming at the line of the path, and not straight at the next waypoint, keeps the robot from cutting back into the box.

## Working alone with stubs

`stubs.py` has a fake version of every function above, with the same name and the same outputs. They give back the shared example from `common.py`:

```python
EXAMPLE_GRID = np.array([
    [0, 0, 0, 0, 1],
    [0, 0, 1, 0, 0],
    [1, 0, 1, 0, 1],
    [0, 0, 0, 0, 0],
])
EXAMPLE_POSE = (0.10, 0.10, 0.0)          # bottom-left cell, facing +x
EXAMPLE_GOAL = (0.90, 0.50)               # row 1, column 4
EXAMPLE_PATH = [(0.30, 0.10), (0.50, 0.10), (0.70, 0.10),
                (0.70, 0.30), (0.70, 0.50), (0.90, 0.50)]
```

1. On day one, every block file was a copy of its stub, so `main.py` already ran from start to end on fake data.
2. Each of us replaced the inside of our own functions. Names, inputs and outputs did not move.
3. When a real block was pushed, everybody else's code kept working unchanged.
4. To test without the camera or the robot later, swap one line: `from src import stubs as vision`.

## Possible extensions

Parking with a given final orientation, reverse parking, line-crossing correction, routes limited to aisles.
