"""Measure the camera noise (R of the filter). Owner: Joshua.

The robot stands still at known spots; at each, read many camera poses
and compare them with the true pose.

    python -m tests.camera_noise                  record
    python -m tests.camera_noise analyse <file>   print bias, jitter and R
"""

import csv
import sys
import time

import cv2
import numpy as np

from src import common, vision, localization

N_FRAMES = 100      # camera readings per pose
PERIOD = 0.1        # seconds between two readings
CORNER_MOVED = 4    # px: the camera is fixed, corners further apart are wrong
WINDOW = "Camera noise"
HEADER = ["label", "true_x", "true_y", "true_theta", "cam_x", "cam_y", "cam_theta",
          "corners_found", "tl_u", "tl_v", "tr_u", "tr_v", "br_u", "br_v", "bl_u", "bl_v"]

POSES = [
    ("r0c0_0", 0, 0, 0),
    ("r0c0_90", 0, 0, np.pi/2),
    ("r0c4_0", 0, 4, 0),
    ("r0c4_90", 0, 4, np.pi/2),
    ("r3c0_0", 3, 0, 0),
    ("r3c0_90", 3, 0, np.pi/2),
    ("r3c4_0", 3, 4, 0),
    ("r3c4_90", 3, 4, np.pi/2),
    ("r2c2_0", 2, 2, 0),
    ("r2c2_90", 2, 2, np.pi/2),
]       # part A

def show(frame, corners_found, pose, text):
    """Live view: the image, the detected corners with the grid, the robot.

    The blue grid comes from the detected corners only: if it lies on the
    printed grid, the corners are right.
    """
    if frame is None:
        img = np.full((480, 640, 3), 255, dtype=np.uint8)
    else:
        img = frame.copy()
    lines = [text]
    if vision.last_corners is not None and frame is not None:
        for c in range(common.COLS + 1):
            cv2.line(img, vision.to_pixels(c * common.CELL, 0),
                     vision.to_pixels(c * common.CELL, common.ROWS * common.CELL), (255, 120, 0), 1)
        for r in range(common.ROWS + 1):
            cv2.line(img, vision.to_pixels(0, r * common.CELL),
                     vision.to_pixels(common.COLS * common.CELL, r * common.CELL), (255, 120, 0), 1)
        for u, v in vision.last_corners:
            cv2.circle(img, (int(u), int(v)), 6, (0, 0, 255), -1)
    if pose is not None:
        tip = (pose[0] + 0.08 * np.cos(pose[2]), pose[1] + 0.08 * np.sin(pose[2]))
        cv2.arrowedLine(img, vision.to_pixels(pose[0], pose[1]), vision.to_pixels(*tip),
                        (0, 140, 255), 2, tipLength=0.3)
    if frame is None:
        lines.append("NO IMAGE")
    elif not corners_found:
        lines.append("CORNERS NOT FOUND")
    if pose is None:
        lines.append("ROBOT NOT FOUND")
    for k, line in enumerate(lines):
        at = (8, 20 + 22 * k)
        cv2.putText(img, line, at, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, line, at, cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255) if k == 0 else (80, 80, 255), 1, cv2.LINE_AA)
    cv2.imshow(WINDOW, img)


def wait_enter(text):
    """Show the live view until Enter (True) or Esc (False), pressed in the window."""
    while True:
        frame = vision.read_frame()
        grid, pose, _ = vision.detect(frame)
        show(frame, grid is not None, pose, text)
        key = cv2.waitKey(30) & 0xFF
        if key == 13:
            return True
        if key == 27:
            return False


def record_pose(label, true_x, true_y, true_theta, n=N_FRAMES):
    """Read the camera n times while the robot stands still at a known pose.

    Gives back one row per reading, as in HEADER: label, true x, y, theta, then
    the camera x, y, theta (empty when the robot was not found), 1 or 0 if the
    corners were found in this image, and the corners used, in pixels.
    """
    for _ in range(5):        # skip old frames still queued in the camera
        vision.read_frame()

    rows=[]
    for _ in range(n):
        frame = vision.read_frame()
        grid, pose, goal = vision.detect(frame)
        corners = [""] * 8
        if vision.last_corners is not None:
            corners = [int(value) for point in vision.last_corners for value in point]
        # no grid = corners not found in this image: the last ones were used
        rows.append([label, true_x, true_y, true_theta,
                     *(["", "", ""] if pose is None else pose),
                     int(grid is not None), *corners])
        show(frame, grid is not None, pose, f"{label}: recording, do not touch")
        cv2.waitKey(1)
        time.sleep(PERIOD)

    found = sum(1 for row in rows if row[4] != "")
    print(f"{label}: robot found in {found} / {n} frames")
    return rows


def check_corners(label, rows, reference):
    """Warn when the corners moved, and give back the mean corners of this pose.

    reference: mean corners of the first pose, or None for the first pose.
    The camera does not move, so the corners must not move either.
    """
    seen = np.array([row[8:] for row in rows if row[7] == 1], dtype=float)
    if len(seen) < len(rows):
        print(f"  WARNING corners found in only {len(seen)} / {len(rows)} frames")
    if len(seen) == 0:
        return None
    corners = seen.mean(axis=0)
    names = ("top-left", "top-right", "bottom-right", "bottom-left")
    for k, name in enumerate(names):
        wobble = np.ptp(seen[:, 2*k:2*k + 2], axis=0).max()
        if wobble > CORNER_MOVED:
            print(f"  WARNING {name} corner moves by {wobble:.0f} px during this pose")
        if reference is not None:
            moved = np.hypot(*(corners[2*k:2*k + 2] - reference[2*k:2*k + 2]))
            if moved > CORNER_MOVED:
                print(f"  WARNING {name} corner is {moved:.0f} px from where it was at the first pose")
    return corners


def record():                                          # part C
    """Go through all the poses and record each one. Saved after every pose."""
    name = "data/camera_noise_" + time.strftime("%Y%m%d_%H%M%S") + ".csv"
    reference = None          # corners at the first pose
    print("Press Enter (start) or Esc (stop) in the camera window, not in the terminal.")
    with open(name, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        for label, row, col, theta in POSES:
            true_x, true_y = common.cell_to_xy(row, col)
            print(f"\n{label}: wheel axis centre on cell ({row}, {col}), "
                  f"facing {np.degrees(theta):.0f} deg. Is the blue grid on the printed one?")
            if not wait_enter(f"cell ({row}, {col}), {np.degrees(theta):.0f} deg"
                              f"   Enter = record, Esc = stop"):
                print("Stopped.")
                break
            time.sleep(1)                 # time to get the arm out of the picture
            rows = record_pose(label, true_x, true_y, theta)
            writer.writerows(rows)
            f.flush()                     # saved, even if the program stops later
            corners = check_corners(label, rows, reference)
            if reference is None:
                reference = corners
    cv2.destroyAllWindows()
    print(f"\nSaved {name}")
    print(f"Next: python -m tests.camera_noise analyse {name}")

def analyse(filename):                                 # part D
    """Print the bias and jitter of the camera at each pose, then R for the filter.

    Error of one frame = camera pose - true pose.
    bias   = mean error at one pose (always off the same way)
    jitter = std of the error at one pose (jumping around)
    R      = mean of error² over all frames: holds both bias and jitter.
    """
    errors = {}   # label -> list of (ex, ey, et), only frames where the robot was found
    total = {}    # label -> number of frames recorded
    truth = {}    # label -> true (x, y, theta)
    with open(filename, newline="") as f:
        for row in csv.DictReader(f):
            label = row["label"]
            truth[label] = (float(row["true_x"]), float(row["true_y"]),
                            float(row["true_theta"]))
            total[label] = total.get(label, 0) + 1
            errors.setdefault(label, [])
            if row["cam_x"] == "":        # robot not found in this frame
                continue
            ex = float(row["cam_x"]) - float(row["true_x"])
            ey = float(row["cam_y"]) - float(row["true_y"])
            et = localization.wrap(float(row["cam_theta"]) - float(row["true_theta"]))
            errors[label].append((ex, ey, et))

    # one line per pose: x, y in mm, theta in degrees
    print(f"{'pose':9s} {'found':>9s}   {'bias x':>7s} {'y':>6s} {'theta':>6s}"
          f"   {'jitter x':>8s} {'y':>6s} {'theta':>6s}")
    for label in errors:
        if not errors[label]:
            print(f"{label:9s} {0:>4d}/{total[label]:<4d}   robot never found")
            continue
        e = np.array(errors[label])       # n x 3
        bias = e.mean(axis=0)
        jitter = e.std(axis=0)
        print(f"{label:9s} {len(e):>4d}/{total[label]:<4d}   "
              f"{bias[0]*1000:7.1f} {bias[1]*1000:6.1f} {np.degrees(bias[2]):6.2f}   "
              f"{jitter[0]*1000:8.1f} {jitter[1]*1000:6.1f} {np.degrees(jitter[2]):6.2f}")

    # all frames together -> R
    all_errors = [err for label in errors for err in errors[label]]
    if not all_errors:
        print("\nRobot never found: no R")
        return
    E = np.array(all_errors)
    q = (E ** 2).mean(axis=0)             # sigma_x², sigma_y², sigma_theta²
    std = np.sqrt(q)
    print(f"\nTypical camera error: {std[0]*1000:.1f} mm, {std[1]*1000:.1f} mm, "
          f"{np.degrees(std[2]):.2f} deg")
    print("Paste in src/localization.py:")
    print(f"R = np.diag([{q[0]:.2e}, {q[1]:.2e}, {q[2]:.2e}])")

    # --- What in the bias comes from the marker and the marker height --------
    # Mean error at a pose = marker offset, turning with the robot (f ahead,
    # l to the left) + a stretch k away from the point below the camera (p0):
    #   ex = cos(t) f - sin(t) l + k x + a,   ey = sin(t) f + cos(t) l + k y + b
    # with a = -k p0x and b = -k p0y. Linear in f, l, k, a, b: least squares.
    used = [label for label in errors if errors[label]]
    if len(used) < 3 or len({truth[label][2] for label in used}) < 2:
        print("\nFit needs at least 3 poses and 2 headings: skipped")
        return
    rows, values = [], []
    for label in used:
        x, y, t = truth[label]
        ex, ey, _ = np.array(errors[label]).mean(axis=0)
        rows.append([np.cos(t), -np.sin(t), x, 1, 0])
        values.append(ex)
        rows.append([np.sin(t), np.cos(t), y, 0, 1])
        values.append(ey)
    A, values = np.array(rows), np.array(values)
    solution = np.linalg.lstsq(A, values, rcond=None)[0]
    f, l, k, a, b = solution
    left = np.sqrt(np.mean((values - A @ solution) ** 2))
    angle = E[:, 2].mean()

    print(f"\nFit of the bias (error left after it: {left * 1000:.1f} mm)")
    print(f"  marker {f * 1000:+.1f} mm ahead of the wheel axis, "
          f"{l * 1000:+.1f} mm to the left (should be about 0)")
    print(f"  marker turned by {np.degrees(angle):+.2f} deg")
    print(f"  stretch from the marker height: {k * 100:.1f} %")
    print("Paste in src/vision.py:")
    print(f"MARKER_D = {vision.MARKER_D + f:.4f}")
    print(f"MARKER_ANGLE = {vision.MARKER_ANGLE + angle:.4f}")
    if abs(k) < 0.005:
        print("# HEIGHT_K, CAM_FLOOR: keep as they are (stretch under 0.5 %)")
    elif vision.HEIGHT_K == 0:
        print(f"HEIGHT_K = {k:.4f}")
        print(f"CAM_FLOOR = ({-a / k:.3f}, {-b / k:.3f})")
    else:
        print("# Stretch left although HEIGHT_K is set: set HEIGHT_K = 0, "
              "record again, and paste the new values")


if __name__ == "__main__":                             # part E
    if len(sys.argv) >= 3 and sys.argv[1] == "analyse":
        analyse(sys.argv[2])
    else:
        record()