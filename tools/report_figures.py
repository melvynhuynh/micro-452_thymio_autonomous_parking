"""Figures of the report: one function per figure, called from the notebook.

Run the notebook from the root of the repository, so that the data/ paths work.
Each function draws its figure and prints the numbers quoted in the text.
"""
import csv

import cv2
import numpy as np
from matplotlib import pyplot as plt

from src import common, vision

LOT_PHOTO = "data/real_lot_full2.png"                   # webcam photo of the real lot
NOISE_LOG = "data/camera_noise_20261201_173954.csv"     # camera noise recording (3.5)
FILTER_LOG = "data/filter_log_20261203_215818.csv"      # real run with the filter (7.5)


def _rgb(img):
    """OpenCV images are BGR, matplotlib wants RGB."""
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def _top_view(path):
    """Camera image and its top view (1 px = 1 mm)."""
    frame = cv2.imread(path)
    return frame, vision.warp_to_lot(frame, vision.detect_corners(frame))


# ---------------------------------------------------------------- 3. Vision

def lot_corners(path=LOT_PHOTO):
    """3.2: the steps of detect_corners, shown one by one, and the top view."""
    frame = cv2.imread(path)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    otsu, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    holes = [c for c, h in zip(contours, hierarchy[0]) if h[3] != -1]
    lot = max(holes, key=cv2.contourArea)
    corners = vision.detect_corners(frame)
    top = vision.warp_to_lot(frame, corners)

    shown_hole = frame.copy()
    cv2.drawContours(shown_hole, [lot], -1, (0, 0, 255), 3)
    shown_corners = frame.copy()
    for name, (u, v) in zip(["TL", "TR", "BR", "BL"], corners):
        cv2.circle(shown_corners, (int(u), int(v)), 8, (0, 0, 255), -1)
        cv2.putText(shown_corners, name, (int(u) + 10, int(v) + 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    images = [(_rgb(frame), "1. Camera image"),
              (mask, f"2. Otsu threshold ({otsu:.0f}), inverted"),
              (_rgb(shown_hole), "3. Largest hole: inside of the border"),
              (_rgb(shown_corners), "4. The four corners, sorted"),
              (_rgb(top), "5. Top view, 1000 × 800 px (1 px = 1 mm)")]
    fig, axes = plt.subplots(1, 5, figsize=(20, 3.6))
    for ax, (img, title) in zip(axes, images):
        ax.imshow(img, cmap="gray")
        ax.set_title(title, fontsize=10)
        ax.axis("off")
    plt.tight_layout()
    plt.show()
    print("Corners (u, v) in pixels:", [(int(u), int(v)) for u, v in corners])


def car_grid(path=LOT_PHOTO):
    """3.3: black mask of the top view and the share of black in each cell."""
    frame, top = _top_view(path)
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    black = vision.clean(cv2.inRange(hsv, (0, 0, 0), (180, 255, vision.BLACK_V_MAX)))
    c = vision.CELL_PX
    share = np.array([[100 * np.count_nonzero(black[r*c:(r+1)*c, k*c:(k+1)*c]) / c**2
                       for k in range(common.COLS)] for r in range(common.ROWS)])
    grid = vision.find_grid(top)

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    axes[0].imshow(_rgb(top))
    axes[0].set_title("Top view")
    axes[1].imshow(black, cmap="gray")
    axes[1].set_title(f"Black mask (V ≤ {vision.BLACK_V_MAX}), % black per cell")
    for r in range(common.ROWS):
        for k in range(common.COLS):
            axes[1].text((k + 0.5) * c, (r + 0.5) * c, f"{share[r, k]:.1f} %",
                         ha="center", va="center", fontsize=11,
                         color="red" if grid[r, k] else "deepskyblue")
    for ax in axes:
        for i in range(1, common.COLS):
            ax.axvline(i * c, color="deepskyblue", lw=1)
        for i in range(1, common.ROWS):
            ax.axhline(i * c, color="deepskyblue", lw=1)
        ax.set_xticks([]); ax.set_yticks([])
    plt.tight_layout()
    plt.show()
    print("Grid (1 = car):")
    print(grid)


def robot_and_target(path=LOT_PHOTO):
    """3.4: the green centre, the magenta dot, the heading and the target."""
    frame, top = _top_view(path)
    (gx, gy), (dx, dy) = vision.find_marker(top)     # green centre, magenta dot (m)
    pose = vision.find_robot(top)                    # wheel axis, after the corrections of 3.5
    goal = vision.find_goal(top)

    to_px = lambda x, y: (x * vision.PX_PER_M, vision.LOT_H_PX - y * vision.PX_PER_M)
    plt.figure(figsize=(7, 5.6))
    plt.imshow(_rgb(top))
    plt.plot(*to_px(gx, gy), "o", color="lime", mec="k", ms=9, label="green centre")
    plt.plot(*to_px(dx, dy), "o", color="magenta", mec="k", ms=9, label="magenta dot")
    (u, v), (u2, v2) = to_px(gx, gy), to_px(dx, dy)
    plt.annotate("", xy=(u + 2.5 * (u2 - u), v + 2.5 * (v2 - v)), xytext=(u, v),
                 arrowprops=dict(color="orange", width=3, headwidth=10))
    plt.plot(*to_px(*goal), "x", color="yellow", mew=4, ms=14, label="target")
    plt.legend(loc="lower right")
    plt.title("Robot and target found by colour")
    plt.axis("off")
    plt.show()
    print(f"Robot: x = {pose[0]:.3f} m, y = {pose[1]:.3f} m, theta = {np.degrees(pose[2]):.1f} deg")
    print(f"Target: x = {goal[0]:.3f} m, y = {goal[1]:.3f} m")


def _corrected(cx, cy, theta):
    """The corrections of find_robot, on a pose recorded without them."""
    p0x, p0y = vision.CAM_FLOOR
    cx = p0x + (cx - p0x) / (1 + vision.HEIGHT_K)
    cy = p0y + (cy - p0y) / (1 + vision.HEIGHT_K)
    return cx - vision.MARKER_D * np.cos(theta), cy - vision.MARKER_D * np.sin(theta)


def camera_error(path=NOISE_LOG, scale=4):
    """3.5: mean camera error at the 10 poses, before and after the corrections.

    scale: the arrows are drawn this many times longer than the error, to be visible.
    """
    rows = {}
    for row in csv.DictReader(open(path)):
        if row["cam_x"]:
            rows.setdefault(row["label"], []).append([float(row[k]) for k in
                ("true_x", "true_y", "true_theta", "cam_x", "cam_y", "cam_theta")])

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4))
    for ax, title, fix in [(axes[0], "Before correction", False), (axes[1], "After correction", True)]:
        errors = []
        for values in rows.values():
            x, y, th, cx, cy, cth = np.mean(values, axis=0)
            if fix:
                cx, cy = _corrected(cx, cy, cth)
            errors.append((cx - x, cy - y))
            ax.annotate("", xy=(x + scale * (cx - x), y + scale * (cy - y)), xytext=(x, y),
                        arrowprops=dict(color="red", width=1.5, headwidth=6))
            ax.plot(x, y, "k.", ms=6)
        rms = 1000 * np.sqrt(np.mean(np.square(errors), axis=0))
        ax.set_title(f"{title}: RMS error {rms[0]:.1f} mm (x), {rms[1]:.1f} mm (y)")
        ax.set_xlim(-0.1, 1.1); ax.set_ylim(-0.1, 0.95)
        ax.set_xticks(np.arange(0, 1.01, 0.2)); ax.set_yticks(np.arange(0, 0.81, 0.2))
        ax.grid(True); ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    plt.suptitle(f"Mean camera error at the 10 poses (arrows {scale}× longer than the error)")
    plt.tight_layout()
    plt.show()


# ---------------------------------------------------------------- 7. Filtering

def filter_run(path=FILTER_LOG):
    """7.5: one real run of main.py with the filter log on.

    LOG = True in localization.py, the camera hidden from 5 s to 12 s
    (HIDE_CAMERA = (5, 12) in vision.py), then the robot picked up and put
    down somewhere else (kidnapping).
    """
    log = list(csv.DictReader(open(path)))
    num = lambda r, k: float(r[k]) if r[k] else np.nan
    t = np.array([num(r, "t") for r in log])
    event = np.array([r["event"] for r in log])
    est = np.array([[num(r, "x"), num(r, "y")] for r in log])
    cam = np.array([[num(r, "cam_x"), num(r, "cam_y")] for r in log])
    # how far the camera was from the prediction, and how far the filter expected it to be
    gap = 1000 * np.array([np.hypot(num(r, "innov_x"), num(r, "innov_y")) for r in log])
    sigma = 1000 * np.array([np.hypot(num(r, "std_x"), num(r, "std_y")) for r in log])

    resets = np.flatnonzero(event == "kidnap")
    first, last = resets[0], resets[-1]           # carried by hand from first to last reset
    hidden = (t >= 4.9) & (t <= 12.1)             # HIDE_CAMERA = (5, 12)
    back = np.flatnonzero(t > 12)[0]              # first camera pose after the hidden part

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 5.2), gridspec_kw={"width_ratios": [1, 1.5]})

    # left: the path on the lot
    ax1.plot(cam[:, 0], cam[:, 1], ".", color="0.65", ms=3, label="camera pose")
    ax1.plot(est[:first, 0], est[:first, 1], "-", color="tab:blue", lw=1.5,
             label="filter estimate, before the kidnapping")
    ax1.plot(est[last:, 0], est[last:, 1], "-", color="tab:purple", lw=1.5,
             label="filter estimate, after the kidnapping")
    ax1.plot(est[hidden, 0], est[hidden, 1], "-", color="tab:orange", lw=3, label="camera hidden: wheels only")
    ax1.plot(est[first - 1:last + 1, 0], est[first - 1:last + 1, 1], ":", color="tab:red", lw=1.5)   # carried
    ax1.plot(est[resets, 0], est[resets, 1], "rx", ms=8, mew=2, label="kidnap reset (robot in the hand)")
    ax1.plot(*est[0], "ko", ms=7, label="start")
    ax1.plot(*est[-1], "k*", ms=12, label="end (target)")
    ax1.set_xlim(0, 1.0); ax1.set_ylim(0, 0.8); ax1.set_aspect("equal"); ax1.grid(True)
    ax1.set_xlabel("x (m)"); ax1.set_ylabel("y (m)"); ax1.set_title("Path on the lot")
    ax1.legend(fontsize=8, loc="lower right")

    # right: over time, the real gap to the camera against the filter's own uncertainty
    for t0, t1, text in [(5, 12, "camera\nhidden"), (t[first - 1], t[last], "kidnap")]:
        ax2.axvspan(t0, t1, color="tab:orange", alpha=0.2, lw=0)
        ax2.text((t0 + t1) / 2, 39, text, ha="center", va="top", fontsize=9)
    ax2.plot(t, gap, ".", color="tab:green", ms=4, label="camera minus prediction (real error)")
    ax2.plot(t, sigma, "-", color="tab:blue", lw=2, label="filter uncertainty $\\sigma$ (expected error)")
    ax2.annotate(f"camera back: {gap[back]:.0f} mm off,\nfilter expected {sigma[back - 1]:.1f} mm",
                 (t[back], gap[back]), xytext=(t[back] + 2.5, 33), fontsize=9,
                 arrowprops=dict(arrowstyle="->"))
    ax2.set_ylim(0, 40); ax2.set_xlim(0, t[-1])
    ax2.set_xlabel("time (s)"); ax2.set_ylabel("position (mm)"); ax2.grid(True)
    ax2.set_title("Real error and expected error over time")
    ax2.legend(fontsize=9, loc="upper right", bbox_to_anchor=(1, 0.88))

    plt.tight_layout()
    plt.show()
