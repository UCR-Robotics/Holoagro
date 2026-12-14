import sys, os, argparse
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

here = os.path.dirname(os.path.abspath(__file__))

# Paths to your ROS bag files
rosbag_files = [
    '../data/run_2024-09-12-16-38-20.bag'
]

# Topics to extract the PointStamped data from
robot_pos_topic = '/robot_qr_holo/robot_pos'
target_pos_topic = '/robot_qr_holo/target_pos'

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('bags', nargs='*', default=rosbag_files)
ap.add_argument('-o', '--out', default=os.path.join(here, 'qr_hololens_exp_from_bag.png'))
args = ap.parse_args()


def find_bag(p):
    for c in (p, os.path.join(here, p)):
        if os.path.exists(c):
            return c
    sys.exit(f"bag not found: {p}")


def read_points(bag_paths, topics):
    """Yield (topic, stamp_s, x, y, z) for every message on `topics`, in bag order."""
    try:
        from pathlib import Path
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore
    except ImportError:
        AnyReader = None
    if AnyReader is not None:
        for bp in bag_paths:
            # ROS1 bags carry their message definitions; the typestore is only a fallback.
            with AnyReader([Path(bp)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
                conns = [c for c in reader.connections if c.topic in topics]
                for conn, _, raw in reader.messages(connections=conns):
                    msg = reader.deserialize(raw, conn.msgtype)
                    st = msg.header.stamp
                    yield conn.topic, st.sec + st.nanosec * 1e-9, msg.point.x, msg.point.y, msg.point.z
    else:
        import rosbag  # ROS1
        for bp in bag_paths:
            with rosbag.Bag(bp, 'r') as bag:
                for topic, msg, _ in bag.read_messages(topics=list(topics)):
                    yield topic, msg.header.stamp.to_sec(), msg.point.x, msg.point.y, msg.point.z


# ---- Load ---------------------------------------------------------------------
#   R: index time_s x y yaw_deg  (every 10th robot msg, index = 1-based msg count)
#   T: time_s x y yaw_deg        (consecutive identical targets collapsed, first time kept)
# time_s = header.stamp minus the first stamp of either topic. msg.point.z is yaw in degrees.
robot_rows, target_rows, n_robot, n_target, t0 = [], [], 0, 0, np.inf
for topic, t, x, y, z in read_points([find_bag(b) for b in args.bags],
                                     (robot_pos_topic, target_pos_topic)):
    t0 = min(t0, t)
    if topic == robot_pos_topic:
        n_robot += 1
        if n_robot % 10 == 0:
            robot_rows.append((n_robot, t, x, y, z))
    else:
        n_target += 1
        if not target_rows or target_rows[-1][1:] != (x, y, z):
            target_rows.append((t, x, y, z))
if not robot_rows or not target_rows:
    sys.exit(f"no data: {n_robot} robot msgs on {robot_pos_topic}, {n_target} target msgs on {target_pos_topic}")
R = np.array(robot_rows, dtype=float)
T = np.array(target_rows, dtype=float)
R[:, 1] -= t0; T[:, 0] -= t0
print(f"robot msgs: {n_robot} ({len(R)} kept, every 10th), target msgs: {n_target} "
      f"({len(T)} distinct), first stamp {t0:.3f}")
R_all = R.copy()  # every 10th msg, unfiltered, used for stop error / time-to-rest
# Plotted path: every 10th robot msg, skipping the first 100 (index >= 100)
R = R[R[:, 0] >= 100]
x_robot_points = list(R[:, 2]); y_robot_points = list(R[:, 3])
yaw_robot_angles = np.deg2rad(R[:, 4])

# Remove duplicate targets: a target within DEDUP_RADIUS of the previous kept one is
# a re-send of the same goal. The latest value is kept because that is the goal the robot was driving to.
DEDUP_RADIUS = 0.5  # m
kept = []
for row in T:
    if kept and np.hypot(row[1] - kept[-1][1], row[2] - kept[-1][2]) < DEDUP_RADIUS:
        kept[-1] = np.r_[kept[-1][0], row[1:]]  # first time it was sent, latest position
    else:
        kept.append(row)
T = np.array(kept)
print(f"targets after dedup: {len(T)}")

# Goal status (numbered after dedup). "excluded" and "ignored" goals are left out of the
# tables and the figure; the goal numbering is kept.
STATUS = {1: "excluded", 5: "not reached", 6: "ignored"}  # goal 1 = short reposition from start
# Names used in the figure and tables (goal number after dedup -> label)
NAME = {2: "G1", 3: "G2", 4: "G3", 5: "G4", 7: "G5"}
goal_ids = np.arange(1, len(T) + 1)
keep = np.array([STATUS.get(n) not in ("ignored", "excluded") for n in goal_ids])
ids = goal_ids[keep]
x_target_points = list(T[keep, 1]); y_target_points = list(T[keep, 2])

# ---- Stop error and time-to-rest per goal --------------------------------------
# Moving = step > 2 cm and > 0.05 m/s, or yaw step > 2 deg and > 5 deg/s (ignores ~1 cm jitter).
# Rest = first sample after the last moving step before the next goal.
# Stop error = distance from goal to the rest position. Time-to-rest = rest time - goal time.
ta, xa, ya, ywa = R_all[:, 1], R_all[:, 2], R_all[:, 3], R_all[:, 4]
rows = []
for n, (tg, gx, gy) in enumerate(T[:, :3], 1):
    t_next = T[n, 0] if n < len(T) else np.inf
    m = np.where((ta >= tg) & (ta < t_next))[0]
    if m[0] > 0:
        m = np.r_[m[0] - 1, m]  # include the pose at goal time
    xs, ys, yws, ts = xa[m], ya[m], ywa[m], ta[m]
    step = np.hypot(np.diff(xs), np.diff(ys)); dt = np.diff(ts)
    dyaw = np.abs((np.diff(yws) + 180) % 360 - 180)
    moving = ((step > 0.02) & (step / dt > 0.05)) | ((dyaw > 2) & (dyaw / dt > 5))
    if moving.any():
        k = len(moving) - np.argmax(moving[::-1])  # first sample after last moving step
        rest_t, rx, ry = ts[k] - tg, xs[k], ys[k]
    else:
        rest_t, rx, ry = np.nan, xs[-1], ys[-1]
    err = np.hypot(rx - gx, ry - gy)
    rows.append((n, tg, gx, gy, rx, ry, err, rest_t, STATUS.get(n, "driven to")))
print(f"{'goal':<5}{'t_goal':>8}{'goal x,y':>16}{'rest x,y':>16}{'stop_err_m':>12}{'t_rest_s':>10}  status")
for n, tg, gx, gy, rx, ry, err, rt, st in rows:
    if st in ("ignored", "excluded"):
        continue
    print(f"{NAME.get(n, f'G{n}'):<5}{tg:8.1f}{gx:8.2f}{gy:8.2f}{rx:8.2f}{ry:8.2f}{err:12.2f}{rt:10.1f}  {st}")

# Per-goal RMSE: robot position vs goal over every sample while the robot sat at rest
# (from rest time until the next goal arrived, or the end of the bag).
print(f"{'goal':<5}{'n':>5}{'RMSE x':>9}{'RMSE y':>9}{'RMSE dist':>11}  status")
for n, tg, gx, gy, rx, ry, err, rt, st in rows:
    if st in ("ignored", "excluded") or np.isnan(rt):
        continue
    t_next = T[n, 0] if n < len(T) else np.inf
    w = (ta >= tg + rt - 1e-6) & (ta < t_next)
    ex, ey = xa[w] - gx, ya[w] - gy
    rmx, rmy = np.sqrt(np.mean(ex**2)), np.sqrt(np.mean(ey**2))
    print(f"{NAME.get(n, f'G{n}'):<5}{w.sum():5d}{rmx:9.2f}{rmy:9.2f}{np.hypot(rmx, rmy):11.2f}  {st}")


def stop_rmse(sel, name):
    ex = np.array([r[4] - r[2] for r in sel]); ey = np.array([r[5] - r[3] for r in sel])
    rx, ry = np.sqrt(np.mean(ex**2)), np.sqrt(np.mean(ey**2))
    print(f"{name:<28} n={len(sel)}  RMSE x {rx:.2f} m  y {ry:.2f} m  dist {np.hypot(rx, ry):.2f} m"
          f"  | mean time-to-rest {np.mean([r[7] for r in sel]):.1f} s")


stop_rmse([r for r in rows if r[8] == "driven to"], "Stop RMSE, driven-to goals")

# ---- Figure -------------------------------------------------------------------
u_robot = np.cos(yaw_robot_angles); v_robot = np.sin(yaw_robot_angles)
img = np.array(Image.open(os.path.join(here, "../data/farm_assesment.png")))

plt.figure(figsize=(8, 5))
x_min = min(x_robot_points + x_target_points) - 1
x_max = max(x_robot_points + x_target_points) + 1
y_min = min(y_robot_points + y_target_points) - 1
y_max = max(y_robot_points + y_target_points) + 1

plt.imshow(img, extent=[x_min, 15.5, -5.63, 3.51], aspect='auto', alpha=0.9)
plt.scatter(x_robot_points, y_robot_points, label=r'Robot Position ($x_r$,$y_r$)', color='blue', s=10)
plt.quiver(x_robot_points, y_robot_points, u_robot, v_robot, angles='xy', scale_units='xy', scale=2, color='red', label=r'Robot Yaw $\mathcal{\psi}_r$')
plt.plot(x_robot_points, y_robot_points, '--', color='blue', label='Robot Trajectory', alpha=0.3)
plt.rcParams.update({'font.size': 12})

# Driven-to goals: black x + green circle. Not-reached / ignored goals get their own symbol.
st = np.array([STATUS.get(n, "driven to") for n in ids])
xt, yt = np.array(x_target_points), np.array(y_target_points)
d = st == "driven to"
plt.scatter(xt[d], yt[d], label=r'Target Position ($x_g$,$y_g$)', color='black', s=50, marker='x')
for x, y in zip(xt[d], yt[d]):
    plt.gca().add_patch(plt.Circle((x, y), 0.5, color='green', alpha=0.3))
STYLE = {"not reached": dict(marker='^', color='orange', label='Target not reached'),
         "ignored": dict(marker='s', color='red', label='Ignored target')}
for kind, sty in STYLE.items():
    k = st == kind
    if k.any():
        plt.scatter(xt[k], yt[k], s=70, edgecolors='black', linewidths=1, zorder=5, **sty)
for n, x, y, s_ in zip(ids, xt, yt, st):
    lab = NAME.get(n, f"G{n}") + ("" if s_ == "driven to" else f" ({s_})")
    plt.annotate(lab, (x, y), xytext=(8, 6), textcoords='offset points', fontsize=9,
                 color='white', fontweight='bold')

# "Initial position" above the first plotted robot position
plt.annotate("Initial position", (x_robot_points[0], y_robot_points[0]), xytext=(-12, 30),
             textcoords='offset points', ha='left', fontsize=10, color='white', fontweight='bold',
             bbox=dict(boxstyle='round,pad=0.25', fc='black', alpha=0.45, ec='none'),
             arrowprops=dict(arrowstyle='-|>', color='white', lw=1.5, mutation_scale=12, shrinkB=4))
# "Inspection Areas" with curved arrows to G1 and G3
INSPECTION = ["G1", "G3"]
INSPECTION_TEXT_XY = (9.3, -4.9)
for name, rad in zip(INSPECTION, (-0.35, 0.35)):
    i = [NAME.get(n) for n in ids].index(name)
    plt.annotate("", (xt[i], yt[i]), xytext=INSPECTION_TEXT_XY,
                 arrowprops=dict(arrowstyle='-|>', color='white', lw=1.8, mutation_scale=14,
                                 connectionstyle=f"arc3,rad={rad}", shrinkA=14, shrinkB=12))
plt.text(*INSPECTION_TEXT_XY, "Inspection Areas", ha='center', va='center', fontsize=11,
         color='white', fontweight='bold',
         bbox=dict(boxstyle='round,pad=0.3', fc='black', alpha=0.45, ec='none'))

plt.xlabel('X (m)', fontsize=14); plt.ylabel('Y (m)', fontsize=14)
plt.legend(loc='lower left', fontsize=8)
plt.xlim([x_min, x_max]); plt.ylim([y_min, y_max])
plt.axis('equal')
plt.savefig(args.out, dpi=200, bbox_inches='tight')
print("saved", args.out)