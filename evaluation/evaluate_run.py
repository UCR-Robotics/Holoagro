#!/usr/bin/env python3
"""Plot unshifted recorded positions and report per-goal errors.

No target or robot coordinate offsets, hand-selected goal exclusions, or image
registration are applied. A goal episode begins when the recorded target moves
at least 0.2 m from the prior episode's target. This consolidates small target
jitter; it does not alter any coordinate used for the reported errors.
"""

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore


def load_points(bag):
    rows = {"/robot_qr_holo/robot_pos": [], "/robot_qr_holo/target_pos": []}
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
        connections = [c for c in reader.connections if c.topic in rows]
        for connection, timestamp, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, connection.msgtype)
            # Bag time is used consistently for both streams.
            rows[connection.topic].append((timestamp / 1e9, msg.point.x, msg.point.y))
    if any(not values for values in rows.values()):
        raise ValueError("Bag must contain both robot_pos and target_pos PointStamped topics")
    return [np.asarray(rows[topic], dtype=float) for topic in rows]


def episodes(targets, tolerance):
    result = []
    for t, x, y in targets:
        if not result or np.hypot(x-result[-1][1], y-result[-1][2]) >= tolerance:
            result.append([t, x, y])
        else:
            # Keep the initial time and latest coordinate within this episode.
            result[-1][1:] = [x, y]
    return np.asarray(result)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--out", type=Path, default=Path("results"))
    ap.add_argument("--goal-change-m", type=float, default=0.2)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    robots, targets = load_points(args.bag)
    goals = episodes(targets, args.goal_change_m)
    report = []
    for i, (start, gx, gy) in enumerate(goals):
        end = goals[i+1, 0] if i+1 < len(goals) else np.inf
        run = robots[(robots[:, 0] >= start) & (robots[:, 0] < end)]
        if len(run) == 0:
            report.append((i+1, start, gx, gy, "", "", "", "", "", 0))
            continue
        distances = np.hypot(run[:, 1]-gx, run[:, 2]-gy)
        closest = run[np.argmin(distances)]
        final = run[-1]
        report.append((i+1, start, gx, gy, closest[0], distances.min(),
                       final[1], final[2], np.hypot(final[1]-gx, final[2]-gy), len(run)))
    with (args.out / "goal_errors.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["goal", "start_bag_s", "target_x_m", "target_y_m",
                         "closest_time_bag_s", "closest_distance_m", "last_x_m",
                         "last_y_m", "last_recorded_distance_m", "robot_samples"])
        writer.writerows(report)
    plt.figure(figsize=(8, 6))
    plt.plot(robots[:, 1], robots[:, 2], lw=1, label="Recorded robot path")
    plt.scatter(goals[:, 1], goals[:, 2], c="red", marker="x", label="Recorded targets")
    for i, (_, x, y) in enumerate(goals):
        plt.annotate(str(i+1), (x, y))
    plt.axis("equal")
    plt.xlabel("x (m)")
    plt.ylabel("y (m)")
    plt.legend()
    plt.tight_layout()
    plt.savefig(args.out / "trajectory.png", dpi=180)
    print(f"{len(goals)} goal episodes; results in {args.out}")
    print("Closest and last-recorded errors are observational; neither establishes the controller stopping threshold.")


if __name__ == "__main__":
    main()
