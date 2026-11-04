#!/usr/bin/env python3
"""Record header.stamp and receive time of joint_states messages (no LF involved).

Baseline measurement of the drivers themselves: how far apart are the two
arms sampling instants, how fast and regular do samples arrive, and how old
is a sample when a ROS subscriber receives it.
Usage:
    python3 tools/record_joint_states.py --duration 60 --out joint_states.csv
    python3 tools/analyze_skew.py joint_states.csv

Output CSV columns: topic, seq, stamp_ns, recv_ns
  seq       per-topic message counter (gaps reveal dropped messages)
  stamp_ns  header.stamp (set by the driver, ROS clock)
  recv_ns   time.time_ns() when the callback ran
Both clocks are the system clock on one machine, so recv_ns - stamp_ns is the
delivery latency (DDS + queueing + this recorders callback scheduling).
"""

import argparse
import csv
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topics", nargs="+", default=["/left/joint_states", "/right/joint_states"])
    ap.add_argument("--duration", type=float, default=30.0, help="seconds")
    ap.add_argument("--out", default="joint_states.csv")
    args = ap.parse_args()

    rclpy.init()
    node = Node("lf_joint_state_recorder")
    rows = []
    lock = threading.Lock()
    counters = {t: 0 for t in args.topics}

    def make_cb(topic):
        def cb(msg):
            recv_ns = time.time_ns()
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            with lock:
                counters[topic] += 1
                rows.append((topic, counters[topic], stamp_ns, recv_ns))
        return cb

    for t in args.topics:
        node.create_subscription(JointState, t, make_cb(t), 1000)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    print(f"recording {args.topics} for {args.duration:g} s ...", flush=True)
    time.sleep(args.duration)
    executor.shutdown()
    thread.join(timeout=1.0)
    node.destroy_node()
    rclpy.shutdown()

    with open(args.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["topic", "seq", "stamp_ns", "recv_ns"])
        w.writerows(rows)
    print(f"wrote {len(rows)} messages to {args.out} "
          f"({', '.join(f'{t}: {n}' for t, n in counters.items())})")


if __name__ == "__main__":
    main()
