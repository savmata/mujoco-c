#!/usr/bin/env python3
# ROS2 rclpy bridge for the RealRobotROS2 reactor.
#
# Runs under the system Python (3.8) that ROS2 Galactic's rclpy is compiled
# for. The LF federate itself runs under a newer Python (>=3.10, required by
# the LF Python target) where rclpy's C extension isn't available, so this
# process is spawned as a subprocess and talked to over stdin/stdout: one
# JSON request per line in, one JSON response per line out.
#
# Protocol:
#   - Once the node, subscriber and publisher are up, this process prints
#     exactly one line {"ready": true} to stdout. LF polls for it
#     non-blockingly, so rclpy init never stalls LF startup.
#   - Every request/response is one JSON object per line. Every response
#     carries "ok": true, or "ok": false plus "error" on failure.
#   - "read_state": snapshots the newest /<robot_name>/joint_states sample
#     (received by a background spin thread, so this call never waits on
#     ROS) and returns per-joint "pos"/"vel" plus
#     sample metadata: "seq" (messages received so far), "stamp_ns"
#     (header.stamp of that message), "recv_ns" (bridge receive time of that
#     message), "now_ns" (reply time) and "handle_ns" (time spent building
#     this response).
#   - "command": publishes a JointGroupCommand and returns "publish_ns"
#     (time spent inside the publish() call).
#   - "shutdown": replies {"ok": true} and exits the loop.
#
# Set LF_BRIDGE_DEBUG=1 for per-message/per-read diagnostics on stderr.
#
# Usage: rclpy_bridge.py <robot_name> <joint_group>

import json
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand

JOINT_NAMES = ["waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate"]

DEBUG = os.environ.get("LF_BRIDGE_DEBUG") == "1"


def canonical_joint_name(name):
    return name.rsplit("/", 1)[-1]


def main():
    robot_name, joint_group = sys.argv[1], sys.argv[2]

    lock = threading.Lock()
    latest_state = {}  # canonical joint name -> (pos, vel)
    sample = {"seq": 0, "stamp_ns": None, "recv_ns": None}
    seen_names = set()

    rclpy.init(args=None)
    node = Node(f"lf_{robot_name}_bridge")
    pub_cmd = node.create_publisher(JointGroupCommand, f"/{robot_name}/commands/joint_group", 10)

    def on_joint_state(msg):
        recv_ns = time.time_ns()
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with lock:
            for i, (name, pos) in enumerate(zip(msg.name, msg.position)):
                vel = msg.velocity[i] if i < len(msg.velocity) else None
                latest_state[canonical_joint_name(name)] = (pos, vel)
            sample["seq"] += 1
            sample["stamp_ns"] = stamp_ns
            sample["recv_ns"] = recv_ns
        if DEBUG:
            canonical_names = {canonical_joint_name(name) for name in msg.name}
            if not canonical_names.issubset(seen_names):
                seen_names.update(canonical_names)
                print(f"[rclpy_bridge] /joint_states names seen so far: {sorted(seen_names)}",
                      file=sys.stderr, flush=True)

    node.create_subscription(JointState, f"/{robot_name}/joint_states", on_joint_state, 1000)

    # Background spin thread: the newest sample is always the one a
    # read_state request below sees, independent of when that request
    # arrives; the main thread (the stdin request loop) never blocks on ROS.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    print(json.dumps({"ready": True}), flush=True)
    print(f"[rclpy_bridge] ready for '{robot_name}'", file=sys.stderr, flush=True)

    for line in sys.stdin:
        req = json.loads(line)
        op = req.get("op")

        try:
            if op == "read_state":
                t0 = time.perf_counter_ns()
                with lock:
                    pos = [None] * 6
                    vel = [None] * 6
                    for i, name in enumerate(JOINT_NAMES):
                        if name in latest_state:
                            pos[i], vel[i] = latest_state[name]
                    seq, stamp_ns, recv_ns = sample["seq"], sample["stamp_ns"], sample["recv_ns"]
                now_ns = time.time_ns()
                resp = {
                    "ok": True, "pos": pos, "vel": vel,
                    "seq": seq, "stamp_ns": stamp_ns, "recv_ns": recv_ns,
                    "now_ns": now_ns, "handle_ns": time.perf_counter_ns() - t0,
                }
                if DEBUG:
                    print(f"[rclpy_bridge] waist(pos)={pos[0]} seq={seq}",
                          file=sys.stderr, flush=True)

            elif op == "command":
                t0 = time.perf_counter_ns()
                msg = JointGroupCommand()
                msg.name = joint_group
                msg.cmd = [float(x) for x in req["cmd"]]
                pub_cmd.publish(msg)
                resp = {"ok": True, "publish_ns": time.perf_counter_ns() - t0}

            elif op == "shutdown":
                print(json.dumps({"ok": True}), flush=True)
                break

            else:
                resp = {"ok": False, "error": f"unknown op {op!r}"}

        except Exception as e:
            resp = {"ok": False, "error": repr(e)}

        print(json.dumps(resp), flush=True)

    executor.shutdown()
    spin_thread.join(timeout=1.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
