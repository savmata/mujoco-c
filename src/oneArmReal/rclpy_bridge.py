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
#   - "solve_ik": solves a vx300s Cartesian point using the Interbotix
#     kinematics model and current joint limits without publishing commands.
#   - The newest /virtual_object/position Point is included in read_state.
#   - "shutdown": replies {"ok": true} and exits the loop.
#
# Set LF_BRIDGE_DEBUG=1 for per-message/per-read diagnostics on stderr.
#
# Usage: rclpy_bridge.py <robot_name> <joint_group>

import json
import math
import os
import sys
import threading
import time

import modern_robotics as mr
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand
from interbotix_xs_msgs.srv import RobotInfo
from geometry_msgs.msg import Point
from interbotix_xs_modules.xs_robot import mr_descriptions

JOINT_NAMES = ["waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate"]

DEBUG = os.environ.get("LF_BRIDGE_DEBUG") == "1"


def canonical_joint_name(name):
    return name.rsplit("/", 1)[-1]


def solve_vx300s_ik(position, seed, joint_limits):
    """Return a limit checked Interbotix IK solution, or a rejection reason."""
    # See the definition of set_ee_pose_matrix function in the Interbotix SDK for further reference. 
    # The SDK uses the modern_robotics library to solve the vx300s IK in space frame.

    # IK needs a Cartesian xyz target and a complete six joint starting pose.
    if len(position) != 3 or len(seed) != 6:
        raise ValueError("IK requires xyz and six measured joint positions")
    if not all(math.isfinite(float(value)) for value in position + seed):
        raise ValueError("IK target and seed values must be finite")

    x, y, z = [float(value) for value in position]
    # The input is position only, so keep roll/pitch at zero and face the end effector
    # toward the target with the Interbotix component APIs default yaw.
    yaw = math.atan2(y, x)
    c, s = math.cos(yaw), math.sin(yaw)
    transform = np.eye(4)
    # Build the desired end-effector pose relative to the arm's base frame.
    transform[:3, :3] = ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))
    transform[:3, 3] = (x, y, z)

    # Use the SDKs vx300s screw axes/home pose and the limits queried from the
    # live driver, both in the ros bridges canonical joint order.
    description = mr_descriptions.vx300s
    lower, upper, velocity = joint_limits
    # Prefer the measured pose to keep nearby solutions continuous.
    # Try the SDKs common waist alternatives if that initial guess does not converge.
    guesses = (
        np.asarray(seed, dtype=float),
        np.zeros(6),
        np.asarray([math.radians(-120)] + [0.0] * 5),
        np.asarray([math.radians(120)] + [0.0] * 5),
    )
    failure_reason = "no inverse-kinematics solution within the arm's joint limits"
    for guess in guesses:
        # Solve the space-frame IK, requiring the SDKs 1 mm/1 mrad tolerance.
        theta, converged = mr.IKinSpace(
            Slist=description.Slist,
            M=description.M,
            T=transform,
            thetalist0=guess,
            eomg=0.001,
            ev=0.001,
        )
        if not converged:
            continue

        # Normalize revolute angles, then shift by one revolution where needed
        # to select an equivalent angle inside the drivers joint limits.
        theta = (np.asarray(theta) + math.pi) % (2 * math.pi) - math.pi
        for i in range(6):
            if round(theta[i], 3) < round(lower[i], 3):
                theta[i] += 2 * math.pi
            elif round(theta[i], 3) > round(upper[i], 3):
                theta[i] -= 2 * math.pi
        if any(not lower[i] <= theta[i] <= upper[i] for i in range(6)):
            failure_reason = "IK solution violates an Interbotix joint position limit"
            continue

        # Match the SDKs default two second motion time velocity check so a
        # reachable but excessively fast joint change is rejected as well.
        # This is solely a safety check.
        if any(abs(theta[i] - seed[i]) / 2.0 > velocity[i] for i in range(6)):
            failure_reason = "IK solution exceeds an Interbotix joint velocity limit"
            continue
        return [float(value) for value in theta], None
        # Theta is a six element list of joint angles in the canonical order, or None if no solution was found.
        # This result is transmitted through JSON pipeline to RealRobotROS2 and then to the vx300s driver, which will reject any command that violates the joint limits or velocity limits.

    return None, failure_reason


def main():
    robot_name, joint_group = sys.argv[1], sys.argv[2]

    lock = threading.Lock()
    latest_state = {}  # canonical joint name -> (pos, vel)
    sample = {"seq": 0, "stamp_ns": None, "recv_ns": None}
    virtual_object = {"seq": 0, "position": None}
    ik_limits = None
    seen_names = set()

    rclpy.init(args=None)
    node = Node(f"lf_{robot_name}_bridge")
    pub_cmd = node.create_publisher(JointGroupCommand, f"/{robot_name}/commands/joint_group", 10)
    robot_info_client = node.create_client(
        RobotInfo, f"/{robot_name}/get_robot_info")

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

    def on_virtual_object_position(msg):
        position = (float(msg.x), float(msg.y), float(msg.z))
        if not all(math.isfinite(value) for value in position):
            print("[rclpy_bridge] Ignoring non-finite virtual-object position",
                  file=sys.stderr, flush=True)
            return
        with lock:
            virtual_object["position"] = position
            virtual_object["seq"] += 1

    node.create_subscription(
        Point, "/virtual_object/position", on_virtual_object_position, 10)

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
                    virtual_position = virtual_object["position"]
                    virtual_seq = virtual_object["seq"]
                now_ns = time.time_ns()
                resp = {
                    "ok": True, "pos": pos, "vel": vel,
                    "seq": seq, "stamp_ns": stamp_ns, "recv_ns": recv_ns,
                    "virtual_position": virtual_position,
                    "virtual_seq": virtual_seq,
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

            elif op == "solve_ik":
                # Retrieve the Interbotix joint limits from the robot_info service on first use. This only needs to be done once.
                if ik_limits is None:
                    if not robot_info_client.wait_for_service(timeout_sec=2.0):
                        raise TimeoutError(
                            f"no /{robot_name}/get_robot_info service for IK limits")
                    future = robot_info_client.call_async(
                        RobotInfo.Request(cmd_type="group", name=joint_group))
                    deadline = time.monotonic() + 2.0
                    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
                        time.sleep(0.005)
                    if not future.done():
                        raise TimeoutError("timed out retrieving Interbotix joint limits")
                    info = future.result()
                    if info is None or info.num_joints != len(JOINT_NAMES):
                        raise RuntimeError(
                            f"expected six joints in group {joint_group!r} for IK")
                    indices = {
                        canonical_joint_name(name): i
                        for i, name in enumerate(info.joint_names)
                    }
                    if any(name not in indices for name in JOINT_NAMES):
                        raise RuntimeError(
                            "Interbotix joint-info response does not match vx300s joint order")
                    ordered = [indices[name] for name in JOINT_NAMES]
                    ik_limits = (
                        [info.joint_lower_limits[i] for i in ordered],
                        [info.joint_upper_limits[i] for i in ordered],
                        [info.joint_velocity_limits[i] for i in ordered],
                    )

                # Solve the vx300s IK using the Interbotix kinematics model and current joint limits.
                joint_goal, reason = solve_vx300s_ik(
                    req["position"], req["seed"], ik_limits)
                resp = {
                    "ok": True,
                    "reachable": joint_goal is not None,
                    "joint_goal": joint_goal,
                    "reason": reason,
                }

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
