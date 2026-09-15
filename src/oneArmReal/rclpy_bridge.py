#!/usr/bin/env python3
# ROS2 rclpy bridge for the RealRobotROS2 reactor.
#
# Runs under the system Python (3.8) that ROS2 Galactic's rclpy is compiled
# for. The LF federate itself runs under a newer Python (>=3.10, required by
# the LF Python target) where rclpy's C extension isn't available, so this
# process is spawned as a subprocess and talked to over stdin/stdout: one
# JSON request per line in, one JSON response per line out.
#
# Usage: rclpy_bridge.py <robot_name> <joint_group>

import json
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from interbotix_xs_msgs.msg import JointGroupCommand

JOINT_NAMES = ["waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate"]


def main():
    robot_name, joint_group = sys.argv[1], sys.argv[2]
    latest_state = {}

    rclpy.init(args=None)
    node = Node(f"lf_{robot_name}_bridge")
    pub_cmd = node.create_publisher(JointGroupCommand, f"/{robot_name}/commands/joint_group", 10)

    def on_joint_state(msg):
        for name, pos, vel in zip(msg.name, msg.position, msg.velocity):
            latest_state[name] = (pos, vel)

    node.create_subscription(JointState, f"/{robot_name}/joint_states", on_joint_state, 10)

    print(f"[rclpy_bridge] ready for '{robot_name}'", file=sys.stderr, flush=True)

    for line in sys.stdin:
        req = json.loads(line)
        op = req["op"]

        if op == "read_state":
            rclpy.spin_once(node, timeout_sec=0)
            pos = [None] * 6
            vel = [None] * 6
            for i, name in enumerate(JOINT_NAMES):
                if name in latest_state:
                    pos[i], vel[i] = latest_state[name]
            resp = {"pos": pos, "vel": vel}

        elif op == "command":
            msg = JointGroupCommand()
            msg.name = joint_group
            msg.cmd = [float(x) for x in req["cmd"]]
            pub_cmd.publish(msg)
            resp = {"ok": True}

        elif op == "shutdown":
            print(json.dumps({"ok": True}), flush=True)
            break

        else:
            resp = {"ok": True}

        print(json.dumps(resp), flush=True)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
