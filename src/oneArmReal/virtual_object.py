# ROS2 publisher to simulate a virtual object in the robots world space.
# The object moves linearly from configurable start coordinates to end coordinates.
#
# This node creates a trajectory for the virtual object and publishes the position of the
# virtual object to a ROS2 topic with a specified frequency.
# These published positions can then be used by the robot to follow the virtual object
# in its world space, assuming the published coordinates are in the same frame.

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point

from visualization_msgs.msg import Marker

def main():
    entity_name = "virtual_object"

    rclpy.init(args=None)
    node = Node(f"lf_{entity_name}_virtual_object")
    pub_virtual_object = node.create_publisher(
        Point, f"/{entity_name}/position", 10)

    marker_pub = node.create_publisher(Marker, "/virtual_object/marker", 10)

    start = tuple(
        node.declare_parameter(name, default).value
        for name, default in (("start_x", 0.5), ("start_y", 0.0), ("start_z", 0.5))
    )
    end = tuple(
        node.declare_parameter(name, default).value
        for name, default in (("end_x", 0.5), ("end_y", 0.3), ("end_z", 0.5))
    )
    travel_time = node.declare_parameter("travel_time", 10.0).value
    repeat = node.declare_parameter("repeat", False).value
    if not math.isfinite(travel_time) or travel_time <= 0:
        raise ValueError("travel_time must be a finite value greater than zero")
    if not all(math.isfinite(value) for value in start + end):
        raise ValueError("trajectory start and end coordinates must be finite")

    started_at = time.monotonic()

    def publish_position():
        elapsed = time.monotonic() - started_at
        progress = (elapsed % travel_time) / travel_time if repeat else min(
            elapsed / travel_time, 1.0
        )
        position = tuple(
            start[i] + progress * (end[i] - start[i]) for i in range(3)
        )

        # For visualization in RViz, publish a marker at the virtual object's position.
        marker = Marker()
        marker.header.frame_id = "world"  # Use the exact Fixed frame. Usually "world". Can check in rviz in global options.
        marker.header.stamp = node.get_clock().now().to_msg()
        marker.ns = "virtual_object"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.03
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.1, 0.8, 0.2, 1.0
        marker_pub.publish(marker)

        # Publish the virtual object's position to the ROS2 topic for the robot to follow.
        msg = Point()
        msg.x, msg.y, msg.z = position
        pub_virtual_object.publish(msg)

    node.create_timer(0.1, publish_position)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
