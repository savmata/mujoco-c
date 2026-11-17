# ROS2 publisher to simulate a virtual object in the robots world space.
# The virtual object is a simple ball that moves in a straight line through the robots world space.
#
# This node creates a trajectory for the virtual object and publishes the position of the
# virtual object to a ROS2 topic with a specified frequency.
# These published positions can then be used by the robot to follow the virtual object
# in its world space, assuming the published coordinates are in the same frame.

import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point


def main():
    entity_name = "virtual_object"

    rclpy.init(args=None)
    node = Node(f"lf_{entity_name}_virtual_object")
    pub_virtual_object = node.create_publisher(
        Point, f"/{entity_name}/position", 10)

    def publish_virtual_object():
        rate = node.create_rate(10)  # Publish at 10 Hz

        x_position_offset = 0.0

        while rclpy.ok():
            # Create a simple trajectory for the virtual object
            # TODO: Replace with a possibility to input a start location,
            # end location and total travel time.
            # Then generate the trajectory based on those parameters.
            x_position = 0.5 + x_position_offset  # Example: linear motion in x direction
            y_position = 0.0  # Fixed y position for now
            z_position = 0.5  # Fixed z position for now

            # Create a ROS2 message to represent the virtual object's position
            # Assuming a Point message type
            msg = Point()
            msg.x = x_position
            msg.y = y_position
            msg.z = z_position

            x_position_offset += 0.1  # Move the virtual object in the x direction

            pub_virtual_object.publish(msg)
            rate.sleep()

    # Start the publishing thread
    publish_thread = threading.Thread(target=publish_virtual_object)
    publish_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Wait for publisher thread to finish before shutting the node down
        publish_thread.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
