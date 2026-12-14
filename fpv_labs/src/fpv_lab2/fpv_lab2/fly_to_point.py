import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped

from .flight_test.flight_state import FlightState
from .flight_test.flight_test_node import FlightTestNode
from .flight_test.handlers import HANDLERS, FlightStateHandler


class FlyToPointHandler(FlightStateHandler):

    def handle(self, node):
        if not node.status.armed:
            node.fail("Drone disarmed unexpectedly during flight")
            return

        position = node.odometry.pose.pose.position
        if node.target is None:
            node.set_target(position)

        elapsed = time.monotonic() - node.hover_started_at
        if elapsed > node.FLIGHT_TIMEOUT:
            node.get_logger().error("Flight timeout, starting landing")
            node.state = FlightState.LANDING
            return
        if elapsed < node.HOVER_DURATION or position.z < node.TAKEOFF_ALTITUDE - 0.3:
            return

        dx = node.target[0] - position.x
        dy = node.target[1] - position.y
        distance = math.hypot(dx, dy)

        if distance <= node.TOLERANCE:
            node.send_velocity(0.0, 0.0)
            node.get_logger().info(
                f"Target reached: x={position.x:.2f}, y={position.y:.2f}, error={distance:.2f} m"
            )
            node.state = FlightState.LANDING
            return

        speed = min(node.MAX_SPEED, distance)
        node.send_velocity(speed * dx / distance, speed * dy / distance)


class FlyToPointNode(FlightTestNode):

    HOVER_DURATION = 10.0
    FLIGHT_TIMEOUT = 90.0
    MAX_SPEED = 0.5
    TOLERANCE = 0.2

    def __init__(self):
        super().__init__()
        self.offset_x = self.declare_parameter("dx", 8.2).value
        self.offset_y = self.declare_parameter("dy", -0.4).value
        self.target = None
        self.velocity_publisher = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self._handlers = {**HANDLERS, FlightState.HOVERING: FlyToPointHandler()}

    def services_ready(self):
        return super().services_ready() and self.odometry is not None

    def set_target(self, start):
        self.target = (start.x + self.offset_x, start.y + self.offset_y)
        self.get_logger().info(
            f"Start: x={start.x:.2f}, y={start.y:.2f}; "
            f"target: x={self.target[0]:.2f}, y={self.target[1]:.2f}"
        )

    def send_velocity(self, x, y):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.twist.linear.x = x
        message.twist.linear.y = y
        self.velocity_publisher.publish(message)


def main():
    rclpy.init()
    node = FlyToPointNode()
    while node.state not in (FlightState.FINISHED, FlightState.ERROR):
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
