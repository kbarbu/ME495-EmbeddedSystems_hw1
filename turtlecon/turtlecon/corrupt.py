"""
Adds Gaussian noise to corrupt incoming velocity, forwarding pure_cmd_vel to cmd_vel.

PUBLISHERS:
+ cmd_vel (geometry_msgs/msg/Twist) - used by the turtle to execute velocity commands

SUBSCRIBERS:
+ pure_cmd_vel (geometry_msgs/msg/Twist) - uncorrupted velocity by the waypoint node before noise

Parameters:
+ noise_coefficient (float) - Scales the standard deviation of the Gaussian noise

"""

import random
import sys

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class corrupt(Node):
    """Publishes movement geometry_msgs/msg/Twist which is corrupted by Gaussian Noise."""

    def __init__(self):
        super().__init__('corrupt')
        self.declare_parameter('noise_coefficient', 0.05)
        self.noise_coefficient = self.get_parameter('noise_coefficient').value

        self.subscription = self.create_subscription(Twist, 'pure_cmd_vel', self.callback, 10)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

    def callback(self, msg):
        """
        Respond to the pure_cmd_vel subcription.

        Corrupts a Twist and publishes to cmd_vel

        Args:
          msg (Twist): a Twist that is modified with noise and then published

        """
        corrupted = Twist()
        corrupted.linear.x = self.noisy(msg.linear.x)
        corrupted.linear.y = self.noisy(msg.linear.y)  # turtle bot cannot do this
        corrupted.linear.z = self.noisy(msg.linear.z)  # zero in 2D

        corrupted.angular.x = self.noisy(msg.angular.x)  # zero in 2D
        corrupted.angular.y = self.noisy(msg.angular.y)  # zero in 2D
        corrupted.angular.z = self.noisy(msg.angular.z)

        self.publisher.publish(corrupted)

    def noisy(self, value):
        """
        Create a random value for noise based on a Gaussian distribution.

        Args:
          value (float): uses the position from a Twist and modifies the value.

        Returns:
           A noisy value.

        """
        sigma = self.noise_coefficient * abs(value)
        result = value + random.gauss(0.0, sigma)
        return result


def main(args=None):
    """Start the node."""
    try:
        with rclpy.init(args=args):
            node = corrupt()

            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
