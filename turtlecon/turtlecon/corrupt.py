#!/usr/bin/env python3
import rclpy
import sys
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

import random
from geometry_msgs.msg import Twist

"""
(Based on Hw1 description)
Subscribes to a topic called pure_cmd_vel of type geometry_msgs/msg/Twist
For every pure_cmd_vel message receives publishes a corrupted version:
    Gaussian Noise is added independently to the linear and rotational velocities
    The noise is zero mean, with standard deviation proportional to noise_coefficient * |velocity|
    The noise_coefficient is a parameter that defaults to 0.05
"""

class corrupt(Node):
    def __init__(self):
        super().__init__('corrupt')
        self.declare_parameter('noise_coefficient', 0.05)
        self.noise_coefficient = self.get_parameter('noise_coefficient').value 

        self.subscription = self.create_subscription(Twist, 'pure_cmd_vel', self.callback, 10)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

    def callback(self, msg):
        corrupted = Twist()
        corrupted.linear.x = self.noisy(msg.linear.x)
        corrupted.linear.y = self.noisy(msg.linear.y) #turtle bot cannot do this
        corrupted.linear.z = self.noisy(msg.linear.z) #zero in 2D

        corrupted.angular.x = self.noisy(msg.angular.x) #zero in 2D
        corrupted.angular.y = self.noisy(msg.angular.y) #zero in 2D
        corrupted.angular.z = self.noisy(msg.angular.z)

        self.publisher.publish(corrupted)

    def noisy(self, value):
        sigma = self.noise_coefficient * abs(value)
        result = value + random.gauss(0.0, sigma)
        return result

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = corrupt()

            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

if __name__ == '__main__':
    main(sys.argv)