#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from std_srvs.srv import Empty
from enum import auto, Enum

"""
(Based on Hw1 description)
This code creates a timer that runs at a fixed frequency based on a parameter called frequency that defaults to 100 Hz
Logs a DEBUG message from that timer that says "Issuing Command!" for each iteration of the timer
The timer runs until the node is terminated
"""

class State(Enum):
    STOPPED = auto()
    MOVING = auto()

class waypoint(Node):
    def __init__(self):
        super().__init__('waypoint')
        self.declare_parameter('frequency', 100)
        frequency = self.get_parameter('frequency').value
        self.seconds = 1.0 / float(frequency)

        self.create_timer(self.seconds, callback = self.debugger_callback)
        self.state = State.STOPPED
        self.toggle = self.create_service(Empty, 'toggle', callback = self.service_callback)

    def debugger_callback(self):
        if self.state == State.MOVING:
            self.get_logger().debug('Issuing Command!')

    def service_callback(self, request, response):
        if self.state == State.MOVING:
            self.state = State.STOPPED
            self.get_logger().info('Stopping.')
        else:
            self.state = State.MOVING
        return response

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = waypoint()

            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

if __name__ == '__main__':
    main()