#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

"""
(Based on Hw1 description)
This code creates a timer that runs at a fixed frequency based on a parameter called frequency that defaults to 100 Hz
Logs a DEBUG message from that timer that says "Issuing Command!" for each iteration of the timer
The timer runs until the node is terminated
"""

class waypoint(Node):
    def __init__(self):
        super().__init__('waypoint')
        self.declare_parameter('frequency', 100)
        frequency = self.get_parameter('frequency').value
        self.seconds = 1.0 / float(frequency)

    def debugger(self):
        self.get_logger().debug('Issuing Command!')

# BEGIN_CITATION [1]
def main(args = None):
    rclpy.init(args = args)
# End_CITATION [1]

    node = waypoint()
    node.create_timer(node.seconds, callback = node.debugger)

    # BEGIN_CITATION [1]
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    # End_CITATION [1]

if __name__ == '__main__':
    main()