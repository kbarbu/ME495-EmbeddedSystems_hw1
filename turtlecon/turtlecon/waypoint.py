#!/usr/bin/env python3
import rclpy
import sys
import math

from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from std_srvs.srv import Empty
from enum import auto, Enum

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from turtlesim_msgs.srv import TeleportAbsolute, SetPen
from turtle_interfaces.srv import LoadWaypoints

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
        self.declare_parameter('frequency', 100.0)
        self.declare_parameter('tolerance', 0.05)

        frequency = self.get_parameter('frequency').value
        self.seconds = 1.0 / frequency

        self.tolerance = self.get_parameter('tolerance').value

        self.create_timer(self.seconds, callback = self.debugger_callback)
        self.state = State.STOPPED

        self.toggle = self.create_service(Empty, 'toggle', callback = self.toggle_callback)
        self.load = self.create_service(LoadWaypoints, 'load', callback = self.load_callback)

        self.cbgroup = MutuallyExclusiveCallbackGroup()
        self.reset_client = self.create_client(Empty, 'reset', callback_group = self.cbgroup)
        self.teleport_client = self.create_client(TeleportAbsolute, 'turtle1/teleport_absolute', callback_group = self.cbgroup)
        self.pen_client = self.create_client(SetPen, 'turtle1/set_pen', callback_group = self.cbgroup)

    def debugger_callback(self):
        if self.state == State.MOVING:
            self.get_logger().debug('Issuing Command!')

    def toggle_callback(self, request, response):
        if self.state == State.MOVING:
            self.state = State.STOPPED
            self.get_logger().info('Stopping.')
        else:
            self.state = State.MOVING
        return response

    async def load_callback(self, request, response):
        self.state = State.STOPPED
        await self.reset_client.call_async(Empty.Request())

        waypoints = request.waypoints

        total_distance = 0.0
        for i in range(len(waypoints)):
            p1 = waypoints[i]
            if i + 1 >= len(waypoints):
                p2 = waypoints[0]
            else:
                p2 = waypoints[(i + 1)]
            total_distance += math.hypot(p2.x - p1.x, p2.y - p1.y)

        for i in range(len(waypoints)):
            if i + 1 >= len(waypoints):
                await self.draw_triangle(waypoints[i], waypoints[(0)])
            else:
                await self.draw_triangle(waypoints[i], waypoints[(i + 1)])

        response.distance = total_distance
        return response

    async def draw_waypoint(self, point):
        await self.pen_client.call_async(SetPen.Request(off = 1))
        await self.teleport_client.call_async(TeleportAbsolute.Request(x = point.x, y = point.y, theta = 0.0))
        await self.pen_client.call_async(SetPen.Request(r = 255, g = 255, b = 255, width = 5, off = 0))
        await self.teleport_client.call_async(TeleportAbsolute.Request(x = point.x, y = point.y, theta = 0.0))

    async def draw_line(self, p1, p2):
        x1, y1 = p1
        x2, y2 = p2
        theta = math.atan2(y2 - y1, x2 - x1)
        await self.teleport_client.call_async(TeleportAbsolute.Request(x = x2, y = y2, theta = theta))

    def triangle_vertices(self, centroid, theta):
        size = 0.5
        perp = theta + math.pi / 2
        backx = centroid.x - (size / 2) * math.cos(theta)
        backy = centroid.y - (size / 2) * math.sin(theta)

        top = (centroid.x + size * math.cos(theta), centroid.y + size * math.sin(theta))
        left = (backx + (size / 2) * math.cos(perp), backy + (size / 2) * math.sin(perp))
        right = (backx - (size / 2) * math.cos(perp), backy - (size / 2) * math.sin(perp))

        return top, left, right

    async def draw_triangle(self, point, next_point):
        theta = math.atan2(next_point.y - point.y, next_point.x - point.x)
        top, left, right = self.triangle_vertices(point, theta)

        await self.draw_waypoint(point)

        await self.pen_client.call_async(SetPen.Request(off = 1))
        await self.teleport_client.call_async(TeleportAbsolute.Request(x = left[0], y = left[1], theta = theta))

        await self.pen_client.call_async(SetPen.Request(r = 255, g = 255, b = 255, width = 2, off = 0))
        await self.draw_line(left, top)
        await self.draw_line(top, right)
        await self.draw_line(right, left)

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = waypoint()

            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

if __name__ == '__main__':
    main(sys.argv)