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
from turtle_interfaces.msg import ErrorMetric

from turtlesim_msgs.msg import Pose
from geometry_msgs.msg import Twist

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
        self.waypoints = []
        self.current = 0
        self.load = self.create_service(LoadWaypoints, 'load', callback = self.load_callback)

        self.cbgroup = MutuallyExclusiveCallbackGroup()
        self.reset_client = self.create_client(Empty, 'reset', callback_group = self.cbgroup)
        self.teleport_client = self.create_client(TeleportAbsolute, 'teleport_absolute', callback_group = self.cbgroup)
        self.pen_client = self.create_client(SetPen, 'set_pen', callback_group = self.cbgroup)

        self.pose_x, self.pose_y, self.pose_theta = 0.0, 0.0, 0.0
        self.last_pose = None
        self.actual_distance = 0.0
        self.position = self.create_subscription(Pose, 'pose', self.pos_callback, 10)

        self.loops = 0
        self.total_distance = 0.0
        self.moving = 0
        self.moved = 0.0
        self.publisher = self.create_publisher(Twist, 'pure_cmd_vel', 10)
        self.error_publisher = self.create_publisher(ErrorMetric, '/loop_metrics', 10)

        self.start = False

    def debugger_callback(self):
        if self.state == State.MOVING:
            self.get_logger().debug('Issuing Command!')
            self.pen_client.call_async(SetPen.Request(r = 255, g = 255, b = 255, width = 2, off = 0))
            self.mover()
        else:
            self.pen_client.call_async(SetPen.Request(off = 1))
            return

    def mover(self):
        target = self.waypoints[self.current]
        distance = math.hypot(target.x - self.pose_x, target.y - self.pose_y)

        if distance < self.tolerance:
            if (self.current + 1) >= len(self.waypoints):
                self.current = 0
                self.loops += 1

            elif self.current == 0 and self.loops > 0:
                msg = ErrorMetric()
                msg.complete_loops = self.loops
                msg.actual_distance = self.actual_distance
                msg.error = self.actual_distance - self.loops * self.total_distance
                msg.time = self.moved + float(self.get_clock().now().nanoseconds - self.moving) / 10 ** 9

                self.get_logger().info(f'Loop {msg.complete_loops}: time={msg.time:.2f}s')
                self.get_logger().info(f'error = {msg.error:.3f}m, actual distance = {msg.actual_distance:.2f}m, total distance = {self.loops * self.total_distance:.2f}m,'  )

                self.error_publisher.publish(msg)
                self.current = (self.current + 1)
            else:
                self.current = (self.current + 1)
            target = self.waypoints[self.current]
            distance = math.hypot(target.x - self.pose_x, target.y - self.pose_y)

        theta = math.atan2(target.y - self.pose_y, target.x - self.pose_x)

        turtle_twist = Twist()
        turtle_twist.linear.x = min(distance, 1.0)
        turtle_twist.angular.z = 5.0 * (theta - self.pose_theta)
        self.publisher.publish(turtle_twist)

    def toggle_callback(self, request, response):
        if self.state == State.MOVING:
            self.state = State.STOPPED
            self.get_logger().info('Stopping.')
            self.moved += float(self.get_clock().now().nanoseconds - self.moving) / 10 ** 9
        else:
            if len(self.waypoints) == 0:
                self.state = State.STOPPED
                self.get_logger().error('No waypoints loaded. Load them with the "load" service')
            else:
                self.state = State.MOVING
                self.moving = self.get_clock().now().nanoseconds
                self.start = True
        return response

    def pos_callback(self, msg):
        if self.state == State.MOVING:
            self.actual_distance += math.hypot(msg.x - self.last_pose.x, msg.y - self.last_pose.y)

        self.last_pose = msg
        self.pose_x = msg.x
        self.pose_y = msg.y
        self.pose_theta = msg.theta

    async def load_callback(self, request, response):
        self.state = State.STOPPED
        await self.reset_client.call_async(Empty.Request())

        self.waypoints = request.waypoints
        self.last_pose = None
        self.current = 0
        self.loops = 0
        self.actual_distance = 0.0
        self.total_distance = 0.0
        self.moving = 0
        self.moved = 0.0

        total_distance = 0.0
        for i in range(len(self.waypoints)):
            p1 = self.waypoints[i]
            if (i + 1) >= len(self.waypoints):
                p2 = self.waypoints[0]
            else:
                p2 = self.waypoints[(i + 1)]
            total_distance += math.hypot(p2.x - p1.x, p2.y - p1.y)

        for i in range(len(self.waypoints)):
            if (i + 1) >= len(self.waypoints):
                await self.draw_triangle(self.waypoints[i], self.waypoints[(0)])
            else:
                await self.draw_triangle(self.waypoints[i], self.waypoints[(i + 1)])

        if len(self.waypoints) > 1:
            pointer = math.atan2(self.waypoints[1].y - self.waypoints[0].y, self.waypoints[1].x - self.waypoints[0].x)
        else:
            pointer = 0.0
        await self.pen_client.call_async(SetPen.Request(off = 1))
        await self.teleport_client.call_async(TeleportAbsolute.Request(x = self.waypoints[0].x, y = self.waypoints[0].y, theta = pointer))

        self.total_distance = total_distance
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