"""
Controls a turtle in turtlesim to follow waypoints while tracing its path.

Runs a timer at a fixed frequency that steers the turtle toward the current waypoint and then after
all other waypoints, looping back to start once finished.
Waypoints are loaded with a load service and then isosceles triangles are drawn pointing towards
the next waypoint in the list. This also Tracks the turtle's actual distance traveled and publishes
an error metric once per loop.

PUBLISHERS:
+ pure_cmd_vel (geometry_msgs/msg/Twist) - steers the turtle toward the current target waypoint
+ /loop_metrics (turtle_interfaces/msg/ErrorMetric) - published once per loop based on how well the
turtle did that iteration

SUBSCRIBERS:
+ pose (turtlesim_msgs/msg/Pose) - the turtle's current position and orientation

SERVICES:
+ toggle (std_srvs/srv/Empty) - toggles the node between MOVING and STOPPED states
+ load (turtle_interfaces/srv/LoadWaypoints) - loads a new set of waypoints, draws them,
and returns the total straight-line distance of one loop

CLIENTS:
+ reset (std_srvs/srv/Empty) - resets the turtlesim to its initial state
+ teleport_absolute (turtlesim_msgs/srv/TeleportAbsolute) - used to draw waypoints and position the
turtle
+ set_pen (turtlesim_msgs/srv/SetPen) - controls the pen while making waypoints and triangles

Parameters:
+ frequency (float) - control timer frequency in Hz
+ tolerance (float) - the distance to count the waypoint as visited

"""

from enum import auto
from enum import Enum
import math
import sys

from geometry_msgs.msg import Twist
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from turtle_interfaces.msg import ErrorMetric
from turtle_interfaces.srv import LoadWaypoints
from turtlesim_msgs.msg import Pose
from turtlesim_msgs.srv import SetPen
from turtlesim_msgs.srv import TeleportAbsolute


class State(Enum):
    """Sets the state of the turtle to MOVING OR STOPPED used in toggle."""

    STOPPED = auto()
    MOVING = auto()


class waypoint(Node):
    """Goes through a list of waypoints while tracing the path and the tracking error."""

    def __init__(self):
        super().__init__('waypoint')
        self.declare_parameter('frequency', 100.0)
        self.declare_parameter('tolerance', 0.05)

        frequency = self.get_parameter('frequency').value
        self.seconds = 1.0 / frequency

        self.tolerance = self.get_parameter('tolerance').value

        self.create_timer(self.seconds, callback=self.debugger_callback)
        self.state = State.STOPPED

        self.toggle = self.create_service(Empty, 'toggle', callback=self.toggle_callback)
        self.waypoints = []
        self.current = 0
        self.load = self.create_service(LoadWaypoints, 'load', callback=self.load_callback)

        self.cbgroup = MutuallyExclusiveCallbackGroup()
        self.reset_client = self.create_client(Empty, 'reset', callback_group=self.cbgroup)
        self.teleport_client = self.create_client(
            TeleportAbsolute, 'teleport_absolute', callback_group=self.cbgroup
        )
        self.pen_client = self.create_client(SetPen, 'set_pen', callback_group=self.cbgroup)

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

        # Found to work best with the exmaple waypoints to give smallest error
        self.step = 1.0
        self.turn = 7.5

    def debugger_callback(self):
        """
        Callbacks to timer, tiggers by the amount of Hz set by frequency.

        When the turtle is moving it will draw the line and move accordingly, otherwise it stops
        """
        if self.state == State.MOVING:
            self.get_logger().debug('Issuing Command!')
            self.pen_client.call_async(SetPen.Request(r=255, g=255, b=255, width=2, off=0))
            self.mover()
        else:
            self.pen_client.call_async(SetPen.Request(off=1))
            return

    def mover(self):
        """
        Move the turtle toward the target waypoint and publish the Twist to pure_cmd_vel.

        Targets the next waypoint if the turtle is within the tolerance distance
        Publishes an ErrorMetric message once the loop is completed
        """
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
                msg.time = (
                    self.moved + float(self.get_clock().now().nanoseconds - self.moving) / 10**9
                )

                self.error_publisher.publish(msg)
                self.current = self.current + 1
            else:
                self.current = self.current + 1
            target = self.waypoints[self.current]
            distance = math.hypot(target.x - self.pose_x, target.y - self.pose_y)

        theta = math.atan2(target.y - self.pose_y, target.x - self.pose_x)

        turtle_twist = Twist()
        # Simiar to RRT, the turtle moves at a set step amount unless that distance is < tolerance
        turtle_twist.linear.x = min(distance, self.step)
        # Using the current pose theta, this calculates the difference
        # and scales it to point toward the next waypoint, otherwise it doesn't turn
        turtle_twist.angular.z = self.turn * (theta - self.pose_theta)
        self.publisher.publish(turtle_twist)

    def toggle_callback(self, request, response):
        """
        Callbacks to toggle, changes the state of the turtle.

        Args:
            request (Empty.Request): .
            response (Empty.Response): used as return.

        Returns:
            The response object with no changes

        """
        if self.state == State.MOVING:
            self.state = State.STOPPED
            self.get_logger().info('Stopping.')
            # total seconds spent previously MOVING
            self.moved += float(self.get_clock().now().nanoseconds - self.moving) / 10**9
            self.publisher.publish(Twist())
        else:
            if len(self.waypoints) == 0:
                self.state = State.STOPPED
                self.get_logger().error('No waypoints loaded. Load them with the "load" service')
            else:
                self.state = State.MOVING
                # timestamp when the turtle started MOVING
                self.moving = self.get_clock().now().nanoseconds
        return response

    def pos_callback(self, msg):
        """
        Callbacks to pose, and updates the stored pose.

        If the turtle is MOVING it adds the acutal distance traveled from the previous pose.

        Args:
            msg (Pose): the turtle's current position and orientation.

        """
        if self.state == State.MOVING:
            self.actual_distance += math.hypot(msg.x - self.last_pose.x, msg.y - self.last_pose.y)

        self.last_pose = msg
        self.pose_x = msg.x
        self.pose_y = msg.y
        self.pose_theta = msg.theta

    async def load_callback(self, request, response):
        """
        Callbacks to load, resets values, draws waypoints, and draws triangles.

        Args:
            request (Empty.Request): contains the array of waypoints to load.
            response (Empty.Response): the total loop distance.

        Returns:
            The response with the total loop distance

        """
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

        # Calculates the total distance from the waypoint list
        total_distance = 0.0
        for i in range(len(self.waypoints)):
            p1 = self.waypoints[i]
            if (i + 1) >= len(self.waypoints):
                p2 = self.waypoints[0]
            else:
                p2 = self.waypoints[(i + 1)]
            total_distance += math.hypot(p2.x - p1.x, p2.y - p1.y)

        # Draws the trianges around each waypoint
        for i in range(len(self.waypoints)):
            if (i + 1) >= len(self.waypoints):
                await self.draw_triangle(self.waypoints[i], self.waypoints[(0)])
            else:
                await self.draw_triangle(self.waypoints[i], self.waypoints[(i + 1)])

        # Calculate the angle to point toward
        # the next waypoint when at the beginning before starting
        if len(self.waypoints) > 1:
            pointer = math.atan2(
                self.waypoints[1].y - self.waypoints[0].y,
                self.waypoints[1].x - self.waypoints[0].x,
            )
        else:
            pointer = 0.0
        await self.pen_client.call_async(SetPen.Request(off=1))
        await self.teleport_client.call_async(
            TeleportAbsolute.Request(x=self.waypoints[0].x, y=self.waypoints[0].y, theta=pointer)
        )

        self.total_distance = total_distance
        response.distance = total_distance
        return response

    async def draw_waypoint(self, point):
        """
        Mark a waypoint location with a dot.

        Teleports to the point with the pen up, sets the pen down, and teleports to the same point

        Args:
          point (geometry_msgs/msg/Point): the waypoint location to mark.

        """
        await self.pen_client.call_async(SetPen.Request(off=1))
        await self.teleport_client.call_async(
            TeleportAbsolute.Request(x=point.x, y=point.y, theta=0.0)
        )
        await self.pen_client.call_async(SetPen.Request(r=255, g=255, b=255, width=5, off=0))
        await self.teleport_client.call_async(
            TeleportAbsolute.Request(x=point.x, y=point.y, theta=0.0)
        )

    async def draw_line(self, p1, p2):
        """
        Draw a line from p1 to p2, assumes the turtle is at p1.

        Args:
          p1 (tuple): the (x, y) starting point
          p2 (tuple): the (x, y) ending point

        """
        x1, y1 = p1
        x2, y2 = p2
        theta = math.atan2(y2 - y1, x2 - x1)
        # draws a line by teleporting in the direction of theta
        await self.teleport_client.call_async(TeleportAbsolute.Request(x=x2, y=y2, theta=theta))

    def triangle_vertices(self, centroid, theta):
        """
        Find the three vertices of an isosceles triangle pointing along with theta.

        Args:
          centroid (geometry_msgs/msg/Point): the waypoint or the triangle's centroid
          theta (float): the angle in radians that the triangle points towards

        Returns:
          A 3 tuples of (x, y) pairs (top, left, right) vertices

        """
        # Side length of the triangle
        size = 0.5
        # Direction perpendicular to theta
        perp = theta + math.pi / 2
        # Midpoint of the base
        backx = centroid.x - (size / 2) * math.cos(theta)
        backy = centroid.y - (size / 2) * math.sin(theta)

        # Each vertex with the top being along theta
        top = (centroid.x + size * math.cos(theta), centroid.y + size * math.sin(theta))
        left = (backx + (size / 2) * math.cos(perp), backy + (size / 2) * math.sin(perp))
        right = (backx - (size / 2) * math.cos(perp), backy - (size / 2) * math.sin(perp))

        return top, left, right

    async def draw_triangle(self, point, next_point):
        """
        Physically draws an isosceles triangle at a given waypoint pointed toward the next point.

        Args:
          point (geometry_msgs/msg/Point): the current waypoint to draw around
          next_point (geometry_msgs/msg/Point): the next point to point the triangle towards

        """
        theta = math.atan2(next_point.y - point.y, next_point.x - point.x)
        top, left, right = self.triangle_vertices(point, theta)

        await self.draw_waypoint(point)

        await self.pen_client.call_async(SetPen.Request(off=1))
        await self.teleport_client.call_async(
            TeleportAbsolute.Request(x=left[0], y=left[1], theta=theta)
        )

        # Draw all 3 sides of the triangle
        await self.pen_client.call_async(SetPen.Request(r=255, g=255, b=255, width=2, off=0))
        await self.draw_line(left, top)
        await self.draw_line(top, right)
        await self.draw_line(right, left)


def main(args=None):
    """Start the node."""
    try:
        with rclpy.init(args=args):
            node = waypoint()

            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
