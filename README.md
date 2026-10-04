ME450 Embedded Systems Homework 1
Author: Karissa Barbu

## Overview
A waypoint following project for ROS 2

## Instructions
1. Use ```ros2 launch turtlecon waypoints.launch.xml``` to run the code
2. The ```ros2 service call /load turtle_interfaces/srv/LoadWaypoints "{waypoints: [{x: 3.8, y: 5.5, z: 0.0}, {x: 1.4, y: 1.5, z: 0.0}, {x: 2.3, y: 9.4, z: 0.0}, {x: 7.1, y: 6.1, z: 0.0}, {x: 4.0, y: 2.7, z: 0.0}, {x: 8.1, y: 1.5, z: 0.0}]}"``` service loads waypoints for the turtle to follow
3. The ```ros2 service call /toggle std_srvs/srv/Empty {}``` starts and stops the turtle.

## Videos
4. The turtle in action. The error was ${error_metric} meters after one cycle and the cycle was completed in ${time} seconds

   ${embed video here, must show up inline in the README.md when rendered on github. Video file itself should be uploaded as a github issue and linked here, not in the repository}`

5. Here is a video when the bag is played.

   ${embed video here, must show up inline in the README.md when rendered on github. Video file itself should be uploaded as a github issue and linked here, not in the repository}`