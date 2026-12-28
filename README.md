# Autonomous Rover Navigation & Manipulation (ROS 2)

Two ROS 2 nodes, both run in Gazebo: one sends a rover on a patrol of three waypoints with Nav2, and the other moves a 4-joint arm to a target point with an inverse kinematics solver I wrote.

I built it for Session 5 (SLAM and Manipulation) of Summer of Robotics, July 2026.

## Q_1 – Waypoint patrol with Nav2

[![The rover driving through three waypoints in Gazebo, with its path on the map in RViz](docs/media/patrol.gif)](docs/media/patrol.mp4)

*In the recorded run, the rover reached all three waypoints. The blue line in RViz is its path. Sped up 14 times. Click for the full recording, or [download it](https://github.com/NileshRanjan404/SLAM-and-Manipulation/raw/main/docs/media/patrol.mp4) (4 min 49 s, 6 MB).*

`Q_1/waypoint_patrol.py` sends the rover through three map goals, each with its own heading, using Nav2's `FollowWaypoints` action.

- Builds each goal as a `PoseStamped` in the `map` frame, converting the heading angle into a quaternion
- Logs progress as the rover reaches each waypoint, using the action's feedback
- Reports any missed waypoints when the patrol ends

AMCL localises the rover on a saved map, and Nav2 plans the path between waypoints.

## Q_2 – Closed-form inverse kinematics for a 4-joint arm

[![The arm moving to its target in Gazebo and RViz](docs/media/arm.gif)](docs/media/arm.mp4)

*In the recorded run, the arm was given the target (0.25, 0.10, 0.15) m, and the controller reported success. Sped up 2 times. Click for the full recording, or [download it](https://github.com/NileshRanjan404/SLAM-and-Manipulation/raw/main/docs/media/arm.mp4) (51 s, 1 MB).*

`Q_2/custom_ik.py` computes the joint angles that place the arm's end effector at a target point (x, y, z), then sends them straight to the arm controller. It does not use MoveIt 2.

- **Base rotation:** `atan2(y, x)` points the arm at the target
- **Shoulder and elbow:** solved in the arm's vertical plane with the law of cosines (elbow-up solution)
- **Wrist:** set so the end effector stays horizontal
- **Reachability check:** targets that the arm's link lengths can't reach are rejected before anything moves
- **Execution:** the angles go to `/arm_controller/follow_joint_trajectory` as a single trajectory point to reach in 4 s

Arm dimensions used: shoulder height 0.075 m, upper arm 0.20 m, forearm 0.25 m, wrist to end effector 0.175 m.

## What is given and what I wrote

The robot models, Gazebo worlds and launch files, and the guide for setting up AMCL and Nav2, come from the [Session 5 course repo](https://github.com/RRoy4/Session5). I wrote the two nodes in this repo.

## Running

You need ROS 2 Jazzy, Gazebo and Nav2, with the course packages built and sourced in your workspace. Run each command in its own terminal.

```bash
# Patrol
ros2 launch bme_ros2_navigation spawn_robot.launch.py
ros2 launch bme_ros2_navigation navigation.launch.py
ros2 run bme_ros2_navigation_py send_initialpose
python3 Q_1/waypoint_patrol.py
```

```bash
# Arm: target point in metres (default: 0.25 0.1 0.15)
ros2 launch bme_ros2_simple_arm spawn_robot.launch.py
python3 Q_2/custom_ik.py 0.25 0.1 0.15
```

## Limitations

- The waypoints are fixed in the code and match the course map.
- The solver doesn't check joint limits or obstacles.
