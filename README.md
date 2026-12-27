# Autonomous Rover Navigation & Manipulation (ROS 2)

A self-directed ROS 2 project in two parts: a rover that patrols a map on its own, and a 4-joint arm driven by an inverse kinematics solver I derived by hand.

## Q_1 – Waypoint patrol with Nav2

`Q_1/waypoint_patrol.py` is a ROS 2 node that sends the rover on a patrol through three map goals, each with its own heading, using Nav2's `FollowWaypoints` action.

- Builds each goal as a `PoseStamped` in the `map` frame, converting the heading angle into a quaternion
- Logs progress as the rover reaches each waypoint, using the action's feedback
- Reports any missed waypoints when the patrol ends

It runs on top of a navigation stack set up with AMCL localisation and Nav2 path planning.

## Q_2 – Closed-form inverse kinematics for a 4-joint arm

`Q_2/custom_ik.py` computes the joint angles that place the arm's end effector at a target point (x, y, z), then sends them to the arm controller.

- **Base rotation:** `atan2(y, x)` points the arm at the target
- **Shoulder and elbow:** solved in the arm's vertical plane with the law of cosines (elbow-up solution)
- **Wrist:** set so the end effector stays horizontal
- **Reachability check:** targets outside the reachable range are rejected before anything moves
- **Execution:** the angles go to `/arm_controller/follow_joint_trajectory` as a single trajectory point reached in 4 s

I wrote this solver after MoveIt 2's planning failed on this arm.

Arm dimensions used: shoulder height 0.075 m, upper arm 0.20 m, forearm 0.25 m, wrist to end effector 0.175 m.

## Running

```bash
# Patrol (with Nav2 and the map already running)
python3 Q_1/waypoint_patrol.py

# Move the arm to a target point in metres (default: 0.25 0.1 0.15)
python3 Q_2/custom_ik.py 0.25 0.1 0.15
```

Built with ROS 2, Nav2, Python (rclpy).
