# Robot-Tour-Guide

Autonomous museum tour guide system built on the **Toyota Human Support Robot (HSR)** 
using ROS Noetic. The robot navigates a predefined tour route, tracks human attention 
in real time, and measures behavioral engagement metrics throughout the interaction. 

[Demo Video](https://www.youtube.com/watch?v=EX94xZ72JVo)

## Publication
**IROS 2026** — 
Annette Masterson, Wonse Jo, Helena C. Sieh, Lionel Robert, and Dawn Tilbury. "Mixed-Agent Museum Tour Guide Design Improves Gendered Learning Outcomes and Visitor Preferences," IEEE/RSJ International Conference on Intelligent Robots & Systems, Sept. 27 - Oct. 1, 2026, PITTSBURGH, PA, USA

[Paper](https://arxiv.org/abs/2607.14468)*



---

## Repository Structure

| Package / File | Description |
|---|---|
| `hsr_navigation_pkg` | Autonomous navigation along the tour route — waypoint sequencing and movement between poster locations |
| `tour_following_pkg` | Measures physical distance to the human and tracks body pose — keeps the robot spatially aware of the visitor throughout the tour |
| `tour_tracking_pkg` | Real-time head and gaze tracking using MediaPipe — PID control loop keeps the human centered in the robot's camera feed for continuous attention monitoring |
| `hsr_main.launch` | Main launch file — starts the full tour guide system including navigation, following, and tracking nodes |
| `robot_docking_gesture_node.py` | Controls robot posture and orientation when stopped at a poster — positions the robot appropriately for each exhibit interaction |
| `robot_waypoints_2d_pose.txt` | Predefined poster locations and robot poses along the tour route (2D pose format) |
| `robot_waypoints_laser.txt` | Poster locations referenced by laser scan data for navigation |

---

## Tech Stack

`ROS Noetic` `Python` `MediaPipe` `PID Control` `Toyota HSR` `Intel RealSense` `Ubuntu`

---

## Key Features

- Autonomous waypoint navigation between exhibit posters
- Real-time head tracking with PID control for continuous gaze monitoring
- Human distance and pose estimation throughout the tour
- Button and head reaction time measurement for behavioral engagement analysis
- Gesture-based docking posture at each exhibit stop

---
