# RoboPilot – Autonomous Mobile Robot

## 1. Introduction

RoboPilot is a small robotics simulation project developed using Python and PyBullet.

The objective is to simulate a differential-drive mobile robot capable of moving autonomously in an environment containing an obstacle.

The robot calculates a path to reach a target position and follows it using wheel control and odometry.

## 2. Objectives

- Simulate a differential-drive robot.
- Control the robot's linear and angular velocities.
- Detect obstacles using distance sensors.
- Find a path from a starting point to a destination.
- Follow the planned path autonomously.
- Estimate the robot's position using wheel encoders.
- Compare the estimated position with the actual simulated position.

## 3. Technologies Used

- Python
- PyBullet
- NumPy
- Matplotlib
- Pytest

## 4. Project Features

### Robot Simulation

The robot is simulated in a 3D environment with gravity, a ground plane, and an obstacle.

### Differential Drive Control

The robot uses two independently controlled wheels to move forward, turn, and change direction.

### Obstacle Detection

Distance sensors measure the distance between the robot and nearby obstacles.

### Path Planning

The A* algorithm calculates a path between the starting point and the target while avoiding the obstacle.

### Path Following

The robot follows the planned waypoints using its estimated position and orientation.

### Odometry

Wheel encoder measurements are used to estimate the robot's movement.

### Visualization

Matplotlib displays the planned path, actual trajectory, estimated trajectory, and odometry error.

## 5. Project Structure

```text
RoboPilot/
├── main.py
├── mission/
│   └── metrics.py
├── navigation/
│   ├── obstacle_avoidance.py
│   ├── path_planner.py
│   └── path_follower.py
├── robotics/
│   ├── controller.py
│   ├── diff_drive.urdf
│   ├── odometry.py
│   ├── robot.py
│   └── sensors.py
├── simulation/
│   └── world.py
├── visualization/
│   ├── telemetry.py
│   └── trajectory_plotter.py
├── tests/
├── results/
│   └── trajectory_plot.png
└── README.md
```

## 6. Installation

Install Python and create a virtual environment:

```bash
python -m venv .venv
```

Install the required libraries:

```bash
pip install pybullet numpy scipy matplotlib pytest
```

## 7. Run the Project

Run the main simulation:

```bash
python main.py
```

The simulation opens the PyBullet window and starts the robot's autonomous navigation.

After the mission, a trajectory graph is saved in the `results` folder.

## 8. Test the Project

Run the tests using:

```bash
python -m pytest -v
```

## 9. Simulation Results

The robot successfully planned and followed a path around the obstacle.

Example results from one simulation:

- Planned waypoints: 51
- Position estimation error: 0.160 m
- Heading estimation error: 0.037 rad
- Telemetry samples: 45
- Destination reached successfully
  

The actual and estimated trajectories are compared using the generated graph.
### Trajectory Visualization

![RoboPilot Trajectory](trajectory_plot.png)

### Trajectory Visualization

![RoboPilot Trajectory](trajectory_plot.png)

## 10. Conclusion

This project demonstrates the basic principles of autonomous mobile robotics, including robot simulation, differential-drive control, path planning, obstacle detection, odometry, and trajectory visualization.

It provides a practical introduction to autonomous navigation using Python and PyBullet.
