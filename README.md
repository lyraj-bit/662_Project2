# ENPM662 Project 2 - Drawing Robot

Teleoperation of a 6-DOF robot arm, recording trajectory and replicating it later.

## Features

- Forward kinematics from a DH table, including a fixed transform from frame 6 to the tool tip
- Iterative inverse kinematics using the geometric Jacobian and damped least squares
- Position control of the tool tip with a "tool pointing down" orientation constraint (5-DOF: x, y, z plus tool-axis direction)
- Keyboard teleoperation that streams joint commands to the Gazebo controller
- Joint limit handling: continuous base joint (q1), q2 restricted to [-π/2, π/2]

## Project Structure

```
proj2_ws/
└── src/
    └── assem/
        ├── config/
        │   ├── control.yaml                        # ROS2 controller parameters 
        │   └── joint_names_assem.yaml              # ROS2 controller joint names 
        ├── launch/
        │   ├── gazebo.launch.py                    # Launch Gazebo simulation
        │   ├── robot_description_publisher.py      # 
        │   └── spawn_robot_ros2.launch.py          # 
        ├── materials/
        ├── meshes/
        ├── scripts/
        │   ├── robot_kinematics.py                 # DH table, FK, Jacobian, IK
        │   ├── replication.py                      # Replays recorded trajectory
        │   └── teleop_trajectory.py                # ROS 2 teleop node
        ├── urdf/                                   # Robot description
        ├── worlds/                                 
        ├── CMakeLists.txt
        └── package.xml
```

## Requirements

- ROS 2 Humble
- Gazebo Sim and the matching `gazebo_ros` / `ros_gz` packages
- Python 3
- NumPy
- SymPy

```bash
pip install numpy
pip install sympy
```

## Build

```bash
cd ~/662_Project2/proj2_ws
colcon build
source install/setup.bash
```

## Run

1. Launch the robot in Gazebo:

   ```bash
   ros2 launch assem gazebo.launch.py
   ```

2. In a second terminal, start the teleop node:

   ```bash
   source install/setup.bash
   ros2 run assem teleop_trajectory.py
   ```

3. In a third terminal, start the replication node:

   ```bash
   source install/setup.bash
   ros2 run assem replication.py
   ```

## Controls

| Key | Action |
|-----|--------|
| `w` / `s` | Move tool +X / -X |
| `a` / `d` | Move tool +Y / -Y |
| `r` / `f` | Move tool +Z / -Z |
| `p` | Start recording trajectory/Resume |
| `o` | Pause recording |
| `q` | Stop recording and send recorded trajectory |

## Authors

Ryland Fernandez
Lyra Jaffe
Pranav Krishnamurthy

