# ENPM662 Hardware Implementation

Extension of Project 2 onto UR3e robot: Trace desired trajectory using keyboard, then replicate.

## Requirements

- Ubuntu 22.04 with ROS 2 Humble
- Universal Robots ROS 2 packages: `sudo apt install ros-humble-ur`

## Setup

From the top folder of the repository:

```bash
# UR's Gazebo simulation (not stored in this repo; clone once)
git clone -b humble https://github.com/UniversalRobots/Universal_Robots_ROS2_Gazebo_Simulation.git proj2_ws/src/ur_simulation_gazebo


source /opt/ros/humble/setup.bash
cd proj2_ws
source (exact path of setup.bash) Ex. source /home/pranav/662_Project2/proj2_ws/install/setup.bash
rosdep update
rosdep install --ignore-src --from-paths src -y -r
colcon build --symlink-install

```

Run `source install/setup.bash` from `proj2_ws` in every new terminal.

## Run in simulation

Use three terminals, in this order.

```bash
# 1. Simulation
ros2 launch ur_simulation_gazebo ur_sim_control.launch.py ur_type:=ur3e

# 2. Replay node
ros2 run assem replication.py --ros-args -p controller:=joint_trajectory_controller

# 3. Teleop
ros2 run assem teleop_trajectory.py --ros-args -p controller:=joint_trajectory_controller
```

In the teleop terminal, press Enter to move to the tool-down start pose. When you finish with `q`, teleop sends the recording to the replay node. Press Enter in the replay terminal to run it.

## Controls

Hold a movement key to move. Directions are in the UR base frame.

| Key | Action |
|-----|--------|
| `w` / `s` | +X / -X |
| `a` / `d` | +Y / -Y |
| `r` / `f` | +Z / -Z |
| `p` | Start or resume recording |
| `o` | Pause recording |
| `q` | Quit and send the recording |

Replay saves the joint positions to `trajectory.csv` in the folder you run it from. It does not reproduce pauses or original timing.

## Run on the real UR3e

## Files

Scripts are in `proj2_ws/src/assem/scripts/`.

| File | Purpose |
|------|---------|
| `teleop_trajectory.py` | Keyboard control and recording |
| `replication.py` | Replays a recorded trajectory |
| `robot_kinematics.py` | UR3e forward and inverse kinematics |

The kinematics use nominal UR3e dimensions and assume no tool. If a tool is mounted, set its offset in `T6tool`.

## Troubleshooting

| Problem | Fix |
|---------|-----|
| Package not found | Source `install/setup.bash` |
| Executable not found | `chmod +x` the script, then rebuild |
| Stuck on "Waiting for joint states and controller..." | Check that the simulation is running and the `controller` argument matches an active controller (`ros2 control list_controllers`) |
| "Rejected: unreachable or too big a jump" | Move back toward the start pose; the arm is near a limit |

## Contributors
Ryland Fernandez
Lyra Jaffe
Pranav Krishnamurthy
