# Mapless navigation through an obstacle course

This ROS 2 controller guides an omnidirectional robot through a zigzag corridor, a narrow doorway and two swinging pendulums using only 2D LiDAR and pose estimates. The robot finished **all three graded runs on the physical course** at NUS (RB2301).

![Run 3 showing the robot exploring a dead end on the right, backtracking and passing through the doorway](docs/run-3.jpg)

*Run 3, traced from video. After circling in a dead end (5), the robot moved left as the revisit penalty grew and found the doorway (7).*

https://github.com/user-attachments/assets/39814a2e-61b2-4764-86f6-dc2958f6b3c4

## How it works

I designed the [direction scoring function and sideways clearance checks](src/rb2301_fp/rb2301_fp/obstacle_course_reactive.py#L540-L641) for the reactive controller.

- **Choose a direction.** Score 16 directions by progress toward the goal, open space and unexplored ground. Penalise routes that pass near previous positions.
- **Line up with gaps.** When the straight path clips a doorpost, test sideways shifts in 2 cm steps, up to 12 cm either way. Reject shifts the robot cannot reach.
- **Time the crossing.** [Compare LiDAR scans](src/rb2301_fp/rb2301_fp/obstacle_course_reactive.py#L403-L538) to detect motion. After the pendulum passes or the timer expires, cross only if the path is clear.

## Performance

| Test | Result |
| --- | --- |
| Time to clear a narrow gap (one 2D test layout, noiseless LiDAR) | 62.4 s → 21.2 s with sideways shifts |
| Jetson Nano control loop | 5–6 Hz → about 20 Hz by checking only the current direction between decisions |

## Run in Gazebo

Requires Ubuntu, ROS 2 Jazzy, Gazebo Harmonic, `ros-jazzy-ros-gz`, `xacro`, `colcon` and NumPy. Start both terminals in the repository root.

**Terminal 1** · Build and launch a randomised course.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch rb2301_gz fp_gazebo.launch.py x:=0.0 y:=0.0
```

**Terminal 2** · Once the robot appears, run the reactive controller directly. The bundled `fp.sh` starts the earlier grid planner.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 src/rb2301_fp/rb2301_fp/obstacle_course_reactive.py
```

The swinging obstacles in this Gazebo world have collisions disabled. Check crossing clearance visually.
