# Driving the rover from Gazebo

Launch the simulation from a terminal in the workspace.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch tracked_robot_bringup simulation_bringup.launch.py
```

Click the Gazebo 3D scene to give it keyboard focus and make sure the simulation is playing. If the GUI has no Key Publisher, add **Key Publisher** once from the plugin menu. Hold a physical arrow key to drive. Use **Space** to request a stop.

| Key | Qt key code | Forward speed (m/s) | Yaw rate (rad/s) |
|---|---:|---:|---:|
| Up | 16777235 | 0.60 | 0 |
| Down | 16777237 | -0.60 | 0 |
| Left | 16777234 | 0 | 0.70 |
| Right | 16777236 | 0 | -0.70 |
| Space | 32 | 0 | 0 |

Each keypress sends a complete command. Left and Right turn in place. The table gives rescue-tunnel speeds. The empty and test worlds use 0.30 m/s for forward and reverse.

Holding a key relies on desktop keyboard repeat. Releasing the key stops the repeats. The manual command expires after 0.5 seconds of simulation time. With no fresh navigation command, the drive controller ramps toward zero. Space explicitly requests zero through the same acceleration limiter.

## Trace one Up press

1. **Input.** Gazebo's Key Publisher emits the integer 16777235 on Gazebo Transport topic `/keyboard/keypress`.
2. **Mapping.** A TriggeredPublisher system in the world SDF matches that integer and publishes a Gazebo Twist on `/cmd_vel`. Its forward component in the tunnel is 0.60 m/s and its yaw rate is zero.
3. **Transport.** The parameter bridge reads `src/tracked_robot_gazebo/config/bridge.yaml` on launch. Its one-way command entry translates the Gazebo Twist into a ROS `geometry_msgs/msg/Twist` on ROS topic `/cmd_vel`. Gazebo and ROS each have their own topic graph.
4. **Drive policy.** The ROS `track_drive_controller` selects fresh manual input ahead of navigation, checks the emergency stop, limits acceleration and speed, and sends a timestamped Twist to `/diff_drive_controller/cmd_vel`.
5. **Actuation and feedback.** The differential drive controller converts forward and yaw velocities into wheel velocities for the two sides. Gazebo simulates wheel contact and chassis motion. Wheel odometry estimates movement from the joints. The model's world pose measures how far the chassis actually travelled, including slip.

## Troubleshooting cheat sheet

Run the checks in order with the simulation playing. Source the workspace in each ROS terminal. Keep an echo command running and give focus back to Gazebo to press a key. Ctrl+C in the listener terminal ends that check.

| Check | Command | What to look for |
|---|---|---|
| GUI received the key | `gz topic -e -t /keyboard/keypress` | Up prints 16777235. If silent, check focus and Key Publisher. |
| World translated it | `gz topic -e -t /cmd_vel` | Up prints a positive linear x. If silent, check the loaded world and its key code. |
| Bridge forwarded it | `ros2 topic echo /cmd_vel` | Same forward speed on ROS. If silent here alone, inspect the bridge direction and message types and relaunch. |
| Controller selected it | `ros2 topic echo /diff_drive_controller/cmd_vel` | Hold Up and watch for nonzero twist.linear.x. Check for an engaged emergency stop, stale input, or a paused clock if it stays zero. |
| Controllers are running | `ros2 control list_controllers` | Expect both diff_drive_controller and joint_state_broadcaster to be active. |
| Wheels respond | `ros2 topic echo /odom` | Watch the pose change as the wheels roll. |
| Chassis moves | `gz model -m tracked_robot -p` | Compare position and yaw before and after holding a key. A chase camera can keep the rover centered even as it travels. |

## Change or add a key

Read its integer with the first check. In `src/tracked_robot_gazebo/scripts/generate_worlds.py`, edit the bindings in `keyboard_plugins()`. Each row is a key code, a forward velocity and a yaw rate. For example, a positive forward speed together with a positive yaw rate gives a forward left arc on one key. Keep the requested speeds within the limits in `src/tracked_robot_control/config/joint_limits.yaml`.

From the workspace root, regenerate the three project worlds and refresh the package. The generator rewrites the SDF files, so put any world changes you want to keep into the generator first.

```bash
python3 src/tracked_robot_gazebo/scripts/generate_worlds.py
colcon build --symlink-install --packages-select tracked_robot_gazebo
source install/setup.bash
```

Restart the launch so Gazebo loads the updated world. Additional keys that publish the same Twist on the same topic reuse the existing bridge entry.
