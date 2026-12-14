# Track 3 PID / Pure Pursuit controller (v5.2)

This ROS 2 Humble package contains the uploaded Track 3 PID controller, its v5.2 parameter profile, keyboard teleoperation utility, and an optional IPS/IMU TF broadcaster.

It is kept separate from the repository's previously evaluated V848 controller. The historical V848 results in the project report do **not** validate this PID v5.2 package.

## Included

- `pid_controller_node.py`: Pure Pursuit steering, speed PID with feedforward, stale-TF handling, latency compensation, loop tracking, and automatic stop after 10 laps.
- `config/pid_track3_v5_2.yaml`: uploaded controller parameters, pointing to the corrected Track 3 velocity-profile CSV.
- `waypoints/Track3_FBX_Corrected_Velocity_Profile.csv`: packaged copy of the repository's 714-point corrected velocity profile.
- `track3_tf_broadcaster.py`: optional TF publisher combining IPS position and IMU orientation.
- `teleop_keyboard.py`: keyboard teleoperation for `f1tenth_1`.

The visualization is in [figures/Track3_Corrected_Velocity_Profile.png](../../../figures/Track3_Corrected_Velocity_Profile.png).

## Build (ROS 2 Humble)

From the repository root:

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select track3_pid_controller
source install/setup.bash
```

Start the AutoDRIVE Unity simulator and the existing AutoDRIVE bridge first. The controller expects:

- `/autodrive/f1tenth_1/ips`
- `/autodrive/f1tenth_1/imu`
- `/autodrive/f1tenth_1/steering_command`
- `/autodrive/f1tenth_1/throttle_command`
- TF from `map` to `f1tenth_1`

Then launch:

```bash
ros2 launch track3_pid_controller track3_pid_controller.launch.py
```

The launch file resolves the packaged CSV to an absolute path, independent of the shell's working directory.

## TF publisher warning

The default launch keeps `use_standalone_tf:=false`. The active bridge already publishes `map -> f1tenth_1` using the simulator packet timestamp. Do not run two publishers for the same TF edge.

Only use the optional broadcaster after disabling the bridge's `map -> f1tenth_1` publication:

```bash
ros2 launch track3_pid_controller track3_pid_controller.launch.py use_standalone_tf:=true
```

## Keyboard teleoperation

Stop the autonomous PID node before starting manual teleoperation; both publish to the same command topics.

```bash
ros2 run track3_pid_controller teleop_keyboard
```

Keys: W/S throttle, A/D steering, Q center steering, E zero throttle, X zero throttle and steering.

## Safety and testing

- The YAML keeps the supplied conservative values, including `base_speed: 0.6` and `max_throttle: 0.035`.
- The controller stops after 10 detected laps.
- Validate all parameters and behavior in the simulator before relying on this controller. This package is not certified for a physical vehicle.
