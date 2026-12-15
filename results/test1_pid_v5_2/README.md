# Track 3 — PID v5.2 10-lap rosbag

This is a separate telemetry record for the single-vehicle ROS 2 PID/Pure Pursuit v5.2 controller. Do not combine these results with the V848 endurance results documented at the repository root: they are different controller runs.

## External links

- [ROS bags Google Drive folder](https://drive.google.com/drive/u/2/folders/1F7oqfcxfNYQXqNkDvdumoMUDKBw46IeZ)
- [Project demonstration video on YouTube](https://youtu.be/O_Qx3UI3dBI)

## Recording

- Bag database: `track3_10laps_0.db3`
- Storage: SQLite3
- Duration: 738.007681355 s (12 min 18.008 s)
- Messages: 58,898
- Topics: 5
- Vehicle: `f1tenth_1`
- IPS/IMU samples: 3,159 each (about 4.28 Hz)
- Steering/throttle command samples: 7,339 each

See [rosbag_info.txt](rosbag_info.txt), [topic counts](rosbag_topic_counts.json), and [metadata.yaml](metadata.yaml).

## Lap reconstruction

The bag does not contain a dedicated lap-event or `/rosout` topic. Lap crossings were reconstructed from the recorded IPS positions using the PID controller's configured lap-tracking values:

- `lap_trigger_radius = 0.45 m`
- `lap_exit_radius_factor = 4.0`, giving an exit radius of 1.8 m
- `min_lap_time = 8.0 s`
- `max_laps = 10`

The reconstruction finds 10 completed crossings. The first interval is 76.418 s; subsequent intervals are approximately 68.6–69.1 s. The fastest reconstructed interval is 68.646 s (Lap 10). See [lap_times.csv](lap_times.csv).

At the tenth crossing (about 696.549 s after the first IPS sample), steering and throttle commands transition to zero about 0.06 s later. The remaining 415 command samples for each topic are zero, over approximately 41.3 s of the recording. This is consistent with the controller's 10-lap auto-stop behavior.

Lap times are approximate because IPS is sampled at about 4.28 Hz; crossing time is quantized to the nearest recorded pose.

## Evidence limitations

This bag records commanded steering and throttle, IPS position, IMU, and TF. It does not include a map, LiDAR, camera, collision-event topic, or ROS log topic. Therefore, this bag supports the 10-lap/auto-stop analysis but cannot independently prove that the vehicle completed the run without touching a wall. Use the simulator video or collision ground-truth evidence for that criterion.

## Replay

Run replay in an isolated ROS domain, with the live simulator and controller stopped:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1
ros2 bag info <bag-folder>
ros2 bag play <bag-folder>
```
