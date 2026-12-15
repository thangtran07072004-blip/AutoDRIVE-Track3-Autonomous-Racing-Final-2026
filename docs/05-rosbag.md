# 5. ROS 2 bag (10 points)

The successful endurance run recorded an SQLite3 bag for 759.442467556 s (96.0 MiB reported), containing 92,909 messages across 13 nonempty topics. The bag includes map, TF, static TF, Global Path, LiDAR, encoders, IMU, steering/throttle feedback, command copies, endurance events and ROS logs. Command-copy messages are distinct from actual actuator feedback. The event count is 13; this is a completeness check, not by itself proof of collision absence.

Review `results/test1_endurance/rosbag_info.txt` and `rosbag_topic_counts.json`. The original bag database and metadata are to be supplied as `track3_test1_rosbag.zip` in GitHub Releases, together with checksums.

After downloading and verifying the archive:

```bash
unzip track3_test1_rosbag.zip
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1
ros2 bag info rosbag
# On an isolated ROS domain with no live simulator/controller:
ros2 bag play rosbag
```

Do not replay the bag into the live driving ROS domain. The fastest-race test has separate log and telemetry evidence; a separate bag for it is not claimed unless supplied.

## Additional recording — PID / Pure Pursuit v5.2

A second, separate single-vehicle recording was supplied for the PID v5.2 controller. It is documented under [results/test1_pid_v5_2](../results/test1_pid_v5_2/README.md). This must not be merged with or substituted for the V848 endurance result above.

The PID v5.2 SQLite3 bag contains 58,898 messages over 738.007681355 s and five topics: `/tf`, `/autodrive/f1tenth_1/ips`, `/autodrive/f1tenth_1/imu`, `/autodrive/f1tenth_1/steering_command`, and `/autodrive/f1tenth_1/throttle_command`. IPS-based reconstruction using the controller's 0.45 m trigger radius, 1.8 m exit radius and 10-lap limit finds ten lap crossings. The fastest reconstructed interval is approximately 68.646 s. Steering and throttle commands become zero immediately after the tenth crossing and remain zero for the rest of the recording.

This second bag does not contain `/map`, LiDAR, camera, collision events or `/rosout`; it therefore supports the lap-count and stop analysis but does not independently prove collision-free driving. Lap times are approximate because IPS is sampled at about 4.28 Hz. See the separate lap-time CSV and topic-count report.

## Download

[Open the ROS bags Google Drive folder](https://drive.google.com/drive/u/2/folders/1F7oqfcxfNYQXqNkDvdumoMUDKBw46IeZ)

[Original ROS bag and SHA256 checksums](../../../releases/tag/final-submission)

[Watch the project demonstration on YouTube](https://youtu.be/O_Qx3UI3dBI)
