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

## Download

[Original ROS bag and SHA256 checksums](../../../releases/tag/final-submission)
