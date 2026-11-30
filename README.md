# Micro LIO ROS 2 Driver

## Build

With ROS 2 Humble, `colcon`, and `rosdep` installed:

```bash
cd ~/Desktop/micro_lio_ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
cd ~/Desktop/micro_lio_ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch micro_lio_rospkg micro_lio.launch.py port:=/dev/ttyACM0
```

Alternatively, run the driver without publishing static transforms:

```bash
ros2 run micro_lio_rospkg micro_lio_driver --ros-args \
  -p port:=/dev/ttyACM0 -p tof_mode:=pointcloud
```

## Published Topics

| Topic | Message type | Description |
| --- | --- | --- |
| `imu/data` | `sensor_msgs/msg/Imu` | Acceleration in m/s², angular velocity in rad/s, and SFLP orientation. |
| `points` | `sensor_msgs/msg/PointCloud2` | 54 x 42 points; coordinates in meters, `intensity` as float32 and raw `amplitude` as uint16. Invalid points have NaN coordinates. Published in point-cloud mode. |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Static transforms published by the launch file for the laser and IMU frames. |

IMU and point-cloud publishers use reliable QoS with depth 5. Raw ToF frames
are discarded by this node.

## Parameters

### Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `port` | `/dev/ttyACM0` | USB CDC device. |
| `tof_mode` | `pointcloud` | `pointcloud` or `raw`; raw frames are not published by this node. |
| `base_frame` | `mlio_link` | Parent frame for both static transforms. |
| `laser_frame` | `mlio_laser_link` | Point-cloud frame. |
| `imu_frame` | `mlio_imu_link` | IMU frame. |
| `imu_yaw` | `0` | IMU frame yaw relative to the base frame, in radians. |

### Driver node parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `port` | `/dev/ttyACM0` | USB CDC device. |
| `baud_rate` | `115200` | Serial port baud rate; a positive uint32 value. |
| `frame_id` | `mlio_laser_link` | Point-cloud frame; set by `laser_frame` in the launch file. |
| `imu_frame_id` | `mlio_imu_link` | IMU frame; set by `imu_frame` in the launch file. |
| `tof_mode` | `pointcloud` | Initial ToF mode: `pointcloud` or `raw`. |
| `diagnostics` | `false` | Log serial and packet statistics every five seconds when enabled. |

`baud_rate` and `diagnostics` are node parameters, not launch arguments. To set
them, run the node directly with `--ros-args -p`, for example
`-p diagnostics:=true`. The launch file publishes static transforms; the
standalone node does not.
