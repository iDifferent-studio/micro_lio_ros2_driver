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

Raw mode converts frames using calibration fetched from the connected sensor
over USB:

```bash
ros2 launch micro_lio_rospkg micro_lio.launch.py \
  port:=/dev/ttyACM0 tof_mode:=raw
```

An optional `calibration_file:=/absolute/path/to/calibration.bin` overrides
USB calibration. It must contain exactly 2332 bytes from the same VL53L9;
using another sensor's calibration can produce incorrect points.

Alternatively, run the driver without publishing static transforms:

```bash
ros2 run micro_lio_rospkg micro_lio_driver --ros-args \
  -p port:=/dev/ttyACM0 -p tof_mode:=pointcloud
```

## Published Topics

| Topic | Message type | Description |
| --- | --- | --- |
| `imu/data` | `sensor_msgs/msg/Imu` | Acceleration in m/s², angular velocity in rad/s, and SFLP orientation. |
| `points` | `sensor_msgs/msg/PointCloud2` | 54 x 42 points; coordinates in meters, `intensity` as float32 and raw `amplitude` as uint16. Invalid points have NaN coordinates. Raw frames use the connected sensor's calibration. |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Static transforms published by the launch file for the laser and IMU frames. |

IMU and point-cloud publishers use reliable QoS with depth 5. Raw ToF frames
are converted to point clouds rather than published directly.

## Parameters

### Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `port` | `/dev/ttyACM0` | USB CDC device. |
| `tof_mode` | `pointcloud` | `pointcloud` or `raw`. |
| `calibration_file` | empty | Optional connected-sensor calibration file; empty fetches calibration via USB. |
| `base_frame` | `mlio_link` | ToF RX optical-axis frame and parent for both static transforms. |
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
| `calibration_file` | empty | Optional path to connected-sensor calibration; empty fetches it via USB. |
| `diagnostics` | `false` | Log serial and packet statistics every five seconds when enabled. |

`baud_rate` and `diagnostics` are node parameters, not launch arguments. To set
them, run the node directly with `--ros-args -p`, for example
`-p diagnostics:=true`. The launch file publishes static transforms; the
standalone node does not.

The launch file places the IMU origin at `(-0.004216, 0.005643, -0.002885)` m
in the ToF RX frame. The laser frame is coincident with that frame. The FAST-LIO
example uses the inverse transform for the default zero rotation. Its separate
configuration is not updated automatically if the launch transform changes.

The runtime `~/set_tof_mode` service uses `true` for point-cloud mode and
`false` for raw mode. It confirms the firmware acknowledgment. Restart the
node to change the optional calibration file.
