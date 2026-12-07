# umeonigiri_lidar

ROS2 driver for the LDLiDAR D500.

This package reads data from the LDLiDAR D500 through a serial port and publishes a standard `sensor_msgs/msg/LaserScan` message on `/scan`.

> このリポジトリでは vendored copy のパッケージ名を `umeonigiri_lidar` に変更している。
> 上流のパッケージ名は `ros2_ldlidar_d500`。

## Features

* ROS2 C++ node
* Serial decoder for LDLiDAR / LDROBOT packet format
* Publishes `sensor_msgs/msg/LaserScan`
* Configurable serial port
* Configurable frame ID
* Configurable scan direction
* Configurable angle offset
* Compatible with ROS2 Lyrical and ROS2 Jazzy

## Tested with

* ROS2 Lyrical
* ROS2 Jazzy
* Ubuntu
* LDLiDAR D500
* Baudrate: 230400

## Package structure

```text
umeonigiri_lidar/
├── CMakeLists.txt
├── package.xml
├── README.md
├── LICENSE
├── config/
│   └── d500.yaml
├── launch/
│   └── d500.launch.py
└── src/
    └── d500_node.cpp
```

## Published topics

| Topic   | Type                        | Description   |
| ------- | --------------------------- | ------------- |
| `/scan` | `sensor_msgs/msg/LaserScan` | 2D LiDAR scan |

## Parameters

| Parameter          | Default        | Description                            |
| ------------------ | -------------- | -------------------------------------- |
| `port`             | `/dev/ttyUSB0` | Serial port used by the LiDAR          |
| `baudrate`         | `230400`       | Serial baudrate                        |
| `frame_id`         | `lidar_link`   | Frame ID used in the LaserScan message |
| `topic_name`       | `/scan`        | Published scan topic                   |
| `odom_topic`                | `/odom`        | Odometry topic used for scan deskewing                  |
| `imu_topic`                 | `/imu/data`    | IMU topic used for 3D tilt compensation                 |
| `range_min`                 | `0.12`         | Minimum valid range in meters                           |
| `range_max`                 | `12.0`         | Maximum valid range in meters                           |
| `scan_frequency`            | `10.0`         | Expected scan frequency in Hz                           |
| `clockwise`                 | `true`         | Reverse scan direction if needed                        |
| `angle_offset_deg`          | `0.0`          | Angular correction in degrees                           |
| `bins`                      | `720`          | Number of LaserScan bins                                |
| `speckle_filter_enabled`    | `true`         | Enable neighbor-difference speckle filtering            |
| `speckle_max_neighbor_diff` | `0.25`         | Max range jump (m) allowed by speckle filter            |
| `deskew_enabled`            | `true`         | Enable motion deskewing using `odom_topic`              |
| `deskew_min_wz`             | `0.05`         | Minimum angular velocity (rad/s) to apply yaw deskew    |
| `deskew_min_vx`             | `0.02`         | Minimum linear velocity (m/s) to apply linear deskew    |
| `deskew_sign`               | `1.0`          | Sign multiplier for deskew direction                    |
| `min_intensity`             | `15`           | Minimum reflection intensity threshold                  |
| `tilt_compensation_enabled` | `false`        | Enable 3D azimuth + range projection from `imu_topic`   |
| `max_tilt_rad`              | `0.25`         | Max roll/pitch magnitude (rad) for tilt compensation    |

## Installation

このリポジトリでは `ros/src/umeonigiri_lidar/` に vendoring 済みのため、追加の clone は不要。
単体で試す場合、上流のパッケージ名は `ros2_ldlidar_d500` のままなので、
clone したときは下の `--packages-select` を `ros2_ldlidar_d500` に読み替える。

Clone the package into your ROS2 workspace:

```bash
cd ~/ros2_ws/src
git clone https://github.com/SamuelSRI/ros2_ldlidar_d500.git
```

Build the package (このリポジトリの vendored copy は `umeonigiri_lidar`):

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select umeonigiri_lidar
source install/setup.bash
```

For ROS2 Jazzy:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select umeonigiri_lidar
source install/setup.bash
```

## Serial permissions

The user must have permission to access the serial port.

Add the user to the `dialout` group:

```bash
sudo usermod -a -G dialout $USER
sudo reboot
```

After reboot, check:

```bash
groups
```

The `dialout` group should appear in the list.

## Configuration

Edit the configuration file:

```bash
nano config/d500.yaml
```

Example configuration:

```yaml
d500_node:
  ros__parameters:
    port: "/dev/ttyUSB0"
    baudrate: 230400

    frame_id: "lidar_link"
    topic_name: "/scan"

    range_min: 0.03
    range_max: 12.0
    scan_frequency: 10.0

    clockwise: true
    angle_offset_deg: 0.0
    bins: 720
```

Using `/dev/serial/by-path/` is recommended instead of `/dev/ttyUSB0`, because `/dev/ttyUSB0` can change after reboot or when another USB device is connected.

Find the stable serial path with:

```bash
ls -l /dev/serial/by-path/
```

Example:

```yaml
port: "/dev/serial/by-path/platform-xxxx-usb-0:1.2:1.0"
```

## Run

Launch the node:

```bash
ros2 launch umeonigiri_lidar d500.launch.py
```

The node publishes the LiDAR scan on:

```text
/scan
```

## Test

List ROS2 topics:

```bash
ros2 topic list
```

Read one scan message:

```bash
ros2 topic echo /scan --once
```

Check the scan frequency:

```bash
ros2 topic hz /scan
```

## RViz visualization

Start RViz:

```bash
rviz2
```

Set the fixed frame to:

```text
lidar_link
```

Then add a LaserScan display:

```text
Add -> LaserScan -> Topic: /scan
```

## Robot frame integration

For use on a robot, the LiDAR frame should be connected to the robot base frame using a static transform or a fixed joint in the URDF.

Example URDF:

```xml
<link name="lidar_link"/>

<joint name="lidar_joint" type="fixed">
  <parent link="base_link"/>
  <child link="lidar_link"/>
  <origin xyz="0.20 0.0 0.25" rpy="0 0 0"/>
</joint>
```

The values in `xyz` must be adapted to the real LiDAR position on the robot.

## Troubleshooting

If the scan is mirrored, change:

```yaml
clockwise: false
```

If the scan is rotated, adjust:

```yaml
angle_offset_deg: 90.0
```

or:

```yaml
angle_offset_deg: 180.0
```

If no scan is published, check the serial port:

```bash
ls -l /dev/ttyUSB*
ls -l /dev/serial/by-path/
```

Check that the user has access to the serial port:

```bash
groups
```

Check that the package is sourced:

```bash
source ~/ros2_ws/install/setup.bash
```

## License

This project is licensed under the MIT License.
