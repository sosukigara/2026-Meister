# umeonigiri_serial_bridge

ROS 2 bridge nodes for the main board (`umeonigiri_serial_bridge`), the FOC
wheel boards (`umeonigiri_foc_bridge`), and the M5Stack IMU
(`umeonigiri_imu_bridge`).

## Actuator telemetry rosbag recording

Every actuator has a topic carrying the full firmware-side state in verbatim
firmware integer units (no rescaling in the bridge), so a single `ros2 bag
record` lets an engineer reconstruct what every wheel FOC drive, steering servo,
arm/gripper servo, and the main board were doing, offline, after a run.

### Topic set

`umeonigiri_foc_bridge` runs with `publish_debug:=true` (the default) to emit
`/foc/debug`; `publish_debug:=false` omits the `/foc/debug` publisher and sends
no debug messages (the other three FOC topics keep working).

| Topic | Message type | Nominal rate | Source frame / publisher |
|---|---|---|---|
| `/foc/board_state` | `umeonigiri_serial_bridge/msg/FocBoardState` | 100 Hz per board | `kFbDualState` (34 B frame) decoded by `umeonigiri_foc_bridge` |
| `/foc/debug` | `umeonigiri_serial_bridge/msg/FocDebug` | 50 Hz per board | `kFbDebug` (105 B frame); gated by `publish_debug` (default `true`) |
| `/foc/fault_event` | `umeonigiri_serial_bridge/msg/FocFaultEvent` | on event | `kFbFaultEvent` (15 B frame) |
| `/foc/command` | `umeonigiri_serial_bridge/msg/FocCommand` | on command | `kCmdDualVel` (10 B frame) written to a FOC board |
| `/foc/wheel_states` | `sensor_msgs/msg/JointState` | `control_hz`, default 20 Hz | `kFbDualState` wheel angles/velocities, `umeonigiri_foc_bridge` |
| `/joint_states` | `sensor_msgs/msg/JointState` | ~60 Hz (16 ms timer) | Not published by this package: `umeonigiri_moveit_config/arm_serial_bridge` republishes `/arm_joint_feedback` |
| `/esp32/state` | `std_msgs/msg/Int16MultiArray` | 100 Hz | `kFbState` (main board), `feedback_publisher.cpp` (only when subscribed) |
| `/esp32/steer_angles` | `std_msgs/msg/Int16MultiArray` | 25 Hz | `kFbSteerAngle` (every 4th 100 Hz feedback tick), `feedback_publisher.cpp` |
| `/arm_joint_feedback` | `std_msgs/msg/Int16MultiArray` | up to 100 Hz (one arm bus axis per 100 Hz tick) | `kFbArmAngle`, `feedback_publisher.cpp` |
| `/esp32/servo_health` | `std_msgs/msg/Int16MultiArray` | up to 100 Hz aggregate (one bus ID per tick, ~20 Hz per servo) | `kFbServoHealth`, `feedback_publisher.cpp` |
| `/imu/data` (or `imu_topic` param, e.g. `/esp32/imu/data`) | `sensor_msgs/msg/Imu` | 50 Hz | `kFbImu` from main board (`feedback_publisher.cpp`); `umeonigiri_imu_bridge` also publishes 50 Hz from the M5Stack IMU |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | on input | Subscribed by `serial_bridge_node.cpp` and `foc_bridge_node.cpp` (not published by this package) |
| `/chassis/cmd_vel_eff` | `geometry_msgs/msg/Twist` | on `/cmd_vel` | `serial_bridge_node.cpp` (`cmd_vel_eff_topic` param); `/cmd_vel` with IMU yaw-trim applied |
| `/odom` | `nav_msgs/msg/Odometry` | 50 Hz (`odom_rate_hz`, idle 20 Hz) | `odometry_publisher.cpp` |
| `/tf` | `tf2_msgs/msg/TFMessage` | 50 Hz (`odom_rate_hz`) | `odometry_publisher.cpp` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 2 Hz (500 ms timer) | `serial_bridge_node.cpp` (`PublishDiagnostics`) |
| `/estop` | `std_msgs/msg/Bool` | on event | `serial_bridge_node.cpp` / `foc_bridge_node.cpp` on latch/clear |

### Example recording

```sh
ros2 bag record -o bags/actuator_$(date +%Y%m%d_%H%M%S) \
  /foc/board_state /foc/debug /foc/fault_event /foc/command /foc/wheel_states \
  /joint_states /esp32/state /esp32/steer_angles /arm_joint_feedback \
  /esp32/servo_health /cmd_vel /chassis/cmd_vel_eff /odom /imu/data /diagnostics
```

Adjust `/imu/data` to `/esp32/imu/data` when the launch file overrides
`imu_topic`, and pass `publish_debug:=true` to `umeonigiri_foc_bridge` when
debug internals are needed.

### FOC serial bandwidth budget (per board)

- `DualState` 34 B x 100 Hz = 3.4 kB/s
- `Debug` 105 B x 50 Hz = 5.25 kB/s
- Total 8.65 kB/s = 18.8 % of 460800 8N1 (46080 B/s)
