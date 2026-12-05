# monster-truck-ros2
ROS 2 project for an RC monster truck.

## Robot description

The approximate truck model is in `src/rc_car_control/description/monster_truck.urdf.xacro`.
It has front steering joints and independently rotating wheel joints. Its dimensions
and inertias are simulation starting points, not measurements of a specific truck.

Build the development image and start the container:

```sh
docker compose up -d --build ros2_dev
docker compose exec ros2_dev bash
```

In the container, build the package and publish the robot description and transforms:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rc_car_control
source install/setup.bash
ros2 launch rc_car_control display.launch.py
```

To view the model, open a second shell in the container, source `install/setup.bash`,
start `rviz2`, and add a RobotModel display. Set its fixed frame to `base_footprint`.
The description is a visual/kinematic model; it does not provide simulator physics
or hardware actuator interfaces.

## Odometry and IMU topics

`drive_controller` publishes at its 10 Hz sensor update rate:

- `/odom` (`nav_msgs/msg/Odometry`), with `odom` as the parent frame and
  `base_footprint` as the child frame. The pose and planar twist are estimated from
  differential wheel motion.
- `/imu/data_raw` (`sensor_msgs/msg/Imu`), with acceleration and angular velocity
  in `base_link`. Orientation is not estimated; its covariance first element is
  set to `-1` to indicate it is unavailable.

The `wheel_separation` parameter defaults to `0.98` m, matching the current
approximate description. Set it to the measured distance between the encoder wheels
for meaningful odometry; the wheel radius and pulse count in the odometry code also
need calibration. These topics are published directly; `robot_localization` is not
included or launched. Header timestamps use ROS time because the sensor timestamps
currently use a separate monotonic clock.

The current executable uses mock sensors and motors. The single-channel encoders
also count pulses without direction, so reverse-motion odometry is not valid yet.
Replace the mocks, establish the IMU-to-`base_link` axis alignment, and address
encoder direction and covariance calibration before relying on these values for a
filter or physical driving. Odometry covariance is currently left at its message
default and must be configured before feeding `/odom` to a filter.
