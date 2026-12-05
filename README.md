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
