FROM osrf/ros:jazzy-desktop

# Set bash as the default shell
SHELL ["/bin/bash", "-c"]

# Install common ROS 2 development tools
RUN apt-get update && apt-get install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    git \
    nano \
    && rm -rf /var/lib/apt/lists/*

# Automatically source ROS 2 when opening a terminal
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
RUN echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> ~/.bashrc

WORKDIR /ros2_ws
