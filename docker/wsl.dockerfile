# ROS 2 Lyrical (Ubuntu 26.04) + Gazebo, built from the official OSRF image.
# Initialise the git submodules before building.
FROM osrf/ros:lyrical-desktop

SHELL ["/bin/bash", "-c"]

# WSL2-specific environment variables
ENV DISPLAY=:0
ENV LIBGL_ALWAYS_INDIRECT=0
ENV WSL_DISTRO_NAME=Ubuntu

RUN apt-get update && apt-get install -y \
    build-essential \
    git \
    mesa-utils \
    python3-colcon-common-extensions \
    python3-pip \
    python3-rosdep \
    ros-lyrical-rmw-cyclonedds-cpp

# Install everything the workspace's package.xml files declare
COPY workspace/src /tmp/src
RUN (rosdep init || true) \
    && rosdep update --rosdistro lyrical \
    && rosdep install --rosdistro lyrical --from-paths /tmp/src --ignore-src -r -y

# lightsfm is header-only (used by gazebo_sfm_plugin)
RUN mkdir -p /usr/local/include/lightsfm \
    && cp /tmp/src/lightsfm/include/* /usr/local/include/lightsfm/ \
    && rm -rf /tmp/src

# Used by the task allocation and analysis scripts, not packaged by Ubuntu/rosdep
RUN pip3 install --break-system-packages ortools plotly

RUN echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc \
    && echo "[ -f /home/workspace/install/local_setup.bash ] && source /home/workspace/install/local_setup.bash" >> ~/.bashrc \
    && echo "alias rgazebo='ros2 launch aws_robomaker_hospital_world view_hospital.launch.py input_file:=/home/workspace/install/multi_robot_sim/share/multi_robot_sim/config/robot_setup_6.json'" >> ~/.bashrc \
    && echo "alias rnav2='ros2 launch multi_robot_sim test_multi_robot_launch.py input_file:=/home/workspace/src/multi_robot_sim/config/robot_setup_6.json'" >> ~/.bashrc \
    && echo "alias gcostmap='ros2 launch multi_robot_costmap_plugin multi_robot_costmap_launch.py'" >> ~/.bashrc \
    && echo "alias rsmrta='ros2 launch multi_robot_sim smrta_multi_robot_launch.py input_file:=/home/workspace/src/multi_robot_sim/config/robot_setup_6.json'" >> ~/.bashrc

WORKDIR /home/workspace
