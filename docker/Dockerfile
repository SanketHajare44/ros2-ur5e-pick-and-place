FROM ros:lyrical-ros-base

ENV ROS_DISTRO=lyrical
ENV PYTHONUNBUFFERED=1
ENV PYTHONPATH=/workspace/src:/workspace/ros2_ws/src/robotics_pick_place:/workspace/ros2_ws/src/robotics_vision

SHELL ["/bin/bash", "-c"]

WORKDIR /workspace

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-paho-mqtt \
    mosquitto \
    ros-lyrical-moveit \
    ros-lyrical-ros-gz \
    ros-lyrical-ros-gz-bridge \
    ros-lyrical-ros-gz-sim \
    ros-lyrical-ur-moveit-config \
    ros-lyrical-ur-robot-driver \
    ros-lyrical-ur-simulation-gz \
    && rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/lyrical/setup.bash" >> /root/.bashrc

CMD ["bash"]
