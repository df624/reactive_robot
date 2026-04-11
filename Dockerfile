FROM ros:humble-ros-base-jammy

SHELL ["/bin/bash", "-c"]

ARG ROS_DISTRO=humble
ENV ROS_DISTRO=${ROS_DISTRO}
ENV DEBIAN_FRONTEND=noninteractive

# Base build + runtime dependencies. rosdep installs anything else declared in
# package.xml, so the image stays aligned with the ROS package manifest.
RUN apt-get update && apt-get install -y --no-install-recommends \
    libegl1-mesa \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    mesa-utils \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-ros-gz-bridge \
    ros-${ROS_DISTRO}-ros-gz-sim \
    ros-${ROS_DISTRO}-xacro \
    xauth \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

COPY src/ src/

RUN if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi \
    && rosdep update --rosdistro ${ROS_DISTRO}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && rosdep install --from-paths src --ignore-src -r -y --rosdistro ${ROS_DISTRO} \
    && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN mkdir -p /ws/results/trajectories \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
    && echo "source /ws/install/setup.bash" >> /root/.bashrc

ENV DISPLAY=:0
ENV QT_X11_NO_MITSHM=1
ENV LIBGL_ALWAYS_SOFTWARE=1
ENV GALLIUM_DRIVER=softpipe
ENV OGRE_RTT_MODE=Copy

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "reactive_robot", "simulation.launch.py"]
