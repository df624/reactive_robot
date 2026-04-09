FROM ros:humble-ros-base-jammy

SHELL ["/bin/bash", "-c"]

# Base build + runtime dependencies. rosdep will install the rest from package.xml.
RUN apt-get update && apt-get install -y --no-install-recommends \
    libegl1-mesa \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    mesa-utils \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-humble-robot-state-publisher \
    ros-humble-ros-gz-bridge \
    ros-humble-ros-gz-sim \
    ros-humble-xacro \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src/ src/

RUN if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi \
    && rosdep update --rosdistro humble

RUN source /opt/ros/humble/setup.bash \
    && rosdep install --from-paths src --ignore-src -r -y --rosdistro humble \
    && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
    && echo "source /ws/install/setup.bash" >> /root/.bashrc

ENV DISPLAY=:0

CMD ["bash"]
