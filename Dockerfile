ARG ROS_DISTRO=jazzy

FROM ghcr.io/sloretz/ros:${ROS_DISTRO}-desktop-full AS base
ARG CLEARPATH=/root/clearpath
ARG CLEARPATH_WS=/root/clearpath_ws

# any utilities you want
RUN apt-get update && apt-get install -y git wget python3-full python3-pip vim net-tools netcat-traditional tmux software-properties-common \
    ros-${ROS_DISTRO}-ros-gz ros-${ROS_DISTRO}-clearpath-desktop ros-${ROS_DISTRO}-clearpath-simulator python3-vcstool python3-apt \
    ros-jazzy-nav2-bringup ros-jazzy-nav2-msgs ros-jazzy-navigation2 ros-jazzy-topic-tools ros-jazzy-clearpath-nav2-demos

# for some reason MESA drivers are obsolete
RUN add-apt-repository ppa:kisak/kisak-mesa && \
    apt update && \
    apt upgrade -y

COPY requirements.txt /requirements.txt

RUN python3 -m venv .venv && \
    . .venv/bin/activate && \
    pip install -r /requirements.txt

RUN mkdir ${CLEARPATH} -p

COPY robot.yaml ${CLEARPATH}/robot.yaml

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    ros2 run clearpath_generator_common generate_bash -s ${CLEARPATH}

# Clearpath Husky simulation dependencies
RUN mkdir ${CLEARPATH_WS}/src -p && \
    . /opt/ros/${ROS_DISTRO}/setup.sh && \
    cd ${CLEARPATH_WS} && \
    wget https://raw.githubusercontent.com/clearpathrobotics/clearpath_simulator/${ROS_DISTRO}/dependencies.repos && \
    vcs import src < dependencies.repos && \
    rosdep install -r --from-paths src -i -y && \
    colcon build --symlink-install

# configure DISPLAY env variable for novnc connection
ENV DISPLAY=:2 \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
  __GLX_VENDOR_LIBRARY_NAME=nvidia \
  __NV_PRIME_RENDER_OFFLOAD=1

# set root directory
WORKDIR /spot-control

RUN mkdir -p /root/.config/tmux/ && \
    echo "set -g mouse on" >> /root/.config/tmux/tmux.conf

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc
RUN echo "source ${CLEARPATH}/setup.bash" >> /root/.bashrc
RUN echo "source ${CLEARPATH_WS}/install/setup.bash" >> /root/.bashrc
RUN echo "source install/setup.bash" >> /root/.bashrc
RUN echo "source /.venv/bin/activate" >> /root/.bashrc
RUN echo "export PYTHONPATH=/usr/lib/python3/dist-packages:\$PYTHONPATH" >> /root/.bashrc

CMD ["/bin/bash"]
