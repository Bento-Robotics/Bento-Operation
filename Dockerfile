FROM ros:jazzy

# Install dependencies & utilities
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get upgrade -y && apt-get install \
        btop \
        qt5ct \
        fonts-comfortaa \
        ros-jazzy-joy-linux \
        ros-jazzy-rviz2 \
        ros-jazzy-nav2-rviz-plugins \
        ros-jazzy-zbar-ros \
        ros-jazzy-rqt \
        ros-jazzy-rqt-robot-monitor \
        ros-jazzy-rqt-reconfigure \
        ros-jazzy-rqt-tf-tree \
        ros-jazzy-rqt-image-view \
        ros-jazzy-image-rotate \
        ros-jazzy-image-transport-plugins \
        ros-jazzy-tf2 \
        ros-jazzy-tf2-ros \
        ros-jazzy-tf2-geometry-msgs \
        ros-jazzy-tf2-sensor-msgs \
        ros-jazzy-twist-mux \
	-y && rm -rf /var/lib/apt/lists/*

# Workaround so we don't have to re-download everything every time
# Use with `--build-arg CACHEBUST=1`
ARG CACHEBUST=1

# Create workspace
RUN mkdir -p /bento_ws/src
WORKDIR /bento_ws

# Get sources
RUN cd src &&\
	 git clone https://github.com/Bento-Robotics/bento_teleop &&\
         git clone https://github.com/Bento-Robotics/TunnelVision &&\
	 cd ..

COPY packages/twist_zero_unautorepeater/ twist_zero_unautorepeater/

# Build workspace
RUN bash -c " \
	 . /opt/ros/$ROS_DISTRO/setup.bash &&\
         colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
	 "

# Set up automatic sourcing
RUN sed -i '/source/a source "/bento_ws/install/setup.bash" --' /ros_entrypoint.sh
RUN echo "source /bento_ws/install/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
