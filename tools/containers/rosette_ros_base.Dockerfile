# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# ros:<distro>-ros-base with rmw_rosette as the default RMW.
#
# A workstation or CI job runs this image to join the same ROS 2 graph as
# Rosette boards through the same RTPS stack the boards run: `ros2 topic
# list`, rclpy and rclcpp programs, and `ros2 bag` all use rmw_rosette unless
# RMW_IMPLEMENTATION says otherwise. rmw_fastrtps_cpp stays installed, so the
# same container can compare against stock middleware by setting
# RMW_IMPLEMENTATION=rmw_fastrtps_cpp.
#
# The ros-base-image workflow publishes amd64 and arm64 builds of main, each
# smoke-tested on its own architecture, as
# ghcr.io/centeredsolutions/rosette:<distro>-ros-base. Build from the
# repository root, one image per distribution:
#
#   docker build --build-arg ROS_DISTRO=jazzy -t rosette:jazzy-ros-base \
#       -f tools/containers/rosette_ros_base.Dockerfile .
#
# Run on the host network so SPDP multicast reaches the boards, and name the
# interface that faces them when the default route points elsewhere:
#
#   docker run --rm -it --net=host -e ROSETTE_INTERFACE=eth0 \
#       rosette:jazzy-ros-base ros2 topic list
#
# The rmw_rosette pools are fixed at build time; ROSETTE_CMAKE_ARGS overrides
# the limits in rmw_rosette/cmake/rmw_rosette_capacity.cmake for a larger graph.
ARG ROS_DISTRO=jazzy

FROM ros:${ROS_DISTRO}-ros-base AS build

ARG ROS_DISTRO
ARG ROSETTE_CMAKE_ARGS=""

COPY . /src/rosette

RUN apt-get update \
    && rosdep install --from-paths /src/rosette/rmw_rosette --ignore-src -y \
       --rosdistro ${ROS_DISTRO} --dependency-types build --dependency-types exec \
    && rm -rf /var/lib/apt/lists/*

# Built with tests off: the colcon workflow runs them, and the test-only
# message packages would otherwise have to be installed here.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --base-paths /src/rosette/rmw_rosette --merge-install \
       --install-base /opt/rosette --build-base /tmp/rosette-build \
       --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF ${ROSETTE_CMAKE_ARGS}

FROM ros:${ROS_DISTRO}-ros-base

ARG ROS_DISTRO

LABEL org.opencontainers.image.title="rosette-ros-base" \
      org.opencontainers.image.description="ros:${ROS_DISTRO}-ros-base with rmw_rosette as the default RMW" \
      org.opencontainers.image.source="https://github.com/CenteredSolutions/Rosette" \
      org.opencontainers.image.licenses="Apache-2.0"

COPY --from=build /opt/rosette /opt/rosette
COPY tools/containers/rosette_ros_entrypoint.sh /rosette_entrypoint.sh

# Interactive shells, including `docker exec`, see the same overlay as the
# entrypoint does.
RUN echo ". /opt/rosette/setup.bash" >> /etc/bash.bashrc

ENV RMW_IMPLEMENTATION=rmw_rosette

ENTRYPOINT ["/rosette_entrypoint.sh"]
CMD ["bash"]
