#!/bin/bash
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0

# Entrypoint of rosette_ros_base.Dockerfile: the ROS 2 underlay, then the
# rmw_rosette overlay, then the command.
set -e

. "/opt/ros/${ROS_DISTRO}/setup.bash"
. /opt/rosette/setup.bash

exec "$@"
