#!/usr/bin/env bash

set -euo pipefail

# ROS2 Jazzy
apt install -y \
    ros-jazzy-base \
    ros-dev-tools

# livox-ros-driver2
apt install -y \
    libeigen3-dev \
    libpcl-dev
