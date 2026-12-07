#!/usr/bin/env bash

set -euo pipefail

source /opt/ros/jazzy/setup.bash

apt install libeigen-dev libboost-all-dev libtbb-dev

git clone https://github.com/borglab/gtsam.git --branch release/4.2
git clone https://github.com/wuyi2121/SCAN-Planner.git --branch ros2-community
git clone
