#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
export GO2_SITE_CONFIG=${GO2_SITE_CONFIG:-/etc/unitree-go2/web-navigation.json}
ROS_DOMAIN_ID=$(jq -er .domain "$GO2_SITE_CONFIG")
export ROS_DOMAIN_ID
sdk=$(jq -er .sdk "$GO2_SITE_CONFIG")
source /opt/ros/humble/setup.bash
source "$sdk/local_setup.bash"
export SPACEMIT_ROBOT_SDK_PREFIX="$sdk" MPP_PLUGIN_DIR="$sdk/lib"
export ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
exec python3 -u "$(dirname "$0")/go2_web_services.py"
