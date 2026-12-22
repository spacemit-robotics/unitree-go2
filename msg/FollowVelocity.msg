# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0

# The sender timestamps each command independently of the session it observed.
std_msgs/Header header
int64 start_ns
# Oldest observation used for motion, in ROS time. Zero requests braking to a stop.
int64 observation_ns
geometry_msgs/Twist twist
