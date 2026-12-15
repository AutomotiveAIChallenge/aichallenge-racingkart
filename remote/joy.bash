#!/bin/bash
# Joystick of the participant: the node is /control/joy and its messages go to the manual
# controller on the vehicle (/control/manual_controller/joy) through the zenoh bridge.
ros2 run joy joy_node --ros-args -r __ns:=/control -r __node:=joy -r joy:=manual_controller/joy
