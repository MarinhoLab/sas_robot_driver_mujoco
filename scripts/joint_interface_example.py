#!/usr/bin/env python3
"""
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (c) 2026 Juan Jose Quiroz Omana
Based on `joint_interface_example.py` of sas_ur_control_template
(https://github.com/MarinhoLab/sas_ur_control_template, LGPL-2.1-or-later),
Copyright (c) 2012-2026 Murilo Marques Marinho.

Moves all the joints of a robot around the positions where it finds them, with a sas::RobotDriverClient, as with a
real robot. The driver must be running:

    ros2 run sas_robot_driver_mujoco joint_interface_example.py --ros-args -p robot_name:=ur3e

Parameters:
    robot_name  The name of the node of the driver, which is the prefix of its topics (default: ur3e).
    amplitude   Amplitude of the motion of each joint, in degrees (default: 15).
    period      Period of the motion, in seconds (default: 6).

Ctrl+C stops it. The robot stays at its last target.
"""
import signal
from math import pi, sin

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from sas_common import rclcpp_init, rclcpp_Node, rclcpp_shutdown, rclcpp_spin_some
from sas_core import Clock
from sas_robot_driver import RobotDriverClient

SAMPLING_TIME = 0.002  # seconds, that of the driver


def main():
    # The parameters are read with rclpy, and the client uses its own rclcpp node
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    parameters = Node('joint_interface_example_parameters')
    robot_name = parameters.declare_parameter('robot_name', 'ur3e').value
    amplitude = np.deg2rad(parameters.declare_parameter('amplitude', 15.0).value)
    period = parameters.declare_parameter('period', 6.0).value
    parameters.destroy_node()
    rclpy.shutdown()

    rclcpp_init()
    node = rclcpp_Node('joint_interface_example')

    # After rclcpp_init(), which has its own handler: Ctrl+C (or docker stop) ends the loops below
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    clock = Clock(SAMPLING_TIME)
    clock.init()
    robot = RobotDriverClient(node, robot_name)

    print(f'Waiting for the driver of /{robot_name}...', flush=True)
    while not stop and not robot.is_enabled():
        rclcpp_spin_some(node)
        clock.update_and_sleep()

    if not stop:
        initial_positions = robot.get_joint_positions()
        lower_limits, upper_limits = robot.get_joint_limits()
        print(f'Initial joint positions (degrees): {np.rad2deg(initial_positions).round(2)}', flush=True)
        print('Moving the robot. Ctrl+C stops it.', flush=True)

    step = 0
    while not stop:
        offset = amplitude * sin(2 * pi * step * SAMPLING_TIME / period)
        robot.send_target_joint_positions(np.clip(initial_positions + offset, lower_limits, upper_limits))
        rclcpp_spin_some(node)
        clock.update_and_sleep()
        step += 1

    print('Stopped.', flush=True)
    rclcpp_shutdown()


if __name__ == '__main__':
    main()
