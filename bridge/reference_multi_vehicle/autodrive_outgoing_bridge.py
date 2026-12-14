#!/usr/bin/env python3

################################################################################

# Copyright (c) 2023, Tinker Twins
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this
#    list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

################################################################################

# ROS 2 module imports
import rclpy # ROS 2 client library (rcl) for Python (built on rcl C API)
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy # Ouality of Service (tune communication between nodes)
from ament_index_python.packages import get_package_share_directory # Access package's shared directory path

# Python mudule imports
import numpy as np # Scientific computing
import configparser # Parsing shared configuration file(s)
import autodrive_f1tenth.config as config # AutoDRIVE Ecosystem ROS 2 configuration for F1TENTH vehicle

################################################################################

# Vehicle control commands (one entry per vehicle)
throttle_commands = {v: config.throttle_command for v in config.VEHICLES}
steering_commands = {v: config.steering_command for v in config.VEHICLES}

#########################################################
# ROS 2 SUBSCRIBER CALLBACKS
#########################################################

def make_throttle_callback(vehicle):
    def callback(throttle_command_msg):
        throttle_commands[vehicle] = float(np.round(throttle_command_msg.data, 3))
    return callback

def make_steering_callback(vehicle):
    def callback(steering_command_msg):
        steering_commands[vehicle] = float(np.round(steering_command_msg.data, 3))
    return callback

#########################################################
# AUTODRIVE ROS 2 OUTGOING BRIDGE INFRASTRUCTURE
#########################################################

def main():
    # ROS 2 infrastructure
    rclpy.init() # Initialize ROS 2 communication for this context
    autodrive_outgoing_bridge = rclpy.create_node('autodrive_outgoing_bridge') # Create ROS 2 node
    qos_profile = QoSProfile( # Ouality of Service profile
        reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        history=QoSHistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth=1
        )
    callbacks = {}
    for v in config.VEHICLES:
        callbacks['/autodrive/%s/throttle_command' % v] = make_throttle_callback(v)
        callbacks['/autodrive/%s/steering_command' % v] = make_steering_callback(v)
    subscribers = [autodrive_outgoing_bridge.create_subscription(e.type, e.topic, callbacks[e.topic], qos_profile)
                   for e in config.pub_sub_dict.subscribers] # Subscribers
    subscribers # Avoid unused variable warning

    # Get package's shared directory path
    package_share_directory = get_package_share_directory('autodrive_f1tenth')

    # Recursive operations while node is alive
    while rclpy.ok():
        # Create and write data to shared config file
        api_config = configparser.ConfigParser()
        for v in config.VEHICLES:
            api_config[v] = {'throttle_command': str(throttle_commands[v]),
                             'steering_command': str(steering_commands[v])
                             }
        with open(package_share_directory+'/api_config.ini', 'w') as configfile:
            api_config.write(configfile)
        # Spin the node once
        rclpy.spin_once(autodrive_outgoing_bridge)

    autodrive_outgoing_bridge.destroy_node() # Explicitly destroy the node
    rclpy.shutdown() # Shutdown this context

################################################################################

if __name__ == '__main__':
    main() # Call main function of AutoDRIVE Ecosystem ROS 2 outgoing bridge