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

# Global declarations
global throttle_command, steering_command

# Initialize vehicle control commands
throttle_command = config.throttle_command
steering_command = config.steering_command

#########################################################
# ROS 2 SUBSCRIBER CALLBACKS
#########################################################

# VEHICLE DATA SUBSCRIBER CALLBACKS


# TRACK3_COMMAND_WATCHDOG

import time as watchdog_time
import os as watchdog_os
import math as watchdog_math

COMMAND_TIMEOUT = 0.35

throttle_stamp = 0.0
steering_stamp = 0.0


def callback_throttle_command(throttle_command_msg):

    global throttle_command, throttle_stamp

    value = float(throttle_command_msg.data)

    if not watchdog_math.isfinite(value) or abs(value) > 1.0:
        throttle_command = 0.0
        throttle_stamp = 0.0
        return

    throttle_command = float(np.round(value, 3))
    throttle_stamp = watchdog_time.monotonic()


def callback_steering_command(steering_command_msg):

    global steering_command, steering_stamp

    value = float(steering_command_msg.data)

    if not watchdog_math.isfinite(value) or abs(value) > 1.0:
        steering_command = 0.0
        steering_stamp = 0.0
        return

    steering_command = float(np.round(value, 3))
    steering_stamp = watchdog_time.monotonic()


#########################################################
# AUTODRIVE ROS 2 OUTGOING BRIDGE INFRASTRUCTURE
#########################################################

def main():
    # Global declarations
    global throttle_command, steering_command
    # ROS 2 infrastructure
    rclpy.init() # Initialize ROS 2 communication for this context
    autodrive_outgoing_bridge = rclpy.create_node('autodrive_outgoing_bridge') # Create ROS 2 node
    qos_profile = QoSProfile( # Ouality of Service profile
        reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE, # Reliable (not best effort) communication
        history=QoSHistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST, # Keep/store only up to last N samples
        depth=1 # Queue (buffer) size/depth (only honored if the “history” policy was set to “keep last”)
        )
    callbacks = {
        # Vehicle data subscriber callbacks
        '/autodrive/f1tenth_1/throttle_command': callback_throttle_command,
        '/autodrive/f1tenth_1/steering_command': callback_steering_command,
    } # Subscriber callback functions
    subscribers = [autodrive_outgoing_bridge.create_subscription(e.type, e.topic, callbacks[e.topic], qos_profile)
                   for e in config.pub_sub_dict.subscribers] # Subscribers
    subscribers # Avoid unused variable warning

    # Get package's shared directory path
    package_share_directory = get_package_share_directory('autodrive_f1tenth')

    # Recursive operations while node is alive

    config_path = package_share_directory + '/api_config.ini'
    temp_path = config_path + '.tmp'

    def write_commands(throttle, steering, stamp):

        api_config = configparser.ConfigParser()

        api_config['f1tenth_1'] = {
            'throttle_command': str(throttle),
            'steering_command': str(steering),
            'command_monotonic': str(stamp)
        }

        with open(temp_path, 'w') as configfile:
            api_config.write(configfile)

        watchdog_os.replace(temp_path, config_path)

    write_commands(0.0, 0.0, 0.0)

    autodrive_outgoing_bridge.get_logger().info(
        'TRACK3 COMMAND WATCHDOG ENABLED: 0.35s'
    )

    try:

        while rclpy.ok():

            rclpy.spin_once(
                autodrive_outgoing_bridge,
                timeout_sec=0.05
            )

            now = watchdog_time.monotonic()

            oldest_stamp = min(
                throttle_stamp,
                steering_stamp
            )

            fresh = (
                oldest_stamp > 0.0
                and 0.0 <= now-oldest_stamp <= COMMAND_TIMEOUT
            )

            if fresh:

                write_commands(
                    throttle_command,
                    steering_command,
                    oldest_stamp
                )

            else:

                write_commands(0.0, 0.0, 0.0)

    except KeyboardInterrupt:
        pass

    finally:
        write_commands(0.0, 0.0, 0.0)

    autodrive_outgoing_bridge.destroy_node() # Explicitly destroy the node
    rclpy.shutdown() # Shutdown this context

################################################################################

if __name__ == '__main__':
    main() # Call main function of AutoDRIVE Ecosystem ROS 2 outgoing bridge