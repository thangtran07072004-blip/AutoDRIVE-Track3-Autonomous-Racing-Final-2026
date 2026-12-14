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
from std_msgs.msg import Int32, Float32 # Int32 and Float32 message classes
from geometry_msgs.msg import Point # Point message class
from sensor_msgs.msg import JointState, Imu, LaserScan, Image # JointState, Imu, LaserScan and Image message classes

# Python mudule imports
from attrdict import AttrDict # Mapping objects that allow their elements to be accessed both as keys and as attributes

################################################################################

# Vehicles handled by the bridge (V1 -> f1tenth_1, V2 -> f1tenth_2)
VEHICLES = ['f1tenth_1', 'f1tenth_2']

_subscribers = []
_publishers = []
for _v in VEHICLES:
    _subscribers += [
        {'topic': '/autodrive/%s/throttle_command' % _v, 'type': Float32, 'name': 'sub_throttle_command_' + _v},
        {'topic': '/autodrive/%s/steering_command' % _v, 'type': Float32, 'name': 'sub_steering_command_' + _v},
    ]
    _publishers += [
        {'topic': '/autodrive/%s/throttle' % _v, 'type': Float32, 'name': 'pub_throttle_' + _v},
        {'topic': '/autodrive/%s/steering' % _v, 'type': Float32, 'name': 'pub_steering_' + _v},
        {'topic': '/autodrive/%s/left_encoder' % _v, 'type': JointState, 'name': 'pub_left_encoder_' + _v},
        {'topic': '/autodrive/%s/right_encoder' % _v, 'type': JointState, 'name': 'pub_right_encoder_' + _v},
        {'topic': '/autodrive/%s/ips' % _v, 'type': Point, 'name': 'pub_ips_' + _v},
        {'topic': '/autodrive/%s/imu' % _v, 'type': Imu, 'name': 'pub_imu_' + _v},
        {'topic': '/autodrive/%s/lidar' % _v, 'type': LaserScan, 'name': 'pub_lidar_' + _v},
        {'topic': '/autodrive/%s/front_camera' % _v, 'type': Image, 'name': 'pub_front_camera_' + _v},
    ]

# ROS 2 publishers and subscribers
pub_sub_dict = AttrDict({
    'subscribers': _subscribers,
    'publishers': _publishers
})

################################################################################

# Initialize vehicle control commands
throttle_command = 0.0 # [-1, 1]
steering_command = 0.0 # [-1, 1]