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
import tf2_ros # ROS bindings for tf2 library to handle transforms
from std_msgs.msg import Int32, Float32, Header # Int32, Float32 and Header message classes
from geometry_msgs.msg import Point, TransformStamped # Point and TransformStamped message classes
from sensor_msgs.msg import JointState, Imu, LaserScan, Image # JointState, Imu, LaserScan and Image message classes
from tf_transformations import quaternion_from_euler # Euler angle representation to quaternion representation
from ament_index_python.packages import get_package_share_directory # Access package's shared directory path

# Python module imports
from cv_bridge import CvBridge, CvBridgeError # ROS bridge for opencv library to handle images
from gevent import pywsgi # Pure-Python gevent-friendly WSGI server
from geventwebsocket.handler import WebSocketHandler # Handler for WebSocket messages and lifecycle events
import socketio # Socket.IO realtime client and server
import numpy as np # Scientific computing
import base64 # Base64 binary-to-text encoding/decoding scheme
from io import BytesIO # Manipulate bytes data in memory
from PIL import Image # Python Imaging Library's (PIL's) Image module
import configparser # Parsing shared configuration file(s)
import autodrive_f1tenth.config as config # AutoDRIVE Ecosystem ROS 2 configuration for F1TENTH vehicle

################################################################################

# Global declarations
global autodrive_incoming_bridge, cv_bridge, publishers

# Vehicle control commands (one entry per vehicle)
throttle_commands = {v: config.throttle_command for v in config.VEHICLES}
steering_commands = {v: config.steering_command for v in config.VEHICLES}

def frame(vehicle, name):
    # First vehicle keeps the original frame names, other vehicles get a prefix
    return name if vehicle == config.VEHICLES[0] else vehicle + '_' + name

#########################################################
# ROS 2 MESSAGE GENERATING FUNCTIONS
#########################################################

def create_int_msg(val):
    i = Int32()
    i.data = int(val)
    return i

def create_float_msg(val):
    f = Float32()
    f.data = float(val)
    return f

def create_joint_state_msg(joint_angle, joint_name, frame_id):
    js = JointState()
    js.header = Header()
    js.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    js.header.frame_id = frame_id
    js.name = [joint_name]
    js.position = [joint_angle]
    js.velocity = []
    js.effort = []
    return js

def create_point_msg(position):
    p = Point()
    p.x = position[0]
    p.y = position[1]
    p.z = position[2]
    return p

def create_imu_msg(orientation_quaternion, angular_velocity, linear_acceleration, frame_id):
    imu = Imu()
    imu.header = Header()
    imu.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    imu.header.frame_id = frame_id
    imu.orientation.x = orientation_quaternion[0]
    imu.orientation.y = orientation_quaternion[1]
    imu.orientation.z = orientation_quaternion[2]
    imu.orientation.w = orientation_quaternion[3]
    imu.orientation_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.angular_velocity.x = angular_velocity[0]
    imu.angular_velocity.y = angular_velocity[1]
    imu.angular_velocity.z = angular_velocity[2]
    imu.angular_velocity_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.linear_acceleration.x = linear_acceleration[0]
    imu.linear_acceleration.y = linear_acceleration[1]
    imu.linear_acceleration.z = linear_acceleration[2]
    imu.linear_acceleration_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    return imu

def create_laser_scan_msg(lidar_scan_rate, lidar_range_array, lidar_intensity_array, frame_id):
    ls = LaserScan()
    ls.header = Header()
    ls.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    ls.header.frame_id = frame_id
    ls.angle_min = -2.35619 # Minimum angle of laser scan
    ls.angle_max = 2.35619 # Maximum angle of laser scan (270 degrees)
    ls.angle_increment = 0.004363323 # Angular resolution of laser scan (0.25 degree)
    ls.time_increment = (1 / lidar_scan_rate) / 360 # Time required to scan 1 degree
    ls.scan_time = ls.time_increment * 360 # Time required to complete a scan of 360 degrees
    ls.range_min = 0.06 # Minimum sensor range (in meters)
    ls.range_max = 10.0 # Maximum sensor range (in meters)
    ls.ranges = lidar_range_array
    ls.intensities = lidar_intensity_array
    return ls

def create_image_msg(image_array, frame_id):
    img = cv_bridge.cv2_to_imgmsg(image_array, encoding="rgb8")
    img.header = Header()
    img.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    img.header.frame_id = frame_id
    return img

def broadcast_transform(child_frame_id, parent_frame_id, position_tf, orientation_tf):
    # TRACK3_TF_PUBLISHER_FIX
    if not hasattr(autodrive_incoming_bridge, '_shared_tf_broadcaster'):
        autodrive_incoming_bridge._shared_tf_broadcaster = (
            tf2_ros.TransformBroadcaster(autodrive_incoming_bridge)
        )

    tb = autodrive_incoming_bridge._shared_tf_broadcaster
    tf = TransformStamped()
    tf.header.stamp = autodrive_incoming_bridge.get_clock().now().to_msg()
    tf.header.frame_id = parent_frame_id
    tf.child_frame_id = child_frame_id
    tf.transform.translation.x = position_tf[0] # Pos X
    tf.transform.translation.y = position_tf[1] # Pos Y
    tf.transform.translation.z = position_tf[2] # Pos Z
    tf.transform.rotation.x = orientation_tf[0] # Quat X
    tf.transform.rotation.y = orientation_tf[1] # Quat Y
    tf.transform.rotation.z = orientation_tf[2] # Quat Z
    tf.transform.rotation.w = orientation_tf[3] # Quat W
    tb.sendTransform(tf)

#########################################################
# ROS 2 PUBLISHER FUNCTIONS
#########################################################

def publish_actuator_feedbacks(v, throttle, steering):
    publishers['pub_throttle_' + v].publish(create_float_msg(throttle))
    publishers['pub_steering_' + v].publish(create_float_msg(steering))

def publish_encoder_data(v, encoder_angles):
    publishers['pub_left_encoder_' + v].publish(create_joint_state_msg(encoder_angles[0], "left_encoder", frame(v, "left_encoder")))
    publishers['pub_right_encoder_' + v].publish(create_joint_state_msg(encoder_angles[1], "right_encoder", frame(v, "right_encoder")))

def publish_ips_data(v, position):
    publishers['pub_ips_' + v].publish(create_point_msg(position))

def publish_imu_data(v, orientation_quaternion, angular_velocity, linear_acceleration):
    publishers['pub_imu_' + v].publish(create_imu_msg(orientation_quaternion, angular_velocity, linear_acceleration, frame(v, 'imu')))

def publish_lidar_scan(v, lidar_scan_rate, lidar_range_array, lidar_intensity_array):
    publishers['pub_lidar_' + v].publish(create_laser_scan_msg(lidar_scan_rate, lidar_range_array.tolist(), lidar_intensity_array.tolist(), frame(v, 'lidar')))

def publish_camera_images(v, front_camera_image):
    publishers['pub_front_camera_' + v].publish(create_image_msg(front_camera_image, frame(v, "front_camera")))

#########################################################
# PER-VEHICLE DATA PROCESSING
#########################################################

def process_vehicle(v, key, data):
    # Actuator feedbacks
    throttle = float(data[key + "Throttle"])
    steering = float(data[key + "Steering"])
    publish_actuator_feedbacks(v, throttle, steering)
    # Wheel encoders
    encoder_angles = np.fromstring(data[key + "Encoder Angles"], dtype=float, sep=' ')
    publish_encoder_data(v, encoder_angles)
    # IPS
    position = np.fromstring(data[key + "Position"], dtype=float, sep=' ')
    publish_ips_data(v, position)
    # IMU
    orientation_quaternion = np.fromstring(data[key + "Orientation Quaternion"], dtype=float, sep=' ')
    angular_velocity = np.fromstring(data[key + "Angular Velocity"], dtype=float, sep=' ')
    linear_acceleration = np.fromstring(data[key + "Linear Acceleration"], dtype=float, sep=' ')
    publish_imu_data(v, orientation_quaternion, angular_velocity, linear_acceleration)
    # Cooordinate transforms
    broadcast_transform(v, "map", position, orientation_quaternion) # Vehicle frame defined at center of rear axle
    broadcast_transform(frame(v, "left_encoder"), v, np.asarray([0.0, 0.118, 0.0]), quaternion_from_euler(0.0, 120*encoder_angles[0]%6.283, 0.0))
    broadcast_transform(frame(v, "right_encoder"), v, np.asarray([0.0, -0.118, 0.0]), quaternion_from_euler(0.0, 120*encoder_angles[1]%6.283, 0.0))
    broadcast_transform(frame(v, "ips"), v, np.asarray([0.08, 0.0, 0.055]), np.asarray([0.0, 0.0, 0.0, 1.0]))
    broadcast_transform(frame(v, "imu"), v, np.asarray([0.08, 0.0, 0.055]), np.asarray([0.0, 0.0, 0.0, 1.0]))
    broadcast_transform(frame(v, "lidar"), v, np.asarray([0.2733, 0.0, 0.096]), np.asarray([0.0, 0.0, 0.0, 1.0]))
    broadcast_transform(frame(v, "front_camera"), v, np.asarray([-0.015, 0.0, 0.15]), np.asarray([0, 0.0871557, 0, 0.9961947]))
    broadcast_transform(frame(v, "front_left_wheel"), v, np.asarray([0.33, 0.118, 0.0]), quaternion_from_euler(0.0, 0.0, np.arctan((2*0.141537*np.tan(steering))/(2*0.141537-2*0.0765*np.tan(steering)))))
    broadcast_transform(frame(v, "front_right_wheel"), v, np.asarray([0.33, -0.118, 0.0]), quaternion_from_euler(0.0, 0.0, np.arctan((2*0.141537*np.tan(steering))/(2*0.141537+2*0.0765*np.tan(steering)))))
    broadcast_transform(frame(v, "rear_left_wheel"), v, np.asarray([0.0, 0.118, 0.0]), quaternion_from_euler(0.0, encoder_angles[0]%6.283, 0.0))
    broadcast_transform(frame(v, "rear_right_wheel"), v, np.asarray([0.0, -0.118, 0.0]), quaternion_from_euler(0.0, encoder_angles[1]%6.283, 0.0))
    # LIDAR
    lidar_scan_rate = float(data[key + "LIDAR Scan Rate"])
    lidar_range_array = np.fromstring(data[key + "LIDAR Range Array"], dtype=float, sep=' ')
    lidar_intensity_array = np.fromstring(data[key + "LIDAR Intensity Array"], dtype=float, sep=' ')
    publish_lidar_scan(v, lidar_scan_rate, lidar_range_array, lidar_intensity_array)
    # Cameras
    front_camera_image = np.asarray(Image.open(BytesIO(base64.b64decode(data[key + "Front Camera Image"]))))
    publish_camera_images(v, front_camera_image)

#########################################################
# WEBSOCKET SERVER INFRASTRUCTURE
#########################################################

# Initialize the server
sio = socketio.Server(async_mode='gevent')

# Registering "connect" event handler for the server
@sio.on('connect')
def connect(sid, environ):
    print("Connected!")

# Registering "Bridge" event handler for the server
@sio.on('Bridge')
def bridge(sid, data):
    # Get package's shared directory path
    package_share_directory = get_package_share_directory('autodrive_f1tenth')

    # Wait for data to become available
    if data:
        # Try to read data from shared config file
        api_config = configparser.ConfigParser()
        try:
            api_config.read(package_share_directory+'/api_config.ini')
            # Update vehicle control commands
            for v in config.VEHICLES:
                throttle_commands[v] = float(api_config[v]['throttle_command'])
                steering_commands[v] = float(api_config[v]['steering_command'])

        # Pass if file cannot be read
        except:
            pass

        reply = {}
        for i, v in enumerate(config.VEHICLES, start=1):
            key = 'V%d ' % i
            # Skip vehicles that the simulator does not send
            if (key + 'Throttle') not in data:
                continue
            process_vehicle(v, key, data)
            reply[key + 'Throttle'] = str(throttle_commands[v])
            reply[key + 'Steering'] = str(steering_commands[v])

        # Vehicle control commands
        sio.emit('Bridge', data=reply)

#########################################################
# AUTODRIVE ROS 2 INCOMING BRIDGE INFRASTRUCTURE
#########################################################

def main():
    # Global declarations
    global autodrive_incoming_bridge, cv_bridge, publishers

    # ROS 2 infrastructure
    rclpy.init() # Initialize ROS 2 communication for this context
    autodrive_incoming_bridge = rclpy.create_node('autodrive_incoming_bridge') # Create ROS 2 node
    qos_profile = QoSProfile( # Ouality of Service profile
        reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        history=QoSHistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth=1
        )
    cv_bridge = CvBridge() # ROS bridge object for opencv library to handle image data
    publishers = {e.name: autodrive_incoming_bridge.create_publisher(e.type, e.topic, qos_profile)
                  for e in config.pub_sub_dict.publishers} # Publishers

    # Recursive operations while node is alive
    while rclpy.ok():
        app = socketio.WSGIApp(sio) # Create socketio WSGI application
        pywsgi.WSGIServer(('', 4567), app, handler_class=WebSocketHandler).serve_forever() # Deploy as a gevent WSGI server
        rclpy.spin_once(autodrive_incoming_bridge) # Spin the node once

    autodrive_incoming_bridge.destroy_node() # Explicitly destroy the node
    rclpy.shutdown() # Shutdown this context

################################################################################

if __name__ == '__main__':
    main() # Call main function of AutoDRIVE Ecosystem ROS 2 incoming bridge