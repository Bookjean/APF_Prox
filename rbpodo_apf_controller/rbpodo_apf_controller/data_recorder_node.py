#!/usr/bin/env python3
"""Data Recorder Node for recording robot joint states and sensor data.

This node records joint positions, velocities, and sensor data to a text file
at a specified rate (default 100 Hz).

Topics:
    Subscribes:
        - /joint_states: Joint state data (sensor_msgs/JointState)
        - /sensor_data_collector/data: Aggregated sensor data (Float32MultiArray)
    
Services:
    - /data_recorder/start: Start recording
    - /data_recorder/stop: Stop recording

Parameters:
    - recording_rate: Recording rate in Hz (default: 100.0)
    - output_directory: Directory to save recorded data (default: ~/rb_ws/src/robotory_rb10_ros2/data)
"""

import os
import sys
import time
import threading
import numpy as np
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger, SetBool


class DataRecorderNode(Node):
    """데이터 레코딩 ROS2 노드"""
    
    def __init__(self):
        super().__init__('data_recorder')
        
        # Parameters
        self.declare_parameter('recording_rate', 100.0)
        self.declare_parameter('output_directory', 
                              os.path.expanduser('~/rb_ws/src/robotory_rb10_ros2/data'))
        
        self.recording_rate = self.get_parameter('recording_rate').get_parameter_value().double_value
        self.output_directory = self.get_parameter('output_directory').get_parameter_value().string_value
        
        # Create output directory if it doesn't exist
        os.makedirs(self.output_directory, exist_ok=True)
        
        # Recording state
        self.is_recording = False
        self.recording_file = None
        self.recording_thread = None
        
        # Data storage
        self.latest_joint_state = None
        self.latest_sensor_data = None
        
        # Joint velocity calculation
        self.prev_joint_positions = None
        self.prev_timestamp = None
        
        # Callback group
        self.cb_group = ReentrantCallbackGroup()
        
        # Subscribers
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
            callback_group=self.cb_group
        )
        
        self.sensor_data_sub = self.create_subscription(
            Float32MultiArray,
            '/sensor_data_collector/data',
            self.sensor_data_callback,
            10,
            callback_group=self.cb_group
        )
        
        # Services
        self.start_srv = self.create_service(
            Trigger,
            '/data_recorder/start',
            self.start_recording_callback,
            callback_group=self.cb_group
        )
        
        self.stop_srv = self.create_service(
            Trigger,
            '/data_recorder/stop',
            self.stop_recording_callback,
            callback_group=self.cb_group
        )
        
        self.get_logger().info('Data Recorder Node initialized')
        self.get_logger().info(f'Recording rate: {self.recording_rate} Hz')
        self.get_logger().info(f'Output directory: {self.output_directory}')
    
    def joint_state_callback(self, msg):
        """Joint state callback"""
        self.latest_joint_state = msg
    
    def sensor_data_callback(self, msg):
        """Sensor data callback"""
        self.latest_sensor_data = msg
    
    def start_recording_callback(self, request, response):
        """Start recording data"""
        if self.is_recording:
            response.success = False
            response.message = "Already recording!"
            return response
        
        # Generate filename
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = os.path.join(self.output_directory, f"robot_data_{timestamp}.txt")
        self.recording_file = filename
        
        # Write file header
        try:
            with open(self.recording_file, 'w') as f:
                f.write("# RB10 Robot Data Recording\n")
                f.write(f"# Recording started at: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
                f.write(f"# Recording rate: {self.recording_rate} Hz\n")
                f.write("#\n")
                f.write("# Data format:\n")
                f.write("# timestamp, j1, j2, j3, j4, j5, j6, ")
                f.write("jv1, jv2, jv3, jv4, jv5, jv6, ")
                f.write("prox1, prox2, prox3, prox4, prox5, prox6, prox7, prox8, ")
                f.write("raw1, raw2, raw3, raw4, raw5, raw6, raw7, raw8, ")
                f.write("tof1, tof2, tof3, tof4, tof5, tof6, tof7, tof8\n")
                f.write("# j1-j6: joint positions (degrees)\n")
                f.write("# jv1-jv6: joint velocities (degrees/s)\n")
                f.write("# prox1-prox8: proximity distances (mm)\n")
                f.write("# raw1-raw8: raw distances (mm)\n")
                f.write("# tof1-tof8: ToF distances (mm)\n")
                f.write("#\n")
        except Exception as e:
            response.success = False
            response.message = f"Failed to create recording file: {e}"
            return response
        
        # Reset previous values
        self.prev_joint_positions = None
        self.prev_timestamp = None
        
        # Start recording thread
        self.is_recording = True
        self.recording_thread = threading.Thread(target=self._recording_loop, daemon=True)
        self.recording_thread.start()
        
        self.get_logger().info(f"Recording started: {self.recording_file}")
        response.success = True
        response.message = f"Recording started: {self.recording_file}"
        return response
    
    def stop_recording_callback(self, request, response):
        """Stop recording data"""
        if not self.is_recording:
            response.success = False
            response.message = "Not recording!"
            return response
        
        self.is_recording = False
        
        # Wait for thread to finish
        if self.recording_thread is not None:
            self.recording_thread.join(timeout=2.0)
        
        # Write footer
        try:
            with open(self.recording_file, 'a') as f:
                f.write(f"#\n# Recording stopped at: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
        except:
            pass
        
        filename = self.recording_file
        self.recording_file = None
        
        self.get_logger().info(f"Recording stopped: {filename}")
        response.success = True
        response.message = f"Recording stopped: {filename}"
        return response
    
    def _recording_loop(self):
        """Recording loop (runs in separate thread)"""
        rate_sleep = 1.0 / self.recording_rate
        
        try:
            with open(self.recording_file, 'a') as f:
                while self.is_recording:
                    start_time = time.time()
                    current_timestamp = time.time()
                    
                    # Get timestamp string
                    timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
                    
                    # Get joint positions (convert from rad to degrees if needed)
                    joints = [0.0] * 6
                    if self.latest_joint_state is not None:
                        # Assume joint names are base, shoulder, elbow, wrist1, wrist2, wrist3
                        # or joint_1, joint_2, etc.
                        joint_names = self.latest_joint_state.name
                        joint_positions = self.latest_joint_state.position
                        
                        # Try to find 6 joints
                        if len(joint_positions) >= 6:
                            # Convert from rad to degrees
                            joints = [float(p) * 180.0 / np.pi for p in joint_positions[:6]]
                    
                    # Calculate joint velocities
                    joint_velocities = [0.0] * 6
                    if self.prev_joint_positions is not None and self.prev_timestamp is not None:
                        dt = current_timestamp - self.prev_timestamp
                        if dt > 0.001 and dt < 1.0:  # Sanity check
                            for i in range(6):
                                joint_velocities[i] = (joints[i] - self.prev_joint_positions[i]) / dt
                    
                    # Update previous values
                    self.prev_joint_positions = joints.copy()
                    self.prev_timestamp = current_timestamp
                    
                    # Get sensor data
                    proximity_distances = [0.0] * 8
                    raw_distances = [0.0] * 8
                    tof_distances = [0.0] * 8
                    
                    if self.latest_sensor_data is not None:
                        data = self.latest_sensor_data.data
                        if len(data) >= 24:
                            proximity_distances = list(data[0:8])
                            raw_distances = list(data[8:16])
                            tof_distances = list(data[16:24])
                    
                    # Write data line
                    line = f"{timestamp}"
                    
                    # Joint positions (degrees)
                    for j in joints:
                        line += f", {j:.4f}"
                    
                    # Joint velocities (degrees/s)
                    for jv in joint_velocities:
                        line += f", {jv:.4f}"
                    
                    # Proximity distances (mm)
                    for d in proximity_distances:
                        line += f", {d:.4f}"
                    
                    # Raw distances (mm)
                    for d in raw_distances:
                        line += f", {d:.4f}"
                    
                    # ToF distances (mm)
                    for d in tof_distances:
                        line += f", {d:.4f}"
                    
                    line += "\n"
                    f.write(line)
                    f.flush()
                    
                    # Maintain rate
                    elapsed = time.time() - start_time
                    sleep_time = max(0, rate_sleep - elapsed)
                    time.sleep(sleep_time)
                    
        except Exception as e:
            self.get_logger().error(f"Error in recording loop: {e}")
            import traceback
            traceback.print_exc()
            self.is_recording = False


def main(args=None):
    rclpy.init(args=args)
    node = DataRecorderNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

