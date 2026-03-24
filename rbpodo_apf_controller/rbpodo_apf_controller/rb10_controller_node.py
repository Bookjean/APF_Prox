#!/usr/bin/env python3
"""RB10 Controller Node for robot control and trajectory execution.

This node provides ROS2 services for controlling the RB10 robot, including:
- Loading positions/trajectories from YAML files
- Moving to positions
- Executing trajectories
- Setting program mode (REAL/SIMULATION)
- Saving current position to YAML

Services:
    - /rb10_controller/load_yaml: Load positions/trajectories from YAML
    - /rb10_controller/move_to_position: Move to a named position
    - /rb10_controller/execute_trajectory: Execute a named trajectory
    - /rb10_controller/set_program_mode: Set REAL or SIMULATION mode
    - /rb10_controller/save_position: Save current position to YAML
    - /rb10_controller/get_current_position: Get current TCP position

Parameters:
    - robot_ip: Robot IP address (default: '192.168.111.50')
"""

import sys
import os
import time
import yaml
import numpy as np
import threading

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger, SetBool
from std_msgs.msg import String

# Add robotory_rb10_ros2/scripts to path for api.cobot
possible_paths = [
    os.path.join(os.path.dirname(__file__), '../../../robotory_rb10_ros2/scripts'),
    os.path.expanduser('~/rb_ws/src/robotory_rb10_ros2/scripts'),
    '/home/son_rb/rb_ws/src/robotory_rb10_ros2/scripts',
]

COBOT_AVAILABLE = False
for path in possible_paths:
    abs_path = os.path.abspath(path)
    if os.path.exists(os.path.join(abs_path, 'api', 'cobot.py')):
        sys.path.insert(0, abs_path)
        try:
            from api.cobot import *
            COBOT_AVAILABLE = True
            break
        except ImportError:
            continue

if not COBOT_AVAILABLE:
    print("[WARN] api.cobot not available - RB10 controller will not work")


class RB10ControllerNode(Node):
    """RB10 로봇 컨트롤러 ROS2 노드"""
    
    def __init__(self):
        super().__init__('rb10_controller')
        
        # Parameters
        self.declare_parameter('robot_ip', '192.168.111.50')
        robot_ip = self.get_parameter('robot_ip').get_parameter_value().string_value
        
        self.robot_ip = robot_ip
        self.positions = {}
        self.trajectories = {}
        
        # Callback group for services
        self.cb_group = ReentrantCallbackGroup()
        
        # Initialize robot connection
        global COBOT_AVAILABLE
        if COBOT_AVAILABLE:
            try:
                ToCB(self.robot_ip)
                SetProgramMode(PG_MODE.SIMULATION)
                self.get_logger().info(f'Connected to robot at {self.robot_ip}')
            except Exception as e:
                self.get_logger().error(f'Failed to connect to robot: {e}')
                # Don't modify global COBOT_AVAILABLE, just log the error
        
        if not COBOT_AVAILABLE:
            self.get_logger().warn('Robot connection not available - services will fail')
        
        # Services
        self.load_yaml_srv = self.create_service(
            Trigger,
            '/rb10_controller/load_yaml',
            self.load_yaml_callback,
            callback_group=self.cb_group
        )
        
        self.move_to_position_srv = self.create_service(
            Trigger,
            '/rb10_controller/move_to_position',
            self.move_to_position_callback,
            callback_group=self.cb_group
        )
        
        self.execute_trajectory_srv = self.create_service(
            Trigger,
            '/rb10_controller/execute_trajectory',
            self.execute_trajectory_callback,
            callback_group=self.cb_group
        )
        
        self.set_program_mode_srv = self.create_service(
            SetBool,
            '/rb10_controller/set_program_mode',
            self.set_program_mode_callback,
            callback_group=self.cb_group
        )
        
        self.save_position_srv = self.create_service(
            Trigger,
            '/rb10_controller/save_position',
            self.save_position_callback,
            callback_group=self.cb_group
        )
        
        self.get_current_position_srv = self.create_service(
            Trigger,
            '/rb10_controller/get_current_position',
            self.get_current_position_callback,
            callback_group=self.cb_group
        )
        
        # State for service requests
        self.yaml_file_path = None
        self.target_position_name = None
        self.trajectory_name = None
        self.velocity = 100.0
        self.acceleration = 50.0
        self.wait_time = 1.0
        self.position_name_to_save = None
        self.yaml_file_to_save = None
        
        self.get_logger().info('RB10 Controller Node initialized')
        self.get_logger().info('Services available:')
        self.get_logger().info('  - /rb10_controller/load_yaml')
        self.get_logger().info('  - /rb10_controller/move_to_position')
        self.get_logger().info('  - /rb10_controller/execute_trajectory')
        self.get_logger().info('  - /rb10_controller/set_program_mode')
        self.get_logger().info('  - /rb10_controller/save_position')
        self.get_logger().info('  - /rb10_controller/get_current_position')
    
    def load_yaml_callback(self, request, response):
        """Load positions and trajectories from YAML file"""
        if not COBOT_AVAILABLE:
            response.success = False
            response.message = "Robot connection not available"
            return response
        
        # Get YAML file path from parameter or use default
        yaml_file = self.yaml_file_path
        if not yaml_file:
            # Try to get from parameter
            if self.has_parameter('yaml_file'):
                yaml_file = self.get_parameter('yaml_file').get_parameter_value().string_value
            else:
                response.success = False
                response.message = "YAML file path not set. Set 'yaml_file' parameter or use set_yaml_file service"
                return response
        
        if not os.path.exists(yaml_file):
            response.success = False
            response.message = f"YAML file not found: {yaml_file}"
            return response
        
        try:
            with open(yaml_file, 'r') as f:
                data = yaml.safe_load(f)
            
            if 'positions' not in data:
                response.success = False
                response.message = "'positions' key not found in YAML file"
                return response
            
            self.positions = data['positions']
            self.get_logger().info(f"Loaded {len(self.positions)} positions from {yaml_file}")
            
            if 'trajectories' in data:
                self.trajectories = data['trajectories']
                self.get_logger().info(f"Loaded {len(self.trajectories)} trajectories")
            else:
                self.trajectories = {}
            
            response.success = True
            response.message = f"Loaded {len(self.positions)} positions and {len(self.trajectories)} trajectories"
            return response
            
        except Exception as e:
            response.success = False
            response.message = f"Error loading YAML file: {e}"
            return response
    
    def move_to_position_callback(self, request, response):
        """Move to a named position"""
        if not COBOT_AVAILABLE:
            response.success = False
            response.message = "Robot connection not available"
            return response
        
        if not self.target_position_name:
            response.success = False
            response.message = "Position name not set. Set 'target_position_name' parameter"
            return response
        
        if self.target_position_name not in self.positions:
            response.success = False
            response.message = f"Position '{self.target_position_name}' not found. Available: {list(self.positions.keys())}"
            return response
        
        tcp_pos = self.positions[self.target_position_name]
        
        if len(tcp_pos) != 6:
            response.success = False
            response.message = f"Position '{self.target_position_name}' must have 6 TCP values"
            return response
        
        try:
            self._wait_for_resume()
            result = MoveL(tcp_pos[0], tcp_pos[1], tcp_pos[2], tcp_pos[3], tcp_pos[4], tcp_pos[5], 
                          self.velocity, self.acceleration)
            
            if not result:
                if IsPause():
                    self._wait_for_resume()
                    result = MoveL(tcp_pos[0], tcp_pos[1], tcp_pos[2], tcp_pos[3], tcp_pos[4], tcp_pos[5],
                                  self.velocity, self.acceleration)
                    if not result:
                        response.success = False
                        response.message = f"Failed to move to '{self.target_position_name}' after resume"
                        return response
                else:
                    response.success = False
                    response.message = f"Failed to move to '{self.target_position_name}'"
                    return response
            
            # Wait for arrival
            while not self.arrived_to_target():
                if IsPause():
                    self._wait_for_resume()
                time.sleep(0.1)
            
            response.success = True
            response.message = f"Moved to '{self.target_position_name}' successfully"
            return response
            
        except Exception as e:
            response.success = False
            response.message = f"Error moving to position: {e}"
            return response
    
    def execute_trajectory_callback(self, request, response):
        """Execute a named trajectory"""
        if not COBOT_AVAILABLE:
            response.success = False
            response.message = "Robot connection not available"
            return response
        
        if not self.trajectory_name:
            response.success = False
            response.message = "Trajectory name not set. Set 'trajectory_name' parameter"
            return response
        
        if not self.trajectories:
            response.success = False
            response.message = "No trajectories loaded. Load YAML file first"
            return response
        
        if self.trajectory_name not in self.trajectories:
            response.success = False
            response.message = f"Trajectory '{self.trajectory_name}' not found. Available: {list(self.trajectories.keys())}"
            return response
        
        trajectory = self.trajectories[self.trajectory_name]
        
        try:
            for i, position_name in enumerate(trajectory):
                if position_name not in self.positions:
                    response.success = False
                    response.message = f"Position '{position_name}' in trajectory not found"
                    return response
                
                tcp_pos = self.positions[position_name]
                self._wait_for_resume()
                result = MoveL(tcp_pos[0], tcp_pos[1], tcp_pos[2], tcp_pos[3], tcp_pos[4], tcp_pos[5],
                              self.velocity, self.acceleration)
                
                if not result:
                    response.success = False
                    response.message = f"Failed to move to '{position_name}' in trajectory"
                    return response
                
                while not self.arrived_to_target():
                    if IsPause():
                        self._wait_for_resume()
                    time.sleep(0.1)
                
                time.sleep(self.wait_time)
            
            response.success = True
            response.message = f"Trajectory '{self.trajectory_name}' completed successfully"
            return response
            
        except Exception as e:
            response.success = False
            response.message = f"Error executing trajectory: {e}"
            return response
    
    def set_program_mode_callback(self, request, response):
        """Set program mode (REAL or SIMULATION)"""
        if not COBOT_AVAILABLE:
            response.success = False
            response.message = "Robot connection not available"
            return response
        
        try:
            if request.data:  # True = REAL
                if IsInitialized():
                    SetProgramMode(PG_MODE.REAL)
                    self.get_logger().info("Program mode set to REAL")
                    response.success = True
                    response.message = "Program mode set to REAL"
                else:
                    response.success = False
                    response.message = "Robot is not initialized"
            else:  # False = SIMULATION
                SetProgramMode(PG_MODE.SIMULATION)
                self.get_logger().info("Program mode set to SIMULATION")
                response.success = True
                response.message = "Program mode set to SIMULATION"
            
            return response
            
        except Exception as e:
            response.success = False
            response.message = f"Error setting program mode: {e}"
            return response
    
    def save_position_callback(self, request, response):
        """Save current position to YAML file"""
        if not COBOT_AVAILABLE:
            response.success = False
            response.message = "Robot connection not available"
            return response
        
        if not self.position_name_to_save:
            response.success = False
            response.message = "Position name not set. Set 'position_name_to_save' parameter"
            return response
        
        yaml_file = self.yaml_file_to_save
        if not yaml_file:
            response.success = False
            response.message = "YAML file path not set. Set 'yaml_file_to_save' parameter"
            return response
        
        try:
            current_pos = GetCurrentSplitedTCP()
            
            # Load existing data
            if os.path.exists(yaml_file):
                with open(yaml_file, 'r') as f:
                    data = yaml.safe_load(f)
            else:
                data = {'positions': {}}
            
            if 'positions' not in data:
                data['positions'] = {}
            
            # Add new position
            data['positions'][self.position_name_to_save] = [float(j) for j in current_pos]
            
            # Save to file
            with open(yaml_file, 'w') as f:
                yaml.dump(data, f, default_flow_style=False, sort_keys=False)
            
            response.success = True
            response.message = f"Saved position '{self.position_name_to_save}' to {yaml_file}"
            return response
            
        except Exception as e:
            response.success = False
            response.message = f"Error saving position: {e}"
            return response
    
    def get_current_position_callback(self, request, response):
        """Get current TCP position"""
        if not COBOT_AVAILABLE:
            response.success = False
            response.message = "Robot connection not available"
            return response
        
        try:
            current_pos = GetCurrentSplitedTCP()
            pos_str = ', '.join([f'{p:.4f}' for p in current_pos])
            response.success = True
            response.message = f"Current TCP position: [{pos_str}]"
            return response
            
        except Exception as e:
            response.success = False
            response.message = f"Error getting current position: {e}"
            return response
    
    def _wait_for_resume(self):
        """Wait for robot to resume if paused"""
        max_wait_time = 300  # 5 minutes
        check_interval = 0.1
        waited_time = 0.0
        
        while IsPause() and waited_time < max_wait_time:
            if waited_time == 0:
                self.get_logger().info("Robot is paused, waiting for resume...")
            time.sleep(check_interval)
            waited_time += check_interval
        
        if waited_time > 0:
            if waited_time >= max_wait_time:
                self.get_logger().warn(f"Waited {max_wait_time}s for resume, continuing anyway...")
            else:
                self.get_logger().info(f"Robot resumed after {waited_time:.1f}s")
    
    def arrived_to_target(self, target_pos=None, threshold=1.0):
        """Check if robot has arrived at target position"""
        time.sleep(0.2)
        
        if target_pos is None:
            return True
        
        try:
            current_pos = GetCurrentSplitedTCP()
            pos_diff = np.abs(np.asarray(current_pos) - np.asarray(target_pos))
            
            if all(diff < threshold for diff in pos_diff):
                return True
            else:
                return False
        except:
            return True  # Assume arrived if we can't check


def main(args=None):
    rclpy.init(args=args)
    node = RB10ControllerNode()
    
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

