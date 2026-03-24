#!/usr/bin/env python3
"""Interactive Controller Node for RB10 robot with APF support.

This node provides an interactive command-line interface similar to dataset_gen_selfcol.py,
with added APF enable/disable functionality.

UI Options:
    1: Load positions from YAML
    2: Set operation mode (REAL/SIMULATION)
    3: Save current position
    4: Execute trajectory
    5: Execute trajectory WITH recording
    6: APF ON/OFF
    0: EXIT
"""

import sys
import os
import time
import yaml
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger, SetBool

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
    print("[WARN] api.cobot not available - robot control will not work")


class InteractiveControllerNode(Node):
    """대화형 컨트롤러 노드"""
    
    def __init__(self):
        super().__init__('interactive_controller')
        
        # Parameters
        self.declare_parameter('robot_ip', '192.168.111.50')
        robot_ip = self.get_parameter('robot_ip').get_parameter_value().string_value
        
        self.robot_ip = robot_ip
        self.positions = {}
        self.trajectories = {}
        self.apf_enabled = False
        
        # Callback group
        self.cb_group = ReentrantCallbackGroup()
        
        # Service clients for RB10 controller
        self.load_yaml_client = self.create_client(
            Trigger, '/rb10_controller/load_yaml', callback_group=self.cb_group
        )
        self.move_to_position_client = self.create_client(
            Trigger, '/rb10_controller/move_to_position', callback_group=self.cb_group
        )
        self.execute_trajectory_client = self.create_client(
            Trigger, '/rb10_controller/execute_trajectory', callback_group=self.cb_group
        )
        self.set_program_mode_client = self.create_client(
            SetBool, '/rb10_controller/set_program_mode', callback_group=self.cb_group
        )
        self.save_position_client = self.create_client(
            Trigger, '/rb10_controller/save_position', callback_group=self.cb_group
        )
        
        # Service clients for data recorder
        self.start_recording_client = self.create_client(
            Trigger, '/data_recorder/start', callback_group=self.cb_group
        )
        self.stop_recording_client = self.create_client(
            Trigger, '/data_recorder/stop', callback_group=self.cb_group
        )
        
        # Service client for APF controller
        self.apf_enable_client = self.create_client(
            SetBool, '/apf_controller/enable', callback_group=self.cb_group
        )
        
        # Initialize robot connection if available
        if COBOT_AVAILABLE:
            try:
                ToCB(self.robot_ip)
                SetProgramMode(PG_MODE.SIMULATION)
                self.get_logger().info(f'Connected to robot at {self.robot_ip}')
            except Exception as e:
                self.get_logger().error(f'Failed to connect to robot: {e}')
        
        # Default YAML file path
        script_dir = os.path.dirname(os.path.abspath(__file__))
        dataset_dir = os.path.join(script_dir, '../../../../robotory_rb10_ros2/scripts/dataset')
        self.default_yaml = os.path.join(dataset_dir, 'rb10_positions.yaml')
        
        # Start interactive loop in separate thread
        self.interactive_thread = threading.Thread(target=self._interactive_loop, daemon=True)
        self.interactive_thread.start()
        
        self.get_logger().info('Interactive Controller Node initialized')
    
    def _interactive_loop(self):
        """대화형 루프 (별도 스레드에서 실행)"""
        time.sleep(3)  # Wait for nodes to initialize
        
        # Clear screen and show banner
        os.system('clear' if os.name != 'nt' else 'cls')
        
        print("\n" * 3, flush=True)
        print("="*80, flush=True)
        print(" "*20 + "RB10 Robot Controller with Data Recording and APF", flush=True)
        print("="*80, flush=True)
        print("\n" * 2, flush=True)
        
        while rclpy.ok():
            time.sleep(0.2)
            
            # Check robot connection if available
            if COBOT_AVAILABLE:
                if not (IsDataSockConnect() and IsCommandSockConnect()):
                    print("Waiting for robot connection...", flush=True)
                    time.sleep(1)
                    continue
            
            # Show menu once and wait for input (like dataset_gen_selfcol.py)
            print("\n" + "-"*80, flush=True)
            print("Select option:", flush=True)
            print("  1: Load positions from YAML", flush=True)
            print("  2: Set operation mode (REAL/SIMULATION)", flush=True)
            print("  3: Save current position", flush=True)
            print("  4: Execute trajectory", flush=True)
            print("  5: Execute trajectory WITH recording", flush=True)
            print("  6: APF ON/OFF", flush=True)
            print("  0: EXIT", flush=True)
            print("-"*80, flush=True)
            
            # Force stdout flush
            import sys
            sys.stdout.flush()
            sys.stderr.flush()
            
            # Use input() directly - it should block until input is received
            # In ROS2 launch, emulate_tty=True should make this work
            try:
                print("Enter option: ", end='', flush=True)
                comm = sys.stdin.readline().strip()
                if not comm:
                    # Empty input, skip
                    continue
                print(f"[DEBUG] Received: '{comm}'", flush=True)
            except (EOFError, KeyboardInterrupt):
                print("\nExiting...", flush=True)
                break
            except Exception as e:
                print(f"\n[ERROR] Input error: {e}", flush=True)
                import traceback
                traceback.print_exc()
                time.sleep(0.5)
                continue
            
            if not comm:
                print("\n[WARN] Empty input, please enter a valid option", flush=True)
                continue
            
            if comm == "0":
                print("\nEXITING THE PROGRAM...", flush=True)
                break
            
            elif comm == "1":
                # Load YAML file
                print(f"\nEnter YAML file path [{self.default_yaml}]: ", end='', flush=True)
                yaml_file = input().strip()
                if not yaml_file:
                    yaml_file = self.default_yaml
                
                self._load_yaml(yaml_file)
                print("\n", flush=True)
            
            elif comm == "2":
                # Set operation mode
                print("\n[DEBUG] Option 2 selected: Set operation mode", flush=True)
                print("\nSelect mode:", flush=True)
                print("  1: REAL", flush=True)
                print("  2: SIMULATION", flush=True)
                print("Enter mode: ", end='', flush=True)
                try:
                    mode = input().strip()
                    print(f"[DEBUG] Mode input received: '{mode}'", flush=True)
                except (EOFError, KeyboardInterrupt):
                    print("\nCancelled", flush=True)
                    continue
                
                if mode == "1":
                    print("\n[DEBUG] Setting mode to REAL", flush=True)
                    if COBOT_AVAILABLE and IsInitialized():
                        SetProgramMode(PG_MODE.REAL)
                        print("\nMode set to REAL", flush=True)
                    else:
                        print("\nERROR: Robot is not initialized!", flush=True)
                elif mode == "2":
                    print("\n[DEBUG] Setting mode to SIMULATION", flush=True)
                    if COBOT_AVAILABLE:
                        SetProgramMode(PG_MODE.SIMULATION)
                        print("\nMode set to SIMULATION", flush=True)
                    else:
                        print("\nERROR: COBOT not available!", flush=True)
                else:
                    print(f"\nInvalid mode: '{mode}'", flush=True)
            
            elif comm == "3":
                # Save current position
                print("\nEnter name for current position: ", end='', flush=True)
                position_name = input().strip()
                
                print(f"Enter YAML file path [{self.default_yaml}]: ", end='', flush=True)
                yaml_file = input().strip()
                if not yaml_file:
                    yaml_file = self.default_yaml
                
                self._save_position(position_name, yaml_file)
            
            elif comm == "4":
                # Execute trajectory
                if not self.positions:
                    print("\nERROR: No positions loaded. Please load YAML file first (option 1)", flush=True)
                    continue
                
                if not self.trajectories:
                    print("\nERROR: No trajectories defined in YAML", flush=True)
                    continue
                
                print(f"\nAvailable trajectories: {list(self.trajectories.keys())}", flush=True)
                print("Enter trajectory name: ", end='', flush=True)
                trajectory_name = input().strip()
                
                print("Enter velocity [100.0]: ", end='', flush=True)
                vel = input().strip()
                vel = float(vel) if vel else 100.0
                
                print("Enter acceleration [50.0]: ", end='', flush=True)
                acc = input().strip()
                acc = float(acc) if acc else 50.0
                
                print("Enter wait time between waypoints [1.0]: ", end='', flush=True)
                wait_time = input().strip()
                wait_time = float(wait_time) if wait_time else 1.0
                
                # Execute confirmation
                print(f"\nExecute trajectory '{trajectory_name}'?", flush=True)
                print("Continue? (y/n): ", end='', flush=True)
                confirm = input().strip().lower()
                
                if confirm == 'y':
                    self._execute_trajectory(trajectory_name, vel, acc, wait_time)
            
            elif comm == "5":
                # Execute trajectory WITH recording
                if not self.positions:
                    print("\nERROR: No positions loaded. Please load YAML file first (option 1)", flush=True)
                    continue
                
                if not self.trajectories:
                    print("\nERROR: No trajectories defined in YAML", flush=True)
                    continue
                
                print(f"\nAvailable trajectories: {list(self.trajectories.keys())}", flush=True)
                print("Enter trajectory name: ", end='', flush=True)
                trajectory_name = input().strip()
                
                print("Enter velocity [50.0]: ", end='', flush=True)
                vel = input().strip()
                vel = float(vel) if vel else 50.0
                
                print("Enter acceleration [25.0]: ", end='', flush=True)
                acc = input().strip()
                acc = float(acc) if acc else 25.0
                
                print("Enter wait time between waypoints [1.0]: ", end='', flush=True)
                wait_time = input().strip()
                wait_time = float(wait_time) if wait_time else 1.0
                
                print("Enter filename (or press Enter for auto): ", end='', flush=True)
                filename = input().strip()
                if not filename:
                    filename = None
                
                # Execute confirmation
                print(f"\nExecute trajectory '{trajectory_name}' and record data?", flush=True)
                print("Continue? (y/n): ", end='', flush=True)
                confirm = input().strip().lower()
                
                if confirm == 'y':
                    self._execute_trajectory_with_recording(trajectory_name, vel, acc, wait_time, filename)
            
            elif comm == "6":
                # APF ON/OFF
                print("\nAPF Control:", flush=True)
                print("  1: APF ON", flush=True)
                print("  2: APF OFF", flush=True)
                print("Enter choice: ", end='', flush=True)
                apf_choice = input().strip()
                
                if apf_choice == "1":
                    self._apf_on()
                elif apf_choice == "2":
                    self._apf_off()
                else:
                    print("Invalid choice", flush=True)
            
            else:
                print("Invalid option", flush=True)
    
    def _load_yaml(self, yaml_file):
        """Load YAML file"""
        if not os.path.exists(yaml_file):
            print(f"\nERROR: YAML file not found: {yaml_file}", flush=True)
            return False
        
        try:
            with open(yaml_file, 'r') as f:
                data = yaml.safe_load(f)
            
            if 'positions' not in data:
                print("\nERROR: 'positions' key not found in YAML file", flush=True)
                return False
            
            self.positions = data['positions']
            print(f"\nLoaded {len(self.positions)} positions from {yaml_file}", flush=True)
            
            for name, tcp_pos in self.positions.items():
                print(f"  - {name}: {tcp_pos}", flush=True)
            
            if 'trajectories' in data:
                self.trajectories = data['trajectories']
                print(f"\nLoaded {len(self.trajectories)} trajectories:", flush=True)
                for name, waypoints in self.trajectories.items():
                    print(f"  - {name}: {waypoints}", flush=True)
            else:
                self.trajectories = {}
                print("\nNo trajectories defined in YAML", flush=True)
            
            return True
            
        except Exception as e:
            print(f"\nERROR loading YAML file: {e}", flush=True)
            return False
    
    def _save_position(self, position_name, yaml_file):
        """Save current position"""
        if not COBOT_AVAILABLE:
            print("\nERROR: Robot connection not available!", flush=True)
            return
        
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
            data['positions'][position_name] = [float(j) for j in current_pos]
            
            # Save to file
            with open(yaml_file, 'w') as f:
                yaml.dump(data, f, default_flow_style=False, sort_keys=False)
            
            print(f"\nSaved position '{position_name}': {current_pos}", flush=True)
            print(f"  → File: {yaml_file}", flush=True)
            
        except Exception as e:
            print(f"\nERROR saving position: {e}", flush=True)
    
    def _execute_trajectory(self, trajectory_name, vel, acc, wait_time):
        """Execute trajectory"""
        if trajectory_name not in self.trajectories:
            print(f"\nERROR: Trajectory '{trajectory_name}' not found", flush=True)
            return
        
        trajectory = self.trajectories[trajectory_name]
        
        print(f"\nExecuting trajectory '{trajectory_name}' with {len(trajectory)} waypoints", flush=True)
        
        for i, position_name in enumerate(trajectory):
            if position_name not in self.positions:
                print(f"\nERROR: Position '{position_name}' not found", flush=True)
                return
            
            print(f"\n[{i+1}/{len(trajectory)}] Moving to '{position_name}'...", flush=True)
            
            tcp_pos = self.positions[position_name]
            try:
                result = MoveL(tcp_pos[0], tcp_pos[1], tcp_pos[2], tcp_pos[3], tcp_pos[4], tcp_pos[5], vel, acc)
                if not result:
                    print(f"\nERROR: Failed to move to '{position_name}'", flush=True)
                    return
                
                # Wait for arrival
                while not self._arrived_to_target():
                    if IsPause():
                        self._wait_for_resume()
                    time.sleep(0.1)
                
                print(f"  → Arrived at '{position_name}'", flush=True)
                time.sleep(wait_time)
                
            except Exception as e:
                print(f"\nERROR: {e}", flush=True)
                return
        
        print(f"\nTrajectory '{trajectory_name}' completed!", flush=True)
    
    def _execute_trajectory_with_recording(self, trajectory_name, vel, acc, wait_time, filename):
        """Execute trajectory with recording"""
        # Start recording
        if not self._start_recording(filename):
            return
        
        # Execute trajectory
        self._execute_trajectory(trajectory_name, vel, acc, wait_time)
        
        # Stop recording
        self._stop_recording()
    
    def _start_recording(self, filename=None):
        """Start data recording"""
        if not self.start_recording_client.wait_for_service(timeout_sec=2.0):
            print("\nERROR: Data recorder service not available", flush=True)
            return False
        
        req = Trigger.Request()
        future = self.start_recording_client.call_async(req)
        
        # Wait for result with timeout
        timeout = 5.0
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout:
            time.sleep(0.1)
        
        if not future.done():
            print("\nERROR: Service call timeout", flush=True)
            return False
        
        try:
            result = future.result()
            if result.success:
                print(f"\nRecording started: {result.message}", flush=True)
                return True
            else:
                print(f"\nERROR: {result.message}", flush=True)
                return False
        except Exception as e:
            print(f"\nERROR: {e}", flush=True)
            return False
    
    def _stop_recording(self):
        """Stop data recording"""
        if not self.stop_recording_client.wait_for_service(timeout_sec=2.0):
            print("\nERROR: Data recorder service not available", flush=True)
            return False
        
        req = Trigger.Request()
        future = self.stop_recording_client.call_async(req)
        
        # Wait for result with timeout
        timeout = 5.0
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout:
            time.sleep(0.1)
        
        if not future.done():
            print("\nERROR: Service call timeout", flush=True)
            return False
        
        try:
            result = future.result()
            if result.success:
                print(f"\nRecording stopped: {result.message}", flush=True)
                return True
            else:
                print(f"\nERROR: {result.message}", flush=True)
                return False
        except Exception as e:
            print(f"\nERROR: {e}", flush=True)
            return False
    
    def _apf_on(self):
        """Enable APF"""
        if not self.apf_enable_client.wait_for_service(timeout_sec=2.0):
            print("\nERROR: APF controller service not available", flush=True)
            return
        
        req = SetBool.Request()
        req.data = True
        future = self.apf_enable_client.call_async(req)
        
        # Wait for result with timeout
        timeout = 5.0
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout:
            time.sleep(0.1)
        
        if not future.done():
            print("\nERROR: Service call timeout", flush=True)
            return
        
        try:
            result = future.result()
            if result.success:
                self.apf_enabled = True
                print(f"\nAPF ON: {result.message}", flush=True)
            else:
                print(f"\nERROR: {result.message}", flush=True)
        except Exception as e:
            print(f"\nERROR: {e}", flush=True)
    
    def _apf_off(self):
        """Disable APF"""
        if not self.apf_enable_client.wait_for_service(timeout_sec=2.0):
            print("\nERROR: APF controller service not available", flush=True)
            return
        
        req = SetBool.Request()
        req.data = False
        future = self.apf_enable_client.call_async(req)
        
        # Wait for result with timeout
        timeout = 5.0
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout:
            time.sleep(0.1)
        
        if not future.done():
            print("\nERROR: Service call timeout", flush=True)
            return
        
        try:
            result = future.result()
            if result.success:
                self.apf_enabled = False
                print(f"\nAPF OFF: {result.message}", flush=True)
            else:
                print(f"\nERROR: {result.message}", flush=True)
        except Exception as e:
            print(f"\nERROR: {e}", flush=True)
    
    def _wait_for_resume(self):
        """Wait for robot to resume if paused"""
        max_wait_time = 300
        check_interval = 0.1
        waited_time = 0.0
        
        while IsPause() and waited_time < max_wait_time:
            if waited_time == 0:
                print("\n  → Robot is paused, waiting for resume...", flush=True)
            time.sleep(check_interval)
            waited_time += check_interval
        
        if waited_time > 0:
            if waited_time >= max_wait_time:
                print(f"\n  → WARNING: Waited {max_wait_time}s for resume, continuing anyway...", flush=True)
            else:
                print(f"\n  → Robot resumed after {waited_time:.1f}s, continuing...", flush=True)
    
    def _arrived_to_target(self, target_pos=None, threshold=1.0):
        """Check if robot has arrived at target"""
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
            return True


def main(args=None):
    rclpy.init(args=args)
    node = InteractiveControllerNode()
    
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

