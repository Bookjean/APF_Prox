"""Bridge node to convert ROS2 position commands to RB10 API calls.

For RB10 simulation mode, subscribes to /position_controllers/commands
and sends commands to RB10 robot using API.
Also publishes joint states from RB10 program simulation.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import math
import time
import sys
import os

# Add robotory_rb10_ros2/scripts to path for api.cobot import
# Try multiple possible paths (workspace src, install, or relative)
possible_paths = [
    # Workspace src directory (development)
    os.path.join(os.path.expanduser('~'), 'rb_ws', 'src', 'robotory_rb10_ros2', 'scripts'),
    # Relative from current file (if in workspace)
    os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))), 'robotory_rb10_ros2', 'scripts'),
    # From install directory back to src
    os.path.join(os.path.expanduser('~'), 'rb_ws', 'src', 'robotory_rb10_ros2', 'scripts'),
]

for robotory_scripts_dir in possible_paths:
    robotory_scripts_dir = os.path.abspath(robotory_scripts_dir)
    if os.path.exists(robotory_scripts_dir) and robotory_scripts_dir not in sys.path:
        sys.path.insert(0, robotory_scripts_dir)
        break

# Try to import RB10 API
try:
    from api.cobot import (
        ToCB,
        DisConnectToCB,
        CobotInit,
        SetProgramMode,
        PG_MODE,
        MoveJ,
        IsDataSockConnect,
        IsCommandSockConnect,
        GetCurrentSplitedJoint,
        IsPause,
        SendCOMMAND,
        CMD_TYPE,
    )
    API_AVAILABLE = True
except ImportError as e:
    API_AVAILABLE = False
    print(f"[WARN] RB10 API not available. RB10 command bridge will not work. Error: {e}")
    print(f"[WARN] Tried to import from: {robotory_scripts_dir}")


class RB10CommandBridge(Node):
    def __init__(self):
        super().__init__("rb10_command_bridge")
        
        # Declare parameters
        self.declare_parameter("robot_ip", "192.168.111.50")  # Changed to match robotory_rb10_ros2 default
        self.declare_parameter("simulation_mode", "false")  # String type to match launch file
        
        robot_ip = self.get_parameter("robot_ip").value
        simulation_mode_str = self.get_parameter("simulation_mode").value
        # Convert string to bool (launch file passes "true"/"false" as strings)
        if isinstance(simulation_mode_str, str):
            simulation_mode = simulation_mode_str.lower() in ("true", "1", "yes")
        else:
            simulation_mode = bool(simulation_mode_str)
        
        if not API_AVAILABLE:
            self.get_logger().error("RB10 API not available. Cannot initialize bridge.")
            self.get_logger().error("Please check that robotory_rb10_ros2 package is in the workspace")
            self.get_logger().error("and that api.cobot module is accessible")
            # Even without API, we can still publish joint states if available from other sources
            self.connected = False
            return
        
        self.robot_ip = robot_ip
        self.use_simulation = simulation_mode
        
        # Use ServoJ for smooth control (like servo_vr_node)
        # ServoJ is better for continuous control than MoveJ
        self.last_command = None
        self.last_command_time = 0.0
        
        # Initialize RB10 connection
        self.get_logger().info(f"Connecting to RB10 at {robot_ip}")
        try:
            # Note: If servo_vr_node is already connected, this may fail or conflict
            # The robot can only have one active connection at a time
            # Make sure servo_vr_node is paused (send 0 to /teleop_control) before using APF
            ToCB(robot_ip)
            CobotInit()
            SetProgramMode(PG_MODE.SIMULATION if simulation_mode else PG_MODE.REAL)
            self.get_logger().info(f"Connected to RB10 (mode: {'SIMULATION' if simulation_mode else 'REAL'})")
            self.get_logger().warn("WARNING: If servo_vr_node is running, it may conflict with rb10_command_bridge")
            self.get_logger().warn("WARNING: Make sure servo_vr_node is paused (send 0 to /teleop_control) before using APF control")
            self.connected = True
        except Exception as e:
            self.get_logger().error(f"Failed to connect to RB10: {e}")
            self.get_logger().error("This may be because servo_vr_node is already connected to the robot")
            self.get_logger().error("Please pause servo_vr_node first: ros2 topic pub --once /teleop_control std_msgs/msg/UInt8 '{data: 0}'")
            self.connected = False
            return
        
        # Subscribe to position commands
        self.cmd_sub = self.create_subscription(
            Float64MultiArray,
            "/position_controllers/commands",
            self._command_cb,
            10
        )
        
        # Publish joint states from RB10
        self.joint_state_pub = self.create_publisher(JointState, "/rbpodo/joint_states", 10)
        
        # Timer to publish joint states at 100 Hz (matching servo_vr_node)
        self.create_timer(0.01, self._publish_joint_states)
        
        # For velocity calculation
        self.prev_joint_positions = None
        self.prev_timestamp = None
        
        self.get_logger().info("RB10 Command Bridge initialized. Listening to /position_controllers/commands")
        self.get_logger().info("Publishing joint states to /rbpodo/joint_states")
    
    def _command_cb(self, msg):
        """Convert ROS2 joint position command to RB10 ServoJ (like servo_vr_node)."""
        if not self.connected or not API_AVAILABLE:
            return
        
        if len(msg.data) < 6:
            self.get_logger().warn(f"Received command with {len(msg.data)} joints, expected 6")
            return
        
        # Check if robot is paused
        try:
            if IsPause():
                # Robot is paused, don't send commands
                return
        except:
            pass  # IsPause might not be available or might fail
        
        # Convert from radians to degrees
        joints_deg = [math.degrees(float(j)) for j in msg.data[:6]]
        
        # Send command to RB10 using ServoJ (like servo_vr_node)
        # ServoJ provides smoother continuous control than MoveJ
        try:
            if not IsDataSockConnect() or not IsCommandSockConnect():
                # Only log warning occasionally to avoid spam
                if not hasattr(self, '_last_conn_warn') or time.time() - self._last_conn_warn > 5.0:
                    self.get_logger().warn("RB10 sockets not connected")
                    self._last_conn_warn = time.time()
                return
            
            # Use ServoJ for smooth continuous control (matching servo_vr_node behavior)
            # Format: move_servo_j(jnt[j0,j1,j2,j3,j4,j5], time1, time2, gain, lpf_gain)
            # time1: interpolation time (0.002s = 2ms)
            # time2: smoothing time (0.1s = 100ms)
            # gain: control gain (0.02)
            # lpf_gain: low-pass filter gain (0.2)
            msg_cmd = f"move_servo_j(jnt[{','.join(f'{j:.3f}' for j in joints_deg)}],0.002,0.1,0.02,0.2)"
            SendCOMMAND(msg_cmd, CMD_TYPE.MOVE)
            
            # Update last command
            self.last_command = joints_deg.copy()
            self.last_command_time = time.time()
            
        except Exception as e:
            # Only log error occasionally to avoid spam
            if not hasattr(self, '_last_error') or time.time() - self._last_error > 1.0:
                self.get_logger().error(f"Error sending command to RB10: {e}")
                self._last_error = time.time()
    
    def _publish_joint_states(self):
        """Publish current joint states from RB10."""
        if not self.connected or not API_AVAILABLE:
            return
        
        try:
            if not IsDataSockConnect():
                return
            
            # Get current joint positions from RB10 (in degrees)
            jnts = GetCurrentSplitedJoint()
            if jnts and len(jnts) >= 6:
                current_timestamp = self.get_clock().now()
                
                # Convert from degrees to radians
                current_jnt_rad = [math.radians(float(j)) for j in jnts[:6]]
                
                # Calculate joint velocities
                joint_velocities = [0.0] * 6
                if self.prev_joint_positions is not None and self.prev_timestamp is not None:
                    # Calculate time difference in seconds
                    dt_ns = (current_timestamp - self.prev_timestamp).nanoseconds
                    dt = dt_ns / 1e9
                    
                    # Sanity check: dt should be reasonable (between 0.001 and 1.0 seconds)
                    # For 100Hz loop, dt should be around 0.01 seconds
                    if dt > 0.001 and dt < 1.0:
                        # Calculate velocity: (current - previous) / dt (rad/s)
                        position_diff = [current_jnt_rad[i] - self.prev_joint_positions[i] for i in range(6)]
                        joint_velocities = [position_diff[i] / dt for i in range(6)]
                
                # Update previous values for next iteration
                self.prev_joint_positions = current_jnt_rad.copy()
                self.prev_timestamp = current_timestamp
                
                msg = JointState()
                msg.header.stamp = current_timestamp.to_msg()
                msg.name = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
                msg.position = current_jnt_rad
                msg.velocity = joint_velocities
                self.joint_state_pub.publish(msg)
        except Exception as e:
            # Silently ignore errors (RB10 might not be ready yet)
            pass
    
    def destroy_node(self):
        if API_AVAILABLE and self.connected:
            try:
                DisConnectToCB()
            except:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    node = RB10CommandBridge()
    
    # Even if API is not available, keep the node running
    # (it might be needed for other purposes, or API might become available later)
    if not API_AVAILABLE:
        node.get_logger().warn("RB10 API not available. Bridge will not control robot.")
        node.get_logger().warn("But node will continue running for potential future use.")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

