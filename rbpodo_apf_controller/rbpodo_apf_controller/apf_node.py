"""APF (Artificial Potential Field) controller node for RB10-1300E.

Moves EE (link6) toward a goal point while avoiding obstacles detected
by 4 ToF sensors mounted on link3, using sensor-point Jacobian (B method).
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Range
from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import Float64MultiArray, Float32MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration
from std_srvs.srv import SetBool
from std_msgs.msg import Bool

from rbpodo_apf_controller.kdl_helper import (
    build_ee_chain,
    build_link3_chain,
    compute_fk,
    compute_jacobian,
    kdl_frame_to_pos_rot,
    rpy_to_rotation_matrix,
)

# Sensor local frame orientations (RPY) and offsets relative to link3
# Matches URDF xacro: link3_tof_x=0.0, link3_tof_y=0.1484,
#   link3_tof_z=0.285075, link3_tof_offset=0.06
SENSOR_CONFIGS = {
    "N": {"offset": np.array([0.06, 0.1484, 0.285075]), "rpy": (0.0, 0.0, 0.0)},
    "S": {"offset": np.array([-0.06, 0.1484, 0.285075]), "rpy": (0.0, 0.0, math.pi)},
    "E": {"offset": np.array([0.0, 0.0884, 0.285075]), "rpy": (0.0, 0.0, -math.pi / 2)},
    "W": {"offset": np.array([0.0, 0.2084, 0.285075]), "rpy": (0.0, 0.0, math.pi / 2)},
}

JOINT_NAMES = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]


class APFController(Node):
    def __init__(self):
        super().__init__("apf_controller")

        # Declare parameters
        self.declare_parameter("control_rate", 100.0)
        self.declare_parameter("dt", 0.01)
        self.declare_parameter("joint_names", JOINT_NAMES)
        self.declare_parameter("q_min", [-3.14] * 6)
        self.declare_parameter("q_max", [3.14] * 6)
        self.declare_parameter("k_att", 1.0)
        self.declare_parameter("k_rep", 5.0)
        self.declare_parameter("k_q", 0.5)
        self.declare_parameter("v_max", 0.5)
        self.declare_parameter("q_limit_margin", 0.1)
        self.declare_parameter("goal_tolerance", 0.005)
        self.declare_parameter("d0", 0.1)  # Legacy: repulsive activation distance (m)
        self.declare_parameter("d0_mm", 100.0)  # Repulsive activation distance (mm)
        self.declare_parameter("ema_alpha", 0.3)
        self.declare_parameter("r_min", 0.02)  # Legacy: minimum distance clamp (m)
        self.declare_parameter("r_min_mm", 20.0)  # Minimum distance clamp (mm)
        self.declare_parameter("tof_fov", 0.174533)  # ~10 deg
        self.declare_parameter("tof_range", 0.5)
        self.declare_parameter("tof_marker_size", 0.06)  # sensor sphere diameter (m)
        self.declare_parameter("ee_offset", [0.0, -0.1153, 0.0])
        self.declare_parameter("use_real_sensor", False)  # Use proximity_distance topic instead of ToF topics
        self.declare_parameter("proximity_range_unit", "mm")  # Unit for individual Range topics: "mm", "m", or "auto"
        self.declare_parameter("proximity_max_range_mm", 200.0)  # Max range in mm for proximity sensor
        self.declare_parameter("sensor_stale_timeout_sec", 0.3)  # Ignore sensor if no update within this period
        self.declare_parameter("use_individual_proximity_sensors", False)  # Use individual /proximity_distance1-4 topics (Range type)
        self.declare_parameter("proximity_sensor_mapping", [1, 2, 3, 4])  # Sensor IDs for [N, S, E, W] directions
        self.declare_parameter("apf_enabled_on_start", True)  # APF enabled state on startup
        self.declare_parameter("auto_enable_on_goal", True)  # Automatically enable APF when goal is received
        self.declare_parameter("show_repulsive_forces", True)  # Show repulsive force arrows in RViz
        self.declare_parameter("show_attractive_forces", True)  # Show attractive force arrows in RViz
        self.declare_parameter("simulation_mode", True)  # True = sim only, False = real+sim
        self.declare_parameter("real_robot_ip", "192.168.111.50")  # Real robot IP address (changed to match robotory_rb10_ros2 default)
        self.declare_parameter("robot_mode", "rviz_sim")  # "rviz_sim", "real"

        # Read parameters
        self.control_rate = self.get_parameter("control_rate").value
        self.dt = self.get_parameter("dt").value
        self.joint_names = self.get_parameter("joint_names").value
        self.q_min = np.array(self.get_parameter("q_min").value)
        self.q_max = np.array(self.get_parameter("q_max").value)
        self.k_att = self.get_parameter("k_att").value
        self.k_rep = self.get_parameter("k_rep").value
        self.k_q = self.get_parameter("k_q").value
        self.v_max = self.get_parameter("v_max").value
        self.q_limit_margin = self.get_parameter("q_limit_margin").value
        self.goal_tolerance = self.get_parameter("goal_tolerance").value
        self.d0 = self.get_parameter("d0").value
        self.d0_mm = float(self.get_parameter("d0_mm").value)
        self.ema_alpha = self.get_parameter("ema_alpha").value
        self.r_min = self.get_parameter("r_min").value
        self.r_min_mm = float(self.get_parameter("r_min_mm").value)
        self.tof_fov = self.get_parameter("tof_fov").value
        self.tof_range = self.get_parameter("tof_range").value
        self.tof_marker_size = self.get_parameter("tof_marker_size").value
        self.use_real_sensor = self.get_parameter("use_real_sensor").value
        self.proximity_range_unit = str(self.get_parameter("proximity_range_unit").value).lower()
        self.proximity_max_range_mm = self.get_parameter("proximity_max_range_mm").value
        self.sensor_stale_timeout_sec = float(self.get_parameter("sensor_stale_timeout_sec").value)
        self.use_individual_proximity_sensors = self.get_parameter("use_individual_proximity_sensors").value
        # Parse proximity_sensor_mapping (can be string or list)
        mapping_param = self.get_parameter("proximity_sensor_mapping").value
        if isinstance(mapping_param, str):
            # Parse string like "[1, 2, 3, 4]" to list
            import ast
            try:
                self.proximity_sensor_mapping = ast.literal_eval(mapping_param)
            except:
                self.proximity_sensor_mapping = [1, 2, 3, 4]  # default
                self.get_logger().warn(f"Failed to parse proximity_sensor_mapping '{mapping_param}', using default [1,2,3,4]")
        else:
            self.proximity_sensor_mapping = mapping_param  # [N, S, E, W] sensor IDs
        apf_enabled_on_start = self.get_parameter("apf_enabled_on_start").value
        self.auto_enable_on_goal = self.get_parameter("auto_enable_on_goal").value
        self.show_repulsive_forces = self.get_parameter("show_repulsive_forces").value
        self.show_attractive_forces = self.get_parameter("show_attractive_forces").value
        self.simulation_mode = self.get_parameter("simulation_mode").value
        self.real_robot_ip = self.get_parameter("real_robot_ip").value
        self.robot_mode = self.get_parameter("robot_mode").value  # "rviz_sim", "real"

        # Build KDL chains
        ee_offset = self.get_parameter("ee_offset").value
        self.chain_ee = build_ee_chain(ee_offset=ee_offset)
        self.chain_link3 = build_link3_chain()

        # Precompute sensor local rotation matrices
        self.sensor_R_local = {}
        for name, cfg in SENSOR_CONFIGS.items():
            self.sensor_R_local[name] = rpy_to_rotation_matrix(*cfg["rpy"])

        # State
        self.q = None  # Current joint positions (6,) - simulation robot
        self.q_real = None  # Real robot joint positions (for initial pose sync)
        self.q_real_initial = None  # Real robot initial pose (set once)
        self.initial_pose_synced = False
        self.p_goal = None  # Goal position in link0 frame (3,)
        # Distance values are stored in millimeters for threshold decisions.
        self.tof_filtered = {d: float("inf") for d in SENSOR_CONFIGS}
        self.sensor_last_update_sec = {d: 0.0 for d in SENSOR_CONFIGS}

        # Subscribers
        # Subscribe to joint states
        # Use /joint_states_mapped which has base~wrist3 naming (from joint_state_mapper)
        # This ensures consistency with URDF and robot_state_publisher
        # Also subscribe to /rbpodo/joint_states for real robot mode (if available)
        self.create_subscription(JointState, "/joint_states_mapped", self._joint_states_cb, 10)
        self.create_subscription(JointState, "/rbpodo/joint_states", self._real_joint_states_cb, 10)
        self.create_subscription(PointStamped, "/apf_goal", self._goal_cb, 10)
        self.create_subscription(Bool, "/apf_show_repulsive_forces", self._show_repulsive_forces_cb, 10)
        self.create_subscription(Bool, "/apf_show_attractive_forces", self._show_attractive_forces_cb, 10)
        
        # Sensor data subscription: either real proximity_distance or individual ToF topics
        if self.use_real_sensor:
            if self.use_individual_proximity_sensors:
                # Subscribe to individual proximity sensor topics (Range type)
                sensor_order = ["N", "S", "E", "W"]
                for i, direction in enumerate(sensor_order):
                    sensor_id = self.proximity_sensor_mapping[i] if i < len(self.proximity_sensor_mapping) else (i + 1)
                    self.create_subscription(
                        Range,
                        f"/proximity_distance{sensor_id}",
                        lambda msg, d=direction: self._proximity_range_cb(msg, d),
                        10,
                    )
                self.get_logger().info("=" * 60)
                self.get_logger().info("REAL SENSOR MODE: Subscribing to individual proximity sensors")
                self.get_logger().info(f"Sensor mapping [N,S,E,W]: {self.proximity_sensor_mapping}")
                self.get_logger().info("Waiting for proximity sensor data...")
                self.get_logger().info("=" * 60)
            else:
                # Subscribe to aggregated proximity_distance topic (Float32MultiArray)
                self.proximity_sub = self.create_subscription(
                    Float32MultiArray,
                    "/proximity_distance",
                    self._proximity_distance_cb,
                    10,
                )
                self.get_logger().info("=" * 60)
                self.get_logger().info("REAL SENSOR MODE: Subscribing to /proximity_distance")
                self.get_logger().info("Waiting for proximity sensor data...")
                self.get_logger().info("")
                self.get_logger().warn("WARNING: If no data is received, check:")
                self.get_logger().warn("  1. Is the proximity sensor publisher running?")
                self.get_logger().warn("  2. Is /proximity_distance topic being published?")
                self.get_logger().warn("  3. Check with: ros2 topic info /proximity_distance")
                self.get_logger().info("=" * 60)
                
                # Start a timer to check if data is received
                self.create_timer(5.0, self._check_proximity_data_received)
        else:
            for direction in SENSOR_CONFIGS:
                self.create_subscription(
                    Range,
                    f"/link3_tof_{direction}/range",
                    lambda msg, d=direction: self._tof_cb(msg, d),
                    10,
                )
            self.get_logger().info("Using simulated ToF sensor data from /link3_tof_*/range")

        # Publishers
        # Both simulation and real robot use /position_controllers/commands
        # In simulation mode: only sim's controller_manager subscribes
        # In real mode: both sim's and real's controller_manager subscribe
        self.cmd_pub = self.create_publisher(Float64MultiArray, "/position_controllers/commands", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/apf_debug/markers", 10)

        # APF enable/disable service
        self.apf_enabled = apf_enabled_on_start
        self.create_service(SetBool, "~/enable", self._enable_cb)

        # Control loop timer
        period = 1.0 / self.control_rate
        self.create_timer(period, self._control_loop)

        state_str = "enabled" if self.apf_enabled else "disabled"
        mode_str = "SIMULATION ONLY" if self.simulation_mode else "REAL + SIMULATION"
        robot_mode_str = self.robot_mode.upper()
        self.get_logger().info("=" * 60)
        self.get_logger().info(f"APF controller initialized")
        self.get_logger().info(f"  - Robot mode: {robot_mode_str}")
        self.get_logger().info(f"  - Mode: {mode_str}")
        self.get_logger().info(f"  - APF state: {state_str}")
        self.get_logger().info(f"  - Sensor mode: {'REAL' if self.use_real_sensor else 'SIMULATED'}")
        if self.use_real_sensor and self.use_individual_proximity_sensors:
            self.get_logger().info(f"  - Proximity Range unit: {self.proximity_range_unit}")
        self.get_logger().info(f"  - Sensor stale timeout: {self.sensor_stale_timeout_sec:.2f}s")
        self.get_logger().info(f"  - d0 (repulsive range): {self.d0_mm:.1f}mm")
        self.get_logger().info(f"  - k_rep (repulsive gain): {self.k_rep}")
        if not self.simulation_mode:
            self.get_logger().info(f"  - Real robot IP: {self.real_robot_ip}")
        self.get_logger().info("=" * 60)

    def _enable_cb(self, request, response):
        self.apf_enabled = request.data
        if not self.apf_enabled:
            self.p_goal = None
        state = "enabled" if self.apf_enabled else "disabled (goal cleared)"
        response.success = True
        response.message = f"APF {state}"
        self.get_logger().info(f"APF {state}")
        return response

    def _joint_states_cb(self, msg):
        """Process simulation robot joint states."""
        try:
            if not msg.name or len(msg.position) < 6:
                return
            # Map by joint name to handle arbitrary ordering
            # Convert to list to avoid numpy array issues
            positions = list(msg.position) if hasattr(msg.position, '__iter__') else []
            if len(positions) < 6:
                return
            name_to_pos = dict(zip(msg.name, positions))
            try:
                self.q = np.array([float(name_to_pos[n]) for n in self.joint_names], dtype=np.float64)
            except KeyError as e:
                # Log missing joint names for debugging (only once)
                missing = [n for n in self.joint_names if n not in name_to_pos]
                if missing and not hasattr(self, '_joint_missing_logged'):
                    self.get_logger().warn(
                        f"Missing joints in /joint_states_mapped: {missing}. "
                        f"Available: {msg.name}"
                    )
                    self._joint_missing_logged = True
                return
        except Exception as e:
            if not hasattr(self, '_joint_cb_error_logged'):
                self.get_logger().error(f"Error in _joint_states_cb: {e}")
                self._joint_cb_error_logged = True
            return
    
    def _real_joint_states_cb(self, msg):
        """Process real robot joint states."""
        if len(msg.position) < 6:
            return
        # Map joint_1~6 to base~wrist3
        joint_map = {
            "joint_1": "base",
            "joint_2": "shoulder",
            "joint_3": "elbow",
            "joint_4": "wrist1",
            "joint_5": "wrist2",
            "joint_6": "wrist3",
        }
        name_to_pos = dict(zip(msg.name, msg.position))
        try:
            mapped_positions = []
            for joint_name in self.joint_names:
                # Find corresponding joint_* name
                for j1_name, mapped_name in joint_map.items():
                    if mapped_name == joint_name and j1_name in name_to_pos:
                        mapped_positions.append(name_to_pos[j1_name])
                        break
                else:
                    return  # Missing joint

            self.q_real = np.array(mapped_positions)

            # Set initial pose once
            if not self.initial_pose_synced and self.q_real is not None:
                self.q_real_initial = self.q_real.copy()
                if self.q is not None:
                    # Sync simulation to real robot's initial pose
                    # IMPORTANT: Only sync simulation robot, do NOT send commands to real robot
                    # This prevents the real robot from moving to initial pose on startup
                    self._sync_sim_to_real_initial(send_command=False)
                self.initial_pose_synced = True
                self.get_logger().info(
                    f"Synced simulation to real robot initial pose: {self.q_real_initial}"
                )
                self.get_logger().info(
                    f"  → Real robot will maintain its current pose (no movement)"
                )
        except Exception as e:
            self.get_logger().warn(f"Error processing real joint states: {e}")

    def _sync_sim_to_real_initial(self, send_command=True):
        """Set simulation robot to real robot's initial pose.
        
        Args:
            send_command: If True, publish command to /position_controllers/commands.
                        If False, only update internal state (for initial sync to avoid moving real robot).
        """
        if self.q_real_initial is not None:
            # Update internal state
            self.q = self.q_real_initial.copy()
            
            # Only send command if explicitly requested (and not during initial sync)
            # During initial sync, we don't want to move the real robot
            if send_command and self.simulation_mode:
                # Only send command in simulation mode (rviz_sim)
                # In real mode, we should NOT send commands during initial sync
                # because the real robot should maintain its current pose
                msg = Float64MultiArray()
                msg.data = self.q_real_initial.tolist()
                self.cmd_pub.publish(msg)
                self.get_logger().info(f"  → Sent initial pose command to simulation robot")
            else:
                self.get_logger().info(f"  → Updated internal state only (real robot maintains current pose)")

    def _goal_cb(self, msg):
        self.p_goal = np.array([msg.point.x, msg.point.y, msg.point.z])
        if not self.apf_enabled and self.auto_enable_on_goal:
            self.apf_enabled = True
            self.get_logger().info("APF auto-enabled by new goal")
        elif not self.apf_enabled:
            self.get_logger().warn("Goal received but APF is disabled. Enable APF manually to start control.")
        self.get_logger().info(
            f"Goal received: [{self.p_goal[0]:.3f}, {self.p_goal[1]:.3f}, {self.p_goal[2]:.3f}]"
        )
    
    def _show_repulsive_forces_cb(self, msg):
        """Callback for repulsive force visualization control"""
        self.show_repulsive_forces = msg.data
        if msg.data:
            self.get_logger().info("Repulsive force visualization: ENABLED")
        else:
            self.get_logger().info("Repulsive force visualization: DISABLED")
    
    def _show_attractive_forces_cb(self, msg):
        """Callback for attractive force visualization control"""
        self.show_attractive_forces = msg.data
        if msg.data:
            self.get_logger().info("Attractive force visualization: ENABLED")
        else:
            self.get_logger().info("Attractive force visualization: DISABLED")

    def _tof_cb(self, msg, direction):
        # Store in mm for unified threshold handling.
        raw = msg.range * 1000.0
        alpha = self.ema_alpha
        prev = self.tof_filtered[direction]
        if math.isinf(prev):
            self.tof_filtered[direction] = raw
        else:
            self.tof_filtered[direction] = alpha * raw + (1.0 - alpha) * prev
        self.sensor_last_update_sec[direction] = self.get_clock().now().nanoseconds / 1e9

    def _proximity_range_cb(self, msg, direction):
        """Process individual proximity sensor Range message.
        
        Converts Range message to meters and applies EMA filter.
        Ignores invalid 0mm readings from disconnected sensors.
        """
        # Convert unit based on parameter to avoid ambiguous auto-detection.
        # - "mm": treat incoming Range fields as millimeters.
        # - "m": treat incoming Range fields as meters.
        # - "auto": legacy heuristic fallback.
        unit = self.proximity_range_unit
        if unit == "mm":
            raw_mm = msg.range
            max_range_mm = msg.max_range
        elif unit == "m":
            raw_mm = msg.range * 1000.0
            max_range_mm = msg.max_range * 1000.0
        else:
            if msg.range > 1.0 or msg.max_range > 10.0:
                raw_mm = msg.range
                max_range_mm = msg.max_range
            else:
                raw_mm = msg.range * 1000.0
                max_range_mm = msg.max_range * 1000.0
        
        # 0mm는 초근접 상황으로 취급하고, 이후 r_min_mm 클램프로 안정화한다.
        # 이렇게 하면 0을 무시하지 않으면서도 repulsive force 폭주를 방지할 수 있다.
        if raw_mm < 0.0:
            return
        
        # Clamp to valid range
        if raw_mm < 0:
            raw_mm = 0.0
        if raw_mm > max_range_mm:
            raw_mm = max_range_mm
        
        # Apply EMA filter
        alpha = self.ema_alpha
        prev = self.tof_filtered[direction]
        if math.isinf(prev):
            self.tof_filtered[direction] = raw_mm
        else:
            self.tof_filtered[direction] = alpha * raw_mm + (1.0 - alpha) * prev
        self.sensor_last_update_sec[direction] = self.get_clock().now().nanoseconds / 1e9
        
        # Log first message only
        if not hasattr(self, '_proximity_range_logged'):
            self._proximity_range_logged = {}
        if direction not in self._proximity_range_logged:
            self._proximity_range_logged[direction] = True
            self.get_logger().info(
                f"Proximity sensor {direction} connected: "
                f"unit={unit}, raw={msg.range:.3f}, "
                f"converted={raw_mm:.1f}mm (filtered: {self.tof_filtered[direction]:.1f}mm)"
            )

    def _check_proximity_data_received(self):
        """Check if proximity data has been received (called periodically)."""
        if self.use_real_sensor:
            if not hasattr(self, '_proximity_first_msg'):
                self.get_logger().warn(
                    "⚠️  No proximity_distance data received yet! "
                    "Check if the sensor publisher is running."
                )
                # Check topic info
                import subprocess
                try:
                    result = subprocess.run(
                        ["ros2", "topic", "info", "/proximity_distance"],
                        capture_output=True,
                        text=True,
                        timeout=1.0
                    )
                    if "Publisher count: 0" in result.stdout:
                        self.get_logger().error(
                            "❌ No publisher found for /proximity_distance topic!"
                        )
                        self.get_logger().info(
                            "   Start the proximity sensor publisher or ecan_driver node."
                        )
                except:
                    pass

    def _proximity_distance_cb(self, msg):
        """Process proximity_distance topic (Float32MultiArray, mm).
        
        Expected format: [N, S, E, W] distances in mm.
        If array has fewer elements, map to available sensors.
        """
        if not hasattr(self, '_proximity_first_msg'):
            self._proximity_first_msg = True
            self.get_logger().info("=" * 60)
            self.get_logger().info("*** FIRST proximity_distance message received! ***")
            self.get_logger().info(f"Message type: {type(msg).__name__}")
            self.get_logger().info(f"Message data: {msg.data}")
            self.get_logger().info("=" * 60)
        
        if not msg.data:
            self.get_logger().warn("Received empty proximity_distance message (msg.data is empty)")
            return
        
        # Map array elements to sensor directions
        # Expected order: [N, S, E, W] or at least first element for all sensors
        sensor_order = ["N", "S", "E", "W"]
        
        # Debug: log first few messages to verify data reception
        if not hasattr(self, '_proximity_msg_count'):
            self._proximity_msg_count = 0
        self._proximity_msg_count += 1
        if self._proximity_msg_count <= 3:
            self.get_logger().info(
                f"[MSG #{self._proximity_msg_count}] Proximity data: {len(msg.data)} values, "
                f"data={[f'{d:.1f}' for d in msg.data[:4]]}mm"
            )
        
        # If only one value, use it for all sensors (minimum distance mode)
        if len(msg.data) == 1:
            raw_mm = msg.data[0]
            # Clamp to max range
            if raw_mm > self.proximity_max_range_mm:
                raw_mm = self.proximity_max_range_mm
            
            # Apply to all sensors
            for direction in sensor_order:
                alpha = self.ema_alpha
                prev = self.tof_filtered[direction]
                if math.isinf(prev):
                    self.tof_filtered[direction] = raw_mm
                else:
                    self.tof_filtered[direction] = alpha * raw_mm + (1.0 - alpha) * prev
                self.sensor_last_update_sec[direction] = self.get_clock().now().nanoseconds / 1e9
            
            if self._proximity_msg_count <= 5:
                self.get_logger().info(
                    f"Applied single value {raw_mm:.1f}mm to all sensors, "
                    f"filtered={self.tof_filtered['N']:.1f}mm"
                )
        else:
            # Multiple values: map to sensors in order [N, S, E, W]
            for i, direction in enumerate(sensor_order):
                if i < len(msg.data):
                    raw_mm = msg.data[i]
                    # Clamp to max range
                    if raw_mm > self.proximity_max_range_mm:
                        raw_mm = self.proximity_max_range_mm
                    
                    alpha = self.ema_alpha
                    prev = self.tof_filtered[direction]
                    if math.isinf(prev):
                        self.tof_filtered[direction] = raw_mm
                    else:
                        self.tof_filtered[direction] = alpha * raw_mm + (1.0 - alpha) * prev
                    self.sensor_last_update_sec[direction] = self.get_clock().now().nanoseconds / 1e9
            
            if self._proximity_msg_count <= 5:
                filtered_str = ", ".join([f"{self.tof_filtered[d]:.1f}" for d in sensor_order])
                self.get_logger().info(
                    f"Mapped {len(msg.data)} values to sensors [N,S,E,W], "
                    f"filtered distances (mm): [{filtered_str}]"
                )

    def _control_loop(self):
        # Guard: need joint states
        if self.q is None:
            return

        q = self.q.copy()
        now_sec = self.get_clock().now().nanoseconds / 1e9

        # --- FK ---
        frame_ee = compute_fk(self.chain_ee, q)
        p_ee, _ = kdl_frame_to_pos_rot(frame_ee)

        frame_link3 = compute_fk(self.chain_link3, q[:3])
        p_link3, R_link3 = kdl_frame_to_pos_rot(frame_link3)

        # --- Precompute sensor world poses (always, for FOV viz) ---
        sensor_vis = []  # [(direction, p_sensor, R_sensor_world), ...]
        for direction, cfg in SENSOR_CONFIGS.items():
            R_sw = R_link3 @ self.sensor_R_local[direction]
            p_s = p_link3 + R_link3 @ cfg["offset"]
            sensor_vis.append((direction, p_s, R_sw))

        # --- APF disabled: publish viz only ---
        if not self.apf_enabled:
            self._publish_markers(p_ee, self.p_goal, np.zeros(3), [], sensor_vis)
            return

        # --- If APF enabled but no goal: only publish visualization, don't send commands ---
        # This prevents unwanted movement when only repulsive forces are active without a goal
        if self.p_goal is None:
            # No goal: only visualize repulsive forces, but don't send commands
            # This prevents small movements due to sensor noise when no goal is set
            tau_rep_viz = np.zeros(6)
            rep_arrows = []
            for direction, p_sensor, R_sensor_world in sensor_vis:
                cfg = SENSOR_CONFIGS[direction]
                r_raw_mm = self.tof_filtered[direction]
                if self.sensor_stale_timeout_sec > 0.0:
                    last = self.sensor_last_update_sec.get(direction, 0.0)
                    if last <= 0.0 or (now_sec - last) > self.sensor_stale_timeout_sec:
                        r_raw_mm = float("inf")
                r_i_mm = max(r_raw_mm, self.r_min_mm)
                if r_i_mm <= self.d0_mm:
                    r_i = r_i_mm / 1000.0
                    d0 = self.d0_mm / 1000.0
                    n_i = -(R_sensor_world @ np.array([1.0, 0.0, 0.0]))
                    F_rep_mag = self.k_rep * (1.0 / r_i - 1.0 / d0) * (1.0 / (r_i ** 2))
                    F_rep = F_rep_mag * n_i
                    rep_arrows.append((p_sensor, F_rep))
            self._publish_markers(p_ee, None, np.zeros(3), rep_arrows, sensor_vis)
            return

        # --- Attractive force (goal exists) ---
        F_att = np.zeros(3)
        # --- Check goal reached ---
        err = np.linalg.norm(self.p_goal - p_ee)
        goal_reached = err < self.goal_tolerance

        # --- Jacobians for attractive force ---
        J_ee_full = compute_jacobian(self.chain_ee, q)  # (6,6)
        J_ee_v = J_ee_full[:3, :]  # linear velocity part (3,6)

        # --- Attractive force ---
        # When goal is already reached, keep attractive term zero so repulsive term can
        # still move the robot away from obstacles without being frozen at current pose.
        err_vec = self.p_goal - p_ee
        err_mag = np.linalg.norm(err_vec)
        if goal_reached:
            F_att = np.zeros(3)
        else:
            # Use distance-based scaling to ensure movement even when very close to goal
            if err_mag > 0.001:  # Avoid division by zero
                # Minimum attractive force to ensure continued movement when close to goal
                # This prevents the robot from getting stuck just before reaching the goal
                # Increase minimum force when very close to goal
                if err_mag < 0.05:  # Very close (5cm)
                    min_att_force = 1.5  # Stronger minimum force when very close
                elif err_mag < 0.1:  # Close (10cm)
                    min_att_force = 1.2  # Medium minimum force
                else:
                    min_att_force = 0.8  # Normal minimum force
                att_force_mag = max(self.k_att * err_mag, min_att_force)
                F_att = (att_force_mag / err_mag) * err_vec
            else:
                F_att = np.zeros(3)

        # --- Jacobians for repulsive force (always needed) ---
        J3_full = compute_jacobian(self.chain_link3, q[:3])  # (6,3)
        J3_v = J3_full[:3, :]  # (3,3)
        J3_w = J3_full[3:, :]  # (3,3)

        # --- Repulsive forces ---
        tau_rep = np.zeros(6)
        rep_arrows = []  # For visualization: list of (position, force_vector)

        # Debug: log sensor distances periodically
        if not hasattr(self, '_rep_force_log_count'):
            self._rep_force_log_count = 0
        self._rep_force_log_count += 1
        should_log = (self._rep_force_log_count % 100 == 0)  # Log every 100 control cycles (~1 second at 100Hz)

        for direction, p_sensor, R_sensor_world in sensor_vis:
            cfg = SENSOR_CONFIGS[direction]
            r_raw_mm = self.tof_filtered[direction]
            stale = False
            if self.sensor_stale_timeout_sec > 0.0:
                last = self.sensor_last_update_sec.get(direction, 0.0)
                if last <= 0.0 or (now_sec - last) > self.sensor_stale_timeout_sec:
                    stale = True
                    r_raw_mm = float("inf")
            r_i_mm = max(r_raw_mm, self.r_min_mm)

            # Debug logging
            if should_log:
                self.get_logger().info(
                    f"Sensor {direction}: raw={r_raw_mm:.1f}mm, "
                    f"r_i={r_i_mm:.1f}mm, d0={self.d0_mm:.1f}mm, "
                    f"active={'YES' if r_i_mm <= self.d0_mm else 'NO (too far)'}"
                )
                if stale:
                    self.get_logger().warn(f"  -> Sensor {direction} data is stale; ignored")

            # 100mm (d0) 이내에서만 repulsive force 계산
            # r_i가 d0보다 크면 repulsive force를 계산하지 않음
            if r_i_mm > self.d0_mm:
                if should_log:
                    self.get_logger().info(
                        f"  -> Skipping repulsive force for {direction}: "
                        f"r_i={r_i_mm:.1f}mm > d0={self.d0_mm:.1f}mm"
                    )
                continue

            r_i = r_i_mm / 1000.0
            d0 = self.d0_mm / 1000.0

            # Sensor normal in world frame: -(R_sensor_world @ [1,0,0])
            n_i = -(R_sensor_world @ np.array([1.0, 0.0, 0.0]))

            # Repulsive magnitude
            alpha_i = self.k_rep * (1.0 / r_i - 1.0 / d0) / (r_i * r_i)
            F_rep_i = alpha_i * n_i

            if should_log:
                self.get_logger().info(
                    f"  -> Repulsive force {direction}: |F|={np.linalg.norm(F_rep_i):.3f}N, "
                    f"alpha={alpha_i:.3f}"
                )

            # Sensor point Jacobian (3x6, padded with zeros for joints 4-6)
            offset_world = R_link3 @ cfg["offset"]
            J_si = np.zeros((3, 6))
            for j in range(3):
                J_si[:, j] = J3_v[:, j] + np.cross(J3_w[:, j], offset_world)

            # Accumulate repulsive torque
            tau_rep += J_si.T @ F_rep_i
            rep_arrows.append((p_sensor, F_rep_i))
        
        if should_log and len(rep_arrows) > 0:
            self.get_logger().info(
                f"Total repulsive forces: {len(rep_arrows)} sensors active, "
                f"|tau_rep|={np.linalg.norm(tau_rep):.3f}"
            )
        elif should_log:
            self.get_logger().warn(
                f"No repulsive forces active! All sensors beyond d0={self.d0_mm:.1f}mm"
            )

        # --- Total joint torque ---
        tau = J_ee_v.T @ F_att + tau_rep

        # --- Joint velocity ---
        qdot = self.k_q * tau

        # --- Minimum velocity threshold to prevent getting stuck near goal ---
        # When very close to goal, ensure minimum movement to reach it
        max_qdot = np.max(np.abs(qdot))
        err_vec = self.p_goal - p_ee
        err_mag = np.linalg.norm(err_vec)
        
        # If velocity is too small OR we're close to goal but not reached, apply stronger push
        if max_qdot < 0.15 or (err_mag > 0.001 and err_mag < self.goal_tolerance * 3):
            # Apply stronger direct push towards goal to prevent getting stuck
            if err_mag > 0.001:
                # Minimum joint velocity (rad/s) - increased significantly
                min_qdot = 0.2  # Increased from 0.1 to 0.2 for stronger push
                direction = err_vec / err_mag
                # Convert to joint space using Jacobian
                jacobian_norm = max(np.linalg.norm(J_ee_v.T @ direction), 0.01)
                min_force = min_qdot / (self.k_q * jacobian_norm)
                F_att_min = min_force * direction
                tau_min = J_ee_v.T @ F_att_min
                qdot = qdot + self.k_q * tau_min
                
                # Also boost the attractive force directly
                if err_mag < 0.05:  # Very close to goal
                    F_att = F_att * 1.5  # Boost attractive force by 50%

        # --- Velocity saturation ---
        max_qdot = np.max(np.abs(qdot))
        if max_qdot > self.v_max:
            qdot = qdot * (self.v_max / max_qdot)

        # --- Joint limit damping ---
        for i in range(6):
            dist_low = q[i] - self.q_min[i]
            dist_high = self.q_max[i] - q[i]
            margin = self.q_limit_margin
            if dist_low < margin and qdot[i] < 0:
                scale = max(dist_low / margin, 0.0)
                qdot[i] *= scale
            if dist_high < margin and qdot[i] > 0:
                scale = max(dist_high / margin, 0.0)
                qdot[i] *= scale

        # --- Integrate position ---
        q_next = q + qdot * self.dt
        q_next = np.clip(q_next, self.q_min, self.q_max)

        # --- Publish command (always, even if no goal - for repulsive force only control) ---
        # In real robot mode, this will control the actual robot
        # In simulation mode, this will control the simulation robot
        self._publish_cmd(q_next)
        self._publish_markers(p_ee, self.p_goal, F_att, rep_arrows, sensor_vis)
        
        # Debug logging for command publishing
        if should_log:
            rep_force_mag = np.linalg.norm(tau_rep)
            att_force_mag = np.linalg.norm(F_att)
            if rep_force_mag > 1e-6 or att_force_mag > 1e-6:
                self.get_logger().info(
                    f"Publishing command: |tau_rep|={rep_force_mag:.3f}, |F_att|={att_force_mag:.3f}, "
                    f"|qdot|={np.linalg.norm(qdot):.3f}, q_next={[f'{x:.3f}' for x in q_next]}"
                )

    def _publish_cmd(self, q):
        msg = Float64MultiArray()
        msg.data = q.tolist()
        self.cmd_pub.publish(msg)

    def _publish_markers(self, p_ee, p_goal, F_att, rep_arrows, sensor_vis):
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        frame_id = "link0"
        marker_id = 0
        lifetime = Duration(sec=0, nanosec=200_000_000)

        # EE sphere (green)
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = "apf"
        m.id = marker_id; marker_id += 1
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p_ee[0]), float(p_ee[1]), float(p_ee[2])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.08
        m.color.g = 1.0; m.color.a = 0.9
        m.lifetime = lifetime
        ma.markers.append(m)

        # Goal sphere (yellow) — delete when no goal
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = "apf"
        m.id = marker_id; marker_id += 1
        if p_goal is not None:
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p_goal[0]), float(p_goal[1]), float(p_goal[2])
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.08
            m.color.r = 1.0; m.color.g = 1.0; m.color.a = 0.9
            m.lifetime = lifetime
        else:
            m.action = Marker.DELETE
        ma.markers.append(m)

        # F_att arrow (blue) from EE — delete when no force or show_attractive_forces is False
        # 목표 도달 시에도 마커를 유지하기 위해 threshold를 낮춤
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = "apf"
        m.id = marker_id
        if self.show_attractive_forces and np.linalg.norm(F_att) > 1e-8:  # threshold를 1e-6에서 1e-8로 낮춤 (목표 도달 시 작은 force도 표시)
            m = self._make_arrow(stamp, frame_id, marker_id, p_ee, F_att,
                                 r=0.0, g=0.3, b=1.0, scale=0.3)
        else:
            m.action = Marker.DELETE
        marker_id += 1
        ma.markers.append(m)

        # F_rep arrows (red) from sensor positions (only if show_repulsive_forces is True)
        if self.show_repulsive_forces:
            for p_sensor, F_rep_i in rep_arrows:
                m = self._make_arrow(stamp, frame_id, marker_id, p_sensor, F_rep_i,
                                     r=1.0, g=0.0, b=0.0, scale=0.3)
                marker_id += 1
                ma.markers.append(m)

        # Sensor position spheres (cyan) + FOV cones
        half_angle = self.tof_fov / 2.0
        # FOV cone 반경 계산 - d0 범위까지만 표시
        cone_range = min(self.tof_range, self.d0_mm / 1000.0)
        r_cone = cone_range * math.tan(half_angle)

        for _direction, p_s, R_sw in sensor_vis:
            # Sensor sphere
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = frame_id
            m.ns = "apf"
            m.id = marker_id; marker_id += 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(p_s[0])
            m.pose.position.y = float(p_s[1])
            m.pose.position.z = float(p_s[2])
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = self.tof_marker_size
            m.color.r = 0.0; m.color.g = 0.8; m.color.b = 1.0; m.color.a = 0.8
            m.lifetime = lifetime
            ma.markers.append(m)

            # FOV cone wireframe (LINE_LIST) - 표시 범위를 d0로 제한 (repulsive force 활성 범위)
            d_hat = R_sw[:, 0]   # sensor look direction (local +X)
            up = R_sw[:, 1]      # local +Y
            right = R_sw[:, 2]   # local +Z
            # FOV cone을 d0 범위까지만 표시 (repulsive force 활성 범위와 일치)
            cone_range = min(self.tof_range, self.d0_mm / 1000.0)
            p_far = p_s + cone_range * d_hat
            corners = [
                p_far + r_cone * up + r_cone * right,
                p_far + r_cone * up - r_cone * right,
                p_far - r_cone * up - r_cone * right,
                p_far - r_cone * up + r_cone * right,
            ]

            pts = []
            p0 = Point(x=float(p_s[0]), y=float(p_s[1]), z=float(p_s[2]))
            # 4 edge lines: sensor → each corner
            for c in corners:
                pts.append(p0)
                pts.append(Point(x=float(c[0]), y=float(c[1]), z=float(c[2])))
            # 4 far-end lines connecting corners
            for i in range(4):
                j = (i + 1) % 4
                pts.append(Point(x=float(corners[i][0]), y=float(corners[i][1]), z=float(corners[i][2])))
                pts.append(Point(x=float(corners[j][0]), y=float(corners[j][1]), z=float(corners[j][2])))

            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = frame_id
            m.ns = "apf"
            m.id = marker_id; marker_id += 1
            m.type = Marker.LINE_LIST
            m.action = Marker.ADD
            m.points = pts
            m.scale.x = 0.005  # line width
            m.color.r = 0.0; m.color.g = 0.8; m.color.b = 1.0; m.color.a = 0.4
            m.lifetime = lifetime
            m.pose.orientation.w = 1.0
            ma.markers.append(m)

        self.marker_pub.publish(ma)

    def _make_arrow(self, stamp, frame_id, marker_id, origin, force, r, g, b, scale):
        """Create an arrow marker from origin in the direction of force."""
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = "apf"
        m.id = marker_id
        m.type = Marker.ARROW
        m.action = Marker.ADD

        f_norm = np.linalg.norm(force)
        length = min(f_norm * scale, 0.5)  # Cap arrow length

        p_start = Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2]))
        direction = force / f_norm * length
        p_end = Point(
            x=float(origin[0] + direction[0]),
            y=float(origin[1] + direction[1]),
            z=float(origin[2] + direction[2]),
        )
        m.points = [p_start, p_end]
        m.scale.x = 0.02  # shaft diameter
        m.scale.y = 0.035  # head diameter
        m.scale.z = 0.0
        m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 0.9
        m.lifetime = Duration(sec=0, nanosec=200_000_000)
        return m


def main(args=None):
    rclpy.init(args=args)
    node = APFController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except:
            pass
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == "__main__":
    main()
