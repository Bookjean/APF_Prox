#!/usr/bin/python3
import sys
import os
import signal
import time
import yaml
import numpy as np
import threading
from datetime import datetime

# Add robotory_rb10_ros2/scripts to path for api.cobot import
script_dir = os.path.dirname(os.path.abspath(__file__))
robotory_scripts_dir = os.path.join(script_dir, '..', '..', '..', 'robotory_rb10_ros2', 'scripts')
robotory_scripts_dir = os.path.abspath(robotory_scripts_dir)
if robotory_scripts_dir not in sys.path:
    sys.path.insert(0, robotory_scripts_dir)

from api.cobot import *

# ROS2 imports
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_srvs.srv import SetBool
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool


class SensorDataCollector(Node):
    """ROS2 센서 데이터 수집 클래스"""
    
    def __init__(self):
        super().__init__('sensor_data_collector')
        
        # 센서 데이터 저장 (1~8까지)
        self.proximity_distances = [0.0] * 8
        self.raw_distances = [0.0] * 8
        self.tof_distances = [0.0] * 8
        
        # Subscribers 생성
        self.proximity_subs = []
        self.raw_subs = []
        self.tof_subs = []
        
        for i in range(1, 9):
            # Proximity distance subscribers
            self.proximity_subs.append(
                self.create_subscription(
                    Range,
                    f'/proximity_distance{i}',
                    lambda msg, idx=i-1: self.proximity_callback(msg, idx),
                    10
                )
            )
            
            # Raw distance subscribers
            self.raw_subs.append(
                self.create_subscription(
                    Range,
                    f'/raw_distance{i}',
                    lambda msg, idx=i-1: self.raw_callback(msg, idx),
                    10
                )
            )
            
            # ToF distance subscribers
            self.tof_subs.append(
                self.create_subscription(
                    Range,
                    f'/tof_distance{i}',
                    lambda msg, idx=i-1: self.tof_callback(msg, idx),
                    10
                )
            )
        
        self.get_logger().info('Sensor data collector initialized')
    
    def proximity_callback(self, msg, index):
        """Proximity distance callback"""
        self.proximity_distances[index] = msg.range
    
    def raw_callback(self, msg, index):
        """Raw distance callback"""
        self.raw_distances[index] = msg.range
    
    def tof_callback(self, msg, index):
        """ToF distance callback"""
        self.tof_distances[index] = msg.range
    
    def get_all_sensor_data(self):
        """모든 센서 데이터를 딕셔너리로 반환"""
        return {
            'proximity_distances': self.proximity_distances.copy(),
            'raw_distances': self.raw_distances.copy(),
            'tof_distances': self.tof_distances.copy()
        }


class RB10Controller():
    def __init__(self, ip: str = '192.168.111.50', sensor_collector=None, apf_node=None):
        """RB10 로봇 컨트롤러 초기화
        
        Args:
            ip: 로봇 IP 주소
            sensor_collector: SensorDataCollector 인스턴스
            apf_node: APF 제어를 위한 ROS2 노드 (SensorDataCollector와 동일한 노드 사용 가능)
        """
        self.ip = ip
        self.positions = {}
        self.trajectories = {}
        self.sensor_collector = sensor_collector
        self.apf_node = apf_node
        
        # APF 상태
        self.apf_enabled = False

        # APF 통신 인터페이스
        self.apf_enable_client = None
        self.apf_goal_pub = None
        self.apf_show_repulsive_pub = None
        self.apf_show_attractive_pub = None

        # APF 서비스/토픽 초기화
        if self.apf_node is not None:
            self.apf_enable_client = self.apf_node.create_client(
                SetBool, '/apf_controller/enable'
            )
            # APF goal publisher (RViz에 목표점 표시용)
            self.apf_goal_pub = self.apf_node.create_publisher(
                PointStamped, '/apf_goal', 10
            )
            # Repulsive force visualization control publisher
            self.apf_show_repulsive_pub = self.apf_node.create_publisher(
                Bool, '/apf_show_repulsive_forces', 10
            )
            # Attractive force visualization control publisher
            self.apf_show_attractive_pub = self.apf_node.create_publisher(
                Bool, '/apf_show_attractive_forces', 10
            )
        
        # 데이터 레코딩 관련
        self.is_recording = False
        self.recording_file = None
        self.recording_thread = None
        self.recording_rate = 100  # Hz
        
        # Joint velocity 계산을 위한 변수
        self.prev_joint_positions = None
        self.prev_timestamp = None
        
        self.initCB()
        # NOTE:
        # 기존에는 시작 시마다 SIMULATION 모드로 강제 전환했는데,
        # 실제 운용 중(특히 real launch와 병행 시) 의도치 않게 모드가 바뀌어
        # MoveL/APF 동작이 멈춘 것처럼 보일 수 있어 자동 전환을 제거함.
        print("  → Program mode is NOT changed automatically on startup")
        print("  → Use option 2 to set REAL/SIMULATION explicitly")
        
    def initCB(self):
        """코봇 연결 초기화"""
        # 이미 연결되어 있는지 확인 (rb10_command_bridge가 이미 연결했을 수 있음)
        try:
            if IsDataSockConnect() and IsCommandSockConnect():
                print(f"Robot already connected (likely by rb10_command_bridge)")
                print(f"  → Will reuse existing connection to {self.ip}")
                return
        except:
            pass  # IsDataSockConnect might not be available
        
        # 연결되어 있지 않으면 새로 연결
        ToCB(self.ip)
        print(f"Connected to robot at {self.ip}")

    def _publish_apf_goal(self, target_pos):
        """Publish target position to APF goal topic.

        target_pos: [x, y, z, ...] in mm
        """
        if self.apf_goal_pub is None:
            print("ERROR: APF goal publisher not initialized")
            return False

        goal_msg = PointStamped()
        goal_msg.header.stamp = self.apf_node.get_clock().now().to_msg()
        goal_msg.header.frame_id = "link0"
        # APF uses meters, YAML is mm
        goal_msg.point.x = target_pos[0] / 1000.0
        goal_msg.point.y = target_pos[1] / 1000.0
        goal_msg.point.z = target_pos[2] / 1000.0
        self.apf_goal_pub.publish(goal_msg)
        print(f"  → Published goal point to RViz: [{goal_msg.point.x:.3f}, {goal_msg.point.y:.3f}, {goal_msg.point.z:.3f}] m")
        return True

    def _set_current_tcp_as_apf_goal(self):
        """Set current TCP as APF attractive goal (hold mode)."""
        try:
            current_tcp = GetCurrentSplitedTCP()
            if current_tcp is None or len(current_tcp) < 3:
                print("  → WARNING: Could not read current TCP; APF hold goal is not set")
                return False
            if self._publish_apf_goal(current_tcp):
                print("  → APF hold goal set to CURRENT TCP (trajectory OFF behavior)")
                return True
            return False
        except Exception as e:
            print(f"  → WARNING: Failed to set current TCP as APF goal: {e}")
            return False

    def _log_pose_error(self, target_pos, prefix="  → "):
        """Print current/target position error (mm) for debugging."""
        try:
            current_pos = GetCurrentSplitedTCP()
            if current_pos is None or len(current_pos) < 3:
                print(f"{prefix}Current TCP unavailable")
                return
            current_xyz = np.asarray(current_pos[:3], dtype=float)
            target_xyz = np.asarray(target_pos[:3], dtype=float)
            pos_diff = np.abs(current_xyz - target_xyz)
            print(f"{prefix}Current XYZ (mm): [{current_xyz[0]:.3f}, {current_xyz[1]:.3f}, {current_xyz[2]:.3f}]")
            print(f"{prefix}Target  XYZ (mm): [{target_xyz[0]:.3f}, {target_xyz[1]:.3f}, {target_xyz[2]:.3f}]")
            print(f"{prefix}Abs diff XYZ (mm): [{pos_diff[0]:.3f}, {pos_diff[1]:.3f}, {pos_diff[2]:.3f}]")
            print(f"{prefix}Max pos diff (mm): {np.max(pos_diff):.3f}")
        except Exception as e:
            print(f"{prefix}Failed to compute pose error: {e}")

    def _wait_for_apf_goal(self, target_pos, threshold=15.0, timeout=60.0):
        """Wait for APF controlled motion to reach target in position space."""
        max_wait_time = timeout
        check_interval = 0.1
        wait_time = 0.0
        last_log_time = 0.0
        last_max_pos_diff = None
        stagnation_time = 0.0
        stagnation_epsilon_mm = 0.5
        last_stagnation_warn_time = -999.0

        print(f"  → Waiting for APF completion (max {max_wait_time:.1f}s, threshold {threshold:.1f}mm)...")

        while True:
            if wait_time > max_wait_time:
                print(f"  → WARNING: APF timeout after {max_wait_time:.1f}s")
                self._log_pose_error(target_pos)
                return False

            if not self.apf_enabled:
                print("  → APF was turned OFF while waiting; aborting APF wait")
                self._log_pose_error(target_pos)
                return False

            if IsPause():
                self._wait_for_resume()

            # Keep goal fresh in case of subscriber reconnect/sequence hiccup.
            self._publish_apf_goal(target_pos)

            arrived = self.arrived_to_target(target_pos, threshold=threshold)
            if arrived:
                print(f"  → APF completed (waited {wait_time:.1f}s)")
                return True

            # Periodic status log
            if (wait_time - last_log_time) >= 2.0:
                try:
                    current_pos = GetCurrentSplitedTCP()
                    if current_pos is not None:
                        pos_diff = np.abs(np.asarray(current_pos[:3]) - np.asarray(target_pos[:3]))
                        max_pos_diff = np.max(pos_diff)
                        print(f"  → APF moving... max pos diff: {max_pos_diff:.2f}mm, elapsed: {wait_time:.1f}s")
                        if last_max_pos_diff is not None and abs(last_max_pos_diff - max_pos_diff) < stagnation_epsilon_mm:
                            stagnation_time += (wait_time - last_log_time)
                        else:
                            stagnation_time = 0.0
                        last_max_pos_diff = max_pos_diff
                        if stagnation_time >= 6.0 and (wait_time - last_stagnation_warn_time) >= 6.0:
                            print("  → WARNING: APF seems stuck (position error is barely changing)")
                            self._log_pose_error(target_pos)
                            last_stagnation_warn_time = wait_time
                    else:
                        print(f"  → APF moving... (current pose unavailable), elapsed: {wait_time:.1f}s")
                except Exception as e:
                    print(f"  → APF moving... (error: {e}), elapsed: {wait_time:.1f}s")
                last_log_time = wait_time

            time.sleep(check_interval)
            wait_time += check_interval
    
    def apf_on(self):
        """APF 컨트롤러 활성화"""
        if self.apf_enable_client is None:
            print("ERROR: APF service client not initialized!")
            return False
        
        if not self.apf_enable_client.wait_for_service(timeout_sec=2.0):
            print("ERROR: APF enable service not available")
            print("  Make sure the proximity controller is running")
            return False
        
        req = SetBool.Request()
        req.data = True
        
        try:
            future = self.apf_enable_client.call_async(req)
            rclpy.spin_until_future_complete(self.apf_node, future, timeout_sec=2.0)
            
            if future.done():
                result = future.result()
                if result.success:
                    self.apf_enabled = True
                    print(f"[APF] ON - {result.message}")
                    # Trajectory OFF behavior: use current pose as attractive goal.
                    self._set_current_tcp_as_apf_goal()
                    # APF ON 시 인력 숨김, 척력 표시
                    if self.apf_show_attractive_pub is not None:
                        attractive_msg = Bool()
                        attractive_msg.data = False
                        self.apf_show_attractive_pub.publish(attractive_msg)
                        print(f"  → Attractive force visualization disabled")
                    
                    if self.apf_show_repulsive_pub is not None:
                        repulsive_msg = Bool()
                        repulsive_msg.data = True
                        self.apf_show_repulsive_pub.publish(repulsive_msg)
                        # 메시지가 전달되도록 약간의 지연
                        time.sleep(0.1)
                        print(f"  → Repulsive force visualization enabled (showing only repulsive force)")
                    return True
                else:
                    print(f"[APF] Failed to enable: {result.message}")
                    return False
            else:
                print("[APF] Service call timeout")
                return False
        except Exception as e:
            print(f"[APF] Error enabling APF: {e}")
            return False
    
    def apf_off(self):
        """APF 컨트롤러 비활성화"""
        if self.apf_enable_client is None:
            print("ERROR: APF service client not initialized!")
            return False
        
        if not self.apf_enable_client.wait_for_service(timeout_sec=2.0):
            print("ERROR: APF enable service not available")
            print("  Make sure the proximity controller is running")
            return False
        
        req = SetBool.Request()
        req.data = False
        
        try:
            future = self.apf_enable_client.call_async(req)
            rclpy.spin_until_future_complete(self.apf_node, future, timeout_sec=2.0)
            
            if future.done():
                result = future.result()
                if result.success:
                    self.apf_enabled = False
                    print(f"[APF] OFF - {result.message}")
                    # APF OFF 시 인력 표시, 척력 숨김
                    if self.apf_show_attractive_pub is not None:
                        attractive_msg = Bool()
                        attractive_msg.data = True
                        self.apf_show_attractive_pub.publish(attractive_msg)
                        print(f"  → Attractive force visualization enabled")
                    
                    if self.apf_show_repulsive_pub is not None:
                        repulsive_msg = Bool()
                        repulsive_msg.data = False
                        self.apf_show_repulsive_pub.publish(repulsive_msg)
                        print(f"  → Repulsive force visualization disabled (showing only attractive force)")
                    return True
                else:
                    print(f"[APF] Failed to disable: {result.message}")
                    return False
            else:
                print("[APF] Service call timeout")
                return False
        except Exception as e:
            print(f"[APF] Error disabling APF: {e}")
            return False
    
    def get_apf_status(self):
        """APF 상태 반환"""
        return self.apf_enabled
        
    def load_positions_from_yaml(self, yaml_file):
        """YAML 파일에서 joint position들을 로드
        
        Args:
            yaml_file: YAML 파일 경로
            
        Returns:
            bool: 로드 성공 여부
        """
        if not os.path.exists(yaml_file):
            print(f"ERROR: YAML file not found: {yaml_file}")
            return False
            
        try:
            with open(yaml_file, 'r') as f:
                data = yaml.safe_load(f)
                
            if 'positions' not in data:
                print("ERROR: 'positions' key not found in YAML file")
                return False
                
            self.positions = data['positions']
            print(f"Loaded {len(self.positions)} positions from {yaml_file}")
            
            # 각 position 출력
            for name, tcp_pos in self.positions.items():
                print(f"  - {name}: {tcp_pos}")
            
            # Trajectories 로드 (있는 경우)
            if 'trajectories' in data:
                self.trajectories = data['trajectories']
                print(f"\nLoaded {len(self.trajectories)} trajectories:")
                for name, waypoints in self.trajectories.items():
                    print(f"  - {name}: {waypoints}")
            else:
                self.trajectories = {}
                print("\nNo trajectories defined in YAML")
                
            return True
            
        except Exception as e:
            print(f"ERROR loading YAML file: {e}")
            return False
    
    def move_to_position(self, position_name, vel=100.0, acc=50.0):
        """정의된 position으로 이동
        
        Args:
            position_name: YAML에 정의된 position 이름
            vel: 속도 (%)
            acc: 가속도 (%)
            
        Returns:
            bool: 이동 명령 성공 여부
        """
        if position_name not in self.positions:
            print(f"ERROR: Position '{position_name}' not found")
            print(f"Available positions: {list(self.positions.keys())}")
            return False
            
        tcp_pos = self.positions[position_name]
        
        if len(tcp_pos) != 6:
            print(f"ERROR: Position '{position_name}' must have 6 TCP values")
            return False
            
        print(f"Moving to '{position_name}': {tcp_pos}")

        # If APF is enabled, drive this waypoint through APF goal control.
        if self.apf_enabled:
            print("  → APF mode: goal-published control (MoveL is skipped)")
            if not self._publish_apf_goal(tcp_pos):
                return False
            return self._wait_for_apf_goal(tcp_pos)

        # Pause 상태 확인 및 대기
        self._wait_for_resume()
        
        try:
            result = MoveL(tcp_pos[0], tcp_pos[1], tcp_pos[2], tcp_pos[3], tcp_pos[4], tcp_pos[5], vel, acc)
            if not result:
                # MoveL이 실패했을 수 있음 (pause 상태일 수 있음)
                # Pause 상태면 resume될 때까지 대기 후 재시도
                if IsPause():
                    print(f"  → Robot paused, waiting for resume...")
                    self._wait_for_resume()
                    # 재시도
                    result = MoveL(tcp_pos[0], tcp_pos[1], tcp_pos[2], tcp_pos[3], tcp_pos[4], tcp_pos[5], vel, acc)
                    if not result:
                        print(f"ERROR: Failed to move to '{position_name}' after resume")
                        return False
                else:
                    print(f"ERROR: Failed to move to '{position_name}'")
                    return False
            
            # MoveL이 성공했으면, 로봇이 이동을 시작할 때까지 약간의 시간 대기
            time.sleep(0.2)
            
            # 로봇이 목표에 도달할 때까지 대기 (최대 30초로 단축)
            # MoveL은 비동기이므로, IsIdle()과 arrived_to_target으로 완료 확인
            max_move_time = 30.0  # 타임아웃을 30초로 단축
            check_interval = 0.2
            waited_time = 0.0
            last_log_time = 0.0
            log_interval = 2.0  # 2초마다 상태 로그 출력
            idle_count = 0  # IsIdle()이 연속으로 True인 횟수
            idle_threshold = 2  # 2번 연속 idle이면 완료로 간주 (완화)
            arrived_count = 0  # arrived_to_target이 연속으로 True인 횟수
            arrived_threshold = 2  # 2번 연속 arrived면 완료로 간주
            
            print(f"  → Waiting for MoveL to complete (max {max_move_time}s)...")
            
            while True:
                if IsPause():
                    self._wait_for_resume()
                
                # IsIdle()로 로봇이 idle 상태인지 확인
                try:
                    is_idle = IsIdle()
                    if is_idle:
                        idle_count += 1
                    else:
                        idle_count = 0
                except:
                    is_idle = False
                    idle_count = 0
                
                # arrived_to_target으로 위치 확인 (threshold를 15mm로 증가)
                try:
                    arrived = self.arrived_to_target(tcp_pos, threshold=15.0)
                    if arrived:
                        arrived_count += 1
                    else:
                        arrived_count = 0
                except:
                    arrived = False
                    arrived_count = 0
                
                # 완료 조건 1: IsIdle()이 연속으로 True이고, 위치도 거의 도달했으면 완료
                if idle_count >= idle_threshold and arrived_count >= arrived_threshold:
                    print(f"  → MoveL completed (waited {waited_time:.1f}s, idle for {idle_count * check_interval:.1f}s, arrived for {arrived_count * check_interval:.1f}s)")
                    break
                
                # 완료 조건 2: IsIdle()만 확인 (위치는 거의 도달했지만 정확하지 않을 수 있음)
                if idle_count >= idle_threshold * 2:  # 4번 연속 idle이면 완료로 간주
                    print(f"  → MoveL completed (waited {waited_time:.1f}s, idle for {idle_count * check_interval:.1f}s)")
                    print(f"  → Note: Position may not be exactly at target, but robot is idle")
                    break
                
                # 완료 조건 3: 위치가 충분히 가까우면 완료 (IsIdle()이 안정적이지 않을 수 있음)
                if arrived_count >= arrived_threshold * 2:  # 4번 연속 arrived면 완료로 간주
                    print(f"  → MoveL completed (waited {waited_time:.1f}s, arrived for {arrived_count * check_interval:.1f}s)")
                    print(f"  → Note: Robot may still be moving slightly, but position is close enough")
                    break
                
                waited_time += check_interval
                
                # 주기적으로 상태 로그 출력
                if waited_time - last_log_time >= log_interval:
                    try:
                        current_pos = GetCurrentSplitedTCP()
                        if current_pos is not None and len(current_pos) == 6:
                            pos_diff = np.abs(np.asarray(current_pos[:3]) - np.asarray(tcp_pos[:3]))
                            max_pos_diff = np.max(pos_diff)
                            print(f"  → Still moving... (max pos diff: {max_pos_diff:.2f}mm, idle_count: {idle_count}/{idle_threshold}, waited: {waited_time:.1f}s)")
                        else:
                            print(f"  → Waiting... (cannot get current position, idle_count: {idle_count}/{idle_threshold}, waited: {waited_time:.1f}s)")
                    except Exception as e:
                        print(f"  → Waiting... (error: {e}, idle_count: {idle_count}/{idle_threshold}, waited: {waited_time:.1f}s)")
                    last_log_time = waited_time
                
                if waited_time >= max_move_time:
                    print(f"  → WARNING: MoveL timeout after {max_move_time}s")
                    # 현재 위치와 목표 위치 출력
                    try:
                        current_pos = GetCurrentSplitedTCP()
                        if current_pos is not None:
                            pos_diff = np.abs(np.asarray(current_pos[:3]) - np.asarray(tcp_pos[:3]))
                            max_pos_diff = np.max(pos_diff)
                            print(f"  → Current position: {current_pos[:3]}")
                            print(f"  → Target position: {tcp_pos[:3]}")
                            print(f"  → Position difference: {pos_diff}")
                            print(f"  → Max difference: {max_pos_diff:.2f}mm")
                            if max_pos_diff < 50.0:  # 50mm 이내면 거의 도달한 것으로 간주
                                print(f"  → Position is close enough (within 50mm), considering as completed")
                            else:
                                print(f"  → Position is still far, but continuing anyway due to timeout")
                    except Exception as e:
                        print(f"  → Could not get current position: {e}")
                    print(f"  → Continuing to next waypoint due to timeout...")
                    break
                
                time.sleep(check_interval)
            
        except Exception as e:
            print(f"ERROR: Failed to move to '{position_name}': {e}")
            return False
            
        return True
    
    def _wait_for_resume(self):
        """Pause 상태면 resume될 때까지 대기"""
        max_wait_time = 300  # 최대 5분 대기
        check_interval = 0.1  # 100ms마다 확인
        waited_time = 0.0
        
        while IsPause() and waited_time < max_wait_time:
            if waited_time == 0:
                print("  → Robot is paused, waiting for resume...")
            time.sleep(check_interval)
            waited_time += check_interval
        
        if waited_time > 0:
            if waited_time >= max_wait_time:
                print(f"  → WARNING: Waited {max_wait_time}s for resume, continuing anyway...")
            else:
                print(f"  → Robot resumed after {waited_time:.1f}s, continuing...")
    
    def execute_trajectory(self, trajectory_name, vel=100.0, acc=50.0, wait_time=1.0):
        """YAML에 정의된 trajectory 실행
        
        Args:
            trajectory_name: YAML에 정의된 trajectory 이름
            vel: 속도 (%)
            acc: 가속도 (%)
            wait_time: 각 position 도달 후 대기 시간 (초)
        """
        if not self.trajectories:
            print("ERROR: No trajectories defined in YAML file")
            return False
            
        if trajectory_name not in self.trajectories:
            print(f"ERROR: Trajectory '{trajectory_name}' not found")
            print(f"Available trajectories: {list(self.trajectories.keys())}")
            return False
            
        trajectory = self.trajectories[trajectory_name]
        
        print(f"Executing trajectory '{trajectory_name}' with {len(trajectory)} waypoints")
        if self.apf_enabled:
            print("  → Trajectory motion source: APF goal publishing")
            print("  → APF is ON: attractive/repulsive force will affect motion")
        else:
            print("  → Trajectory motion source: MoveL (robot command API)")
            print("  → APF is OFF: repulsive force will NOT affect robot motion (markers only)")
        
        # Trajectory 실행 중: 인력과 척력 표시 제어
        # APF가 꺼져 있으면: 인력만 표시 (repulsive force 숨김)
        # APF가 켜져 있으면: 인력과 척력 둘 다 표시
        if self.apf_show_repulsive_pub is not None:
            repulsive_msg = Bool()
            # APF가 켜져 있으면 repulsive force 표시, 꺼져 있으면 숨김
            repulsive_msg.data = self.apf_enabled
            self.apf_show_repulsive_pub.publish(repulsive_msg)
        
        # Trajectory 실행 중에는 인력도 표시
        if self.apf_show_attractive_pub is not None:
            attractive_msg = Bool()
            attractive_msg.data = True  # Trajectory 실행 중에는 항상 인력 표시
            self.apf_show_attractive_pub.publish(attractive_msg)
        
        if self.apf_enabled:
            print(f"  → APF is ON - showing both attractive and repulsive forces during trajectory")
        else:
            print(f"  → APF is OFF - showing only attractive force (repulsive force hidden)")
        
        trajectory_success = True
        for i, position_name in enumerate(trajectory):
            print(f"[{i+1}/{len(trajectory)}] Moving to '{position_name}'...")
            
            # 목표 position 가져오기
            if position_name not in self.positions:
                print(f"ERROR: Position '{position_name}' not found in positions")
                return False
            
            target_pos = self.positions[position_name]
            
            # RViz에 목표점 표시 (TCP position을 link0 frame에서 발행)
            # target_pos는 [x, y, z, rx, ry, rz] 형식 (mm 단위)
            # RViz는 m 단위를 사용하므로 변환 필요
            if self.apf_goal_pub is not None:
                goal_msg = PointStamped()
                goal_msg.header.stamp = self.apf_node.get_clock().now().to_msg()
                goal_msg.header.frame_id = "link0"
                goal_msg.point.x = target_pos[0] / 1000.0  # mm to m
                goal_msg.point.y = target_pos[1] / 1000.0  # mm to m
                goal_msg.point.z = target_pos[2] / 1000.0  # mm to m
                self.apf_goal_pub.publish(goal_msg)
                print(f"  → Published goal point to RViz: [{goal_msg.point.x:.3f}, {goal_msg.point.y:.3f}, {goal_msg.point.z:.3f}] m")
                
                # APF 상태 확인 및 안내
                if not self.apf_enabled:
                    print(f"  → Note: APF is currently disabled.")
                    print(f"  → If 'auto_enable_on_goal' is True, APF will be auto-enabled by this goal.")
                    print(f"  → Otherwise, enable APF manually using option 6 (APF ON)")
                else:
                    print(f"  → APF is enabled - will use this goal to generate attractive force")
            
            # MoveL 명령 실행 (move_to_position 내부에서 이미 도착 확인을 수행함)
            print(f"  → Starting move_to_position for '{position_name}'...")
            move_result = self.move_to_position(position_name, vel, acc)
            
            if not move_result:
                # MoveL 결과가 실패여도 실제 위치 도달 여부를 한번 더 확인
                # (통신/상태 타이밍 이슈로 MoveL 결과가 False일 수 있음)
                arrived = self.arrived_to_target(target_pos, threshold=20.0)
                if arrived:
                    print(f"  → Move command reported failure, but waypoint '{position_name}' is reached")
                else:
                    print(f"ERROR: Failed to move to '{position_name}'")
                    print(f"  → APF enabled: {self.apf_enabled}")
                    self._log_pose_error(target_pos)
                    print(f"  → Trajectory aborted at waypoint [{i+1}/{len(trajectory)}]")
                    trajectory_success = False
                    break
            
            # MoveL이 완료되었으므로, 약간의 시간을 주어 로봇이 안정화되도록 함
            print(f"  → Waypoint '{position_name}' COMPLETED [{i+1}/{len(trajectory)}]")
            print(f"  → Waiting {wait_time}s before next waypoint...")
            time.sleep(wait_time)
            
            # 다음 waypoint로 진행 확인
            if i < len(trajectory) - 1:
                print(f"  → Proceeding to next waypoint [{i+2}/{len(trajectory)}]...")
            else:
                print(f"  → This was the last waypoint in trajectory")
        
        # Trajectory 완료 후 force 표시를 APF 상태에 맞게 복원
        # APF ON: 척력만 표시 (인력 숨김)
        # APF OFF: 인력만 표시 (척력 숨김)
        if self.apf_show_repulsive_pub is not None:
            repulsive_msg = Bool()
            repulsive_msg.data = self.apf_enabled  # APF 상태에 따라
            self.apf_show_repulsive_pub.publish(repulsive_msg)
        
        if self.apf_show_attractive_pub is not None:
            attractive_msg = Bool()
            attractive_msg.data = not self.apf_enabled  # APF OFF일 때만 인력 표시
            self.apf_show_attractive_pub.publish(attractive_msg)
        
        if self.apf_enabled:
            if trajectory_success:
                print(f"  → Trajectory completed - APF ON: showing only repulsive force")
            else:
                print(f"  → Trajectory aborted - APF ON: showing only repulsive force")
            # Trajectory OFF behavior after execution: keep current pose as APF attractive goal.
            self._set_current_tcp_as_apf_goal()
        else:
            if trajectory_success:
                print(f"  → Trajectory completed - APF OFF: showing only attractive force")
            else:
                print(f"  → Trajectory aborted - APF OFF: showing only attractive force")

        if trajectory_success:
            print(f"Trajectory '{trajectory_name}' COMPLETED ({len(trajectory)}/{len(trajectory)} waypoints)")
            return True
        return False
    
    def arrived_to_target(self, target_pos=None, threshold=10.0):
        """목표 position에 도달했는지 확인
        
        Args:
            target_pos: 목표 position 값 (None이면 False 반환 - 실제 도착 확인 필요)
            threshold: 허용 오차 (mm) - 기본값 10mm로 증가 (더 관대하게)
            
        Returns:
            bool: 도달 여부
        """
        if target_pos is None:
            return False  # target_pos가 없으면 도착하지 않은 것으로 판단
        
        try:
            current_pos = GetCurrentSplitedTCP()
            if current_pos is None:
                # GetCurrentSplitedTCP가 None을 반환하면 도착하지 않은 것으로 판단
                return False
            
            if len(current_pos) != 6:
                # TCP position이 6개 값이 아니면 도착하지 않은 것으로 판단
                return False
            
            # numpy 배열로 변환
            current_arr = np.asarray(current_pos, dtype=float)
            target_arr = np.asarray(target_pos, dtype=float)
            
            # 위치 차이 계산 (x, y, z만 확인 - 회전은 제외)
            pos_diff = np.abs(current_arr[:3] - target_arr[:3])
            
            # 위치만 확인 (회전은 무시 - MoveL이 위치만 정확하면 됨)
            # 위치가 threshold 이내이면 도달한 것으로 간주
            max_pos_diff = np.max(pos_diff)
            if max_pos_diff < threshold:
                return True
            else:
                return False
                
        except Exception as e:
            # 에러 발생 시 도착하지 않은 것으로 판단
            # 디버깅을 위해 에러 로그는 출력하지 않음 (너무 많이 출력될 수 있음)
            return False
    
    def save_current_position(self, position_name, yaml_file):
        """현재 위치를 YAML 파일에 저장
        
        Args:
            position_name: 저장할 position 이름
            yaml_file: YAML 파일 경로
        """
        # current_joints = GetCurrentSplitedJoint()
        current_pos = GetCurrentSplitedTCP()
        
        # Create directory if it doesn't exist
        yaml_dir = os.path.dirname(yaml_file)
        if yaml_dir:
            os.makedirs(yaml_dir, exist_ok=True)
        
        # 기존 데이터 로드
        if os.path.exists(yaml_file):
            with open(yaml_file, 'r') as f:
                data = yaml.safe_load(f)
        else:
            data = {'positions': {}}
            
        if 'positions' not in data:
            data['positions'] = {}
            
        # 새 position 추가
        data['positions'][position_name] = [float(j) for j in current_pos]
        
        # 파일에 저장
        with open(yaml_file, 'w') as f:
            yaml.dump(data, f, default_flow_style=False, sort_keys=False)
            
        print(f"Saved position '{position_name}': {current_pos}")
        print(f"  → File: {yaml_file}")
    
    def save_trajectory(self, trajectory_name, position_names, yaml_file):
        """Trajectory를 YAML 파일에 저장
        
        Args:
            trajectory_name: 저장할 trajectory 이름
            position_names: trajectory를 구성할 position 이름들의 리스트
            yaml_file: YAML 파일 경로
        """
        # Create directory if it doesn't exist
        yaml_dir = os.path.dirname(yaml_file)
        if yaml_dir:
            os.makedirs(yaml_dir, exist_ok=True)
        
        # 기존 데이터 로드
        if os.path.exists(yaml_file):
            with open(yaml_file, 'r') as f:
                data = yaml.safe_load(f)
        else:
            data = {'positions': {}, 'trajectories': {}}
        
        if 'trajectories' not in data:
            data['trajectories'] = {}
        
        # Position 이름 검증
        if 'positions' not in data:
            print("ERROR: No positions found in YAML file")
            return False
        
        for pos_name in position_names:
            if pos_name not in data['positions']:
                print(f"ERROR: Position '{pos_name}' not found in YAML file")
                print(f"Available positions: {list(data['positions'].keys())}")
                return False
        
        # 새 trajectory 추가
        data['trajectories'][trajectory_name] = position_names
        
        # 파일에 저장
        with open(yaml_file, 'w') as f:
            yaml.dump(data, f, default_flow_style=False, sort_keys=False)
        
        print(f"Saved trajectory '{trajectory_name}': {position_names}")
        print(f"  → File: {yaml_file}")
        return True
    
    def start_recording(self, filename=None):
        """데이터 레코딩 시작
        
        Args:
            filename: 저장할 파일 이름 (None이면 자동 생성)
        """
        if self.is_recording:
            print("ERROR: Already recording!")
            return False
        
        if self.sensor_collector is None:
            print("ERROR: Sensor collector not initialized!")
            return False
        
        # 파일 이름 생성
        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            script_dir = os.path.dirname(os.path.abspath(__file__))
            filename = os.path.join(script_dir, f"robot_data_{timestamp}.txt")
        
        self.recording_file = filename
        
        # 파일 헤더 작성
        with open(self.recording_file, 'w') as f:
            f.write("# RB10 Robot Data Recording\n")
            f.write(f"# Recording started at: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"# Recording rate: {self.recording_rate} Hz\n")
            f.write(f"# APF enabled: {self.apf_enabled}\n")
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
        
        # 레코딩 시작 시 이전 값 초기화
        self.prev_joint_positions = None
        self.prev_timestamp = None
        
        # 레코딩 스레드 시작
        self.is_recording = True
        self.recording_thread = threading.Thread(target=self._recording_loop)
        self.recording_thread.daemon = True
        self.recording_thread.start()
        
        print(f"Recording started: {self.recording_file}")
        print(f"Recording rate: {self.recording_rate} Hz")
        print(f"APF status: {'ON' if self.apf_enabled else 'OFF'}")
        return True
    
    def stop_recording(self):
        """데이터 레코딩 중지"""
        if not self.is_recording:
            print("ERROR: Not recording!")
            return False
        
        self.is_recording = False
        
        # 스레드 종료 대기
        if self.recording_thread is not None:
            self.recording_thread.join(timeout=2.0)
        
        # 파일 마무리
        with open(self.recording_file, 'a') as f:
            f.write(f"#\n# Recording stopped at: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
        
        print(f"Recording stopped: {self.recording_file}")
        return True
    
    def _recording_loop(self):
        """데이터 레코딩 루프 (별도 스레드에서 실행)"""
        rate_sleep = 1.0 / self.recording_rate
        
        try:
            with open(self.recording_file, 'a') as f:
                while self.is_recording:
                    start_time = time.time()
                    current_timestamp = time.time()
                    
                    # 현재 시간
                    timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
                    
                    # 로봇 joint 값
                    try:
                        joints = GetCurrentSplitedJoint()
                        joints = [float(j) for j in joints]  # Ensure float type
                    except:
                        joints = [0.0] * 6
                    
                    # Joint velocity 계산
                    joint_velocities = [0.0] * 6
                    if self.prev_joint_positions is not None and self.prev_timestamp is not None:
                        dt = current_timestamp - self.prev_timestamp
                        if dt > 0.001 and dt < 1.0:  # Sanity check: dt between 1ms and 1s
                            # Calculate velocity: (current - previous) / dt (degrees/s)
                            for i in range(6):
                                joint_velocities[i] = (joints[i] - self.prev_joint_positions[i]) / dt
                    
                    # Update previous values for next iteration
                    self.prev_joint_positions = joints.copy() if isinstance(joints, list) else list(joints)
                    self.prev_timestamp = current_timestamp
                    
                    # 센서 데이터
                    sensor_data = self.sensor_collector.get_all_sensor_data()
                    
                    # 데이터 라인 작성
                    line = f"{timestamp}"
                    
                    # Joint positions (degrees)
                    for j in joints:
                        line += f", {j:.4f}"
                    
                    # Joint velocities (degrees/s)
                    for jv in joint_velocities:
                        line += f", {jv:.4f}"
                    
                    # Proximity distances (mm)
                    for d in sensor_data['proximity_distances']:
                        line += f", {d:.4f}"
                    
                    # Raw distances (mm)
                    for d in sensor_data['raw_distances']:
                        line += f", {d:.4f}"
                    
                    # ToF distances (mm)
                    for d in sensor_data['tof_distances']:
                        line += f", {d:.4f}"
                    
                    line += "\n"
                    f.write(line)
                    f.flush()  # 즉시 파일에 쓰기
                    
                    # Rate 유지
                    elapsed = time.time() - start_time
                    sleep_time = max(0, rate_sleep - elapsed)
                    time.sleep(sleep_time)
                    
        except Exception as e:
            print(f"ERROR in recording loop: {e}")
            import traceback
            traceback.print_exc()
            self.is_recording = False
    
    def move_to_position_with_recording(self, position_name, vel=100.0, acc=50.0, filename=None):
        """Position으로 이동하면서 데이터 레코딩
        
        Args:
            position_name: YAML에 정의된 position 이름
            vel: 속도 (%)
            acc: 가속도 (%)
            filename: 저장할 파일 이름 (None이면 자동 생성)
        """
        # 레코딩 시작
        if not self.start_recording(filename):
            return False
        
        # 이동
        success = self.move_to_position(position_name, vel, acc)
        
        # 이동 완료 대기
        time.sleep(1.0)
        
        # 레코딩 중지
        self.stop_recording()
        
        return success
    
    def execute_trajectory_with_recording(self, trajectory_name, vel=100.0, acc=50.0, wait_time=1.0, filename=None):
        """Trajectory 실행하면서 데이터 레코딩
        
        Args:
            trajectory_name: YAML에 정의된 trajectory 이름
            vel: 속도 (%)
            acc: 가속도 (%)
            wait_time: 각 position 도달 후 대기 시간 (초)
            filename: 저장할 파일 이름 (None이면 자동 생성)
        """
        # 레코딩 시작
        if not self.start_recording(filename):
            return False
        
        # Trajectory 실행
        success = self.execute_trajectory(trajectory_name, vel, acc, wait_time)
        
        # 레코딩 중지
        self.stop_recording()
        
        return success
        

def main():
    """메인 함수"""
    
    # ROS2 초기화
    rclpy.init()
    
    # 센서 데이터 수집기 생성
    sensor_collector = SensorDataCollector()
    
    # ROS2 spin을 별도 스레드에서 실행
    spin_thread = threading.Thread(target=lambda: rclpy.spin(sensor_collector), daemon=True)
    spin_thread.start()
    
    print("Waiting for sensor data...")
    time.sleep(2)  # 센서 데이터가 들어올 때까지 대기
    
    # 기본 YAML 파일 경로
    # 스크립트 위치 기준으로 dataset 폴더 생성
    script_dir = os.path.dirname(os.path.abspath(__file__))
    dataset_dir = os.path.join(script_dir, 'dataset')
    default_yaml = os.path.join(dataset_dir, 'rb10_positions.yaml')
    
    # Create directory if it doesn't exist
    os.makedirs(dataset_dir, exist_ok=True)
    
    # 컨트롤러 초기화 (센서 수집기와 APF 노드 전달)
    controller = RB10Controller(ip='192.168.111.50', sensor_collector=sensor_collector, apf_node=sensor_collector)
    
    print("="*80)
    print("RB10 Robot Controller with Data Recording and APF Control")
    print("="*80)
    
    while True:
        time.sleep(0.2)
        
        # 연결 확인
        if not (IsDataSockConnect() and IsCommandSockConnect()):
            print("Waiting for robot connection...")
            time.sleep(1)
            continue
            
        print("\n" + "-"*80)
        print("Select option:")
        print("  1: Load positions from YAML")
        print("  2: Set operation mode (REAL/SIMULATION)")
        print("  3: Save current position")
        print("  4: Execute trajectory")
        print("  5: Execute trajectory WITH recording")
        print("  6: APF ON")
        print("  7: APF OFF")
        print("  8: Create/Save trajectory")
        print("  0: EXIT")
        print("-"*80)
        if controller.apf_enabled:
            print(f"  [APF Status: ON]")
        else:
            print(f"  [APF Status: OFF]")
        print("-"*80)
        
        try:
            comm = input("Enter option: ").strip()
        except KeyboardInterrupt:
            print("\nExiting...")
            break
            
        if comm == "0":
            print("EXITING THE PROGRAM...")
            break
            
        elif comm == "1":
            # YAML 파일 로드
            yaml_file = input(f"Enter YAML file path [{default_yaml}]: ").strip()
            if not yaml_file:
                yaml_file = default_yaml
                
            controller.load_positions_from_yaml(yaml_file)

            print()
                            
        elif comm == "2":
            # 동작 모드 설정
            print("Select mode:")
            print("  1: REAL")
            print("  2: SIMULATION")
            mode = input("Enter mode: ").strip()
            
            if mode == "1":
                if IsInitialized():
                    SetProgramMode(PG_MODE.REAL)
                    print("Mode set to REAL")
                else:
                    print("ERROR: Robot is not initialized!")
            elif mode == "2":
                SetProgramMode(PG_MODE.SIMULATION)
                print("Mode set to SIMULATION")
            else:
                print("Invalid mode")

        elif comm == "3":
            # 현재 position 저장
            position_name = input("Enter name for current position: ").strip()
            
            yaml_file = input(f"Enter YAML file path [{default_yaml}]: ").strip()
            if not yaml_file:
                yaml_file = default_yaml
                
            controller.save_current_position(position_name, yaml_file)

        elif comm == "4":
            # Trajectory 실행
            if not controller.positions:
                print("No positions loaded. Loading from default YAML file...")
                if os.path.exists(default_yaml):
                    controller.load_positions_from_yaml(default_yaml)
                else:
                    print(f"ERROR: Default YAML file not found: {default_yaml}")
                    print("Please load YAML file first (option 1) or create one (option 3)")
                    continue
                
            # Trajectories가 있으면 trajectory 실행, 없으면 position 선택
            if controller.trajectories:
                print(f"Available trajectories: {list(controller.trajectories.keys())}")
                trajectory_name = input("Enter trajectory name: ").strip()
                
                vel = input("Enter velocity [100.0]: ").strip()
                vel = float(vel) if vel else 100.0
                
                acc = input("Enter acceleration [50.0]: ").strip()
                acc = float(acc) if acc else 50.0
                
                wait_time = input("Enter wait time between waypoints [1.0]: ").strip()
                wait_time = float(wait_time) if wait_time else 1.0
                
                # 실행 확인
                print(f"Execute trajectory '{trajectory_name}'?")
                confirm = input("Continue? (y/n): ").strip().lower()
                
                if confirm == 'y':
                    controller.execute_trajectory(trajectory_name, vel, acc, wait_time)
            else:
                # Trajectories가 없으면 position 선택
                print("No trajectories defined. Available positions:")
                for name in controller.positions.keys():
                    print(f"  - {name}")
                
                position_name = input("Enter position name to move to: ").strip()
                
                if position_name not in controller.positions:
                    print(f"ERROR: Position '{position_name}' not found")
                    continue
                
                vel = input("Enter velocity [100.0]: ").strip()
                vel = float(vel) if vel else 100.0
                
                acc = input("Enter acceleration [50.0]: ").strip()
                acc = float(acc) if acc else 50.0
                
                # 실행 확인
                print(f"Move to position '{position_name}'?")
                confirm = input("Continue? (y/n): ").strip().lower()
                
                if confirm == 'y':
                    controller.move_to_position(position_name, vel, acc)

        elif comm == "5":
            # Trajectory 실행하면서 레코딩
            if not controller.positions:
                print("No positions loaded. Loading from default YAML file...")
                if os.path.exists(default_yaml):
                    controller.load_positions_from_yaml(default_yaml)
                else:
                    print(f"ERROR: Default YAML file not found: {default_yaml}")
                    print("Please load YAML file first (option 1) or create one (option 3)")
                    continue
            
            # Trajectories가 있으면 trajectory 실행, 없으면 position 선택
            if controller.trajectories:
                print(f"Available trajectories: {list(controller.trajectories.keys())}")
                trajectory_name = input("Enter trajectory name: ").strip()
                
                vel = input("Enter velocity [50.0]: ").strip()
                vel = float(vel) if vel else 50.0
                
                acc = input("Enter acceleration [25.0]: ").strip()
                acc = float(acc) if acc else 25.0
                
                wait_time = input("Enter wait time between waypoints [1.0]: ").strip()
                wait_time = float(wait_time) if wait_time else 1.0
                
                filename = input("Enter filename (or press Enter for auto): ").strip()
                if not filename:
                    filename = None
                
                # 실행 확인
                print(f"Execute trajectory '{trajectory_name}' and record data?")
                confirm = input("Continue? (y/n): ").strip().lower()
                
                if confirm == 'y':
                    controller.execute_trajectory_with_recording(trajectory_name, vel, acc, wait_time, filename)
            else:
                # Trajectories가 없으면 position 선택
                print("No trajectories defined. Available positions:")
                for name in controller.positions.keys():
                    print(f"  - {name}")
                
                position_name = input("Enter position name to move to: ").strip()
                
                if position_name not in controller.positions:
                    print(f"ERROR: Position '{position_name}' not found")
                    continue
                
                vel = input("Enter velocity [50.0]: ").strip()
                vel = float(vel) if vel else 50.0
                
                acc = input("Enter acceleration [25.0]: ").strip()
                acc = float(acc) if acc else 25.0
                
                filename = input("Enter filename (or press Enter for auto): ").strip()
                if not filename:
                    filename = None
                
                # 실행 확인
                print(f"Move to position '{position_name}' and record data?")
                confirm = input("Continue? (y/n): ").strip().lower()
                
                if confirm == 'y':
                    controller.move_to_position_with_recording(position_name, vel, acc, filename)
        
        elif comm == "6":
            # APF ON
            controller.apf_on()
        
        elif comm == "7":
            # APF OFF
            controller.apf_off()
        
        elif comm == "8":
            # Create/Save trajectory
            if not controller.positions:
                print("No positions loaded. Loading from default YAML file...")
                if os.path.exists(default_yaml):
                    controller.load_positions_from_yaml(default_yaml)
                else:
                    print(f"ERROR: Default YAML file not found: {default_yaml}")
                    print("Please load YAML file first (option 1) or create positions (option 3)")
                    continue
            
            print("Available positions:")
            for name in controller.positions.keys():
                print(f"  - {name}")
            
            trajectory_name = input("Enter trajectory name: ").strip()
            if not trajectory_name:
                print("ERROR: Trajectory name cannot be empty")
                continue
            
            print("\nEnter position names in order (comma-separated, e.g., '1,2' or '1,2,1'):")
            position_input = input("Positions: ").strip()
            
            if not position_input:
                print("ERROR: At least one position is required")
                continue
            
            # Parse position names
            position_names = [name.strip() for name in position_input.split(',')]
            
            # Validate positions
            invalid_positions = [name for name in position_names if name not in controller.positions]
            if invalid_positions:
                print(f"ERROR: Invalid position names: {invalid_positions}")
                print(f"Available positions: {list(controller.positions.keys())}")
                continue
            
            yaml_file = input(f"Enter YAML file path [{default_yaml}]: ").strip()
            if not yaml_file:
                yaml_file = default_yaml
            
            # Save trajectory
            if controller.save_trajectory(trajectory_name, position_names, yaml_file):
                # Reload to update trajectories
                controller.load_positions_from_yaml(yaml_file)
                
        else:
            print("Invalid option")


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\nProgram interrupted by user")
    except Exception as e:
        print(f"ERROR: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # ROS2 정리
        try:
            rclpy.shutdown()
        except:
            pass
