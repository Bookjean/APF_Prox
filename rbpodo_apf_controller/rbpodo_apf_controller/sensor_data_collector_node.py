#!/usr/bin/env python3
"""Sensor Data Collector Node for RB10 robot.

This node collects sensor data from proximity, raw, and ToF distance sensors
and publishes aggregated sensor data.

Topics:
    Subscribes:
        - /proximity_distance1-8: Proximity distance sensors (Range)
        - /raw_distance1-8: Raw distance sensors (Range)
        - /tof_distance1-8: ToF distance sensors (Range)
    
    Publishes:
        - /sensor_data_collector/data: Aggregated sensor data (custom message)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float32MultiArray


class SensorDataCollectorNode(Node):
    """ROS2 센서 데이터 수집 노드"""
    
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
        
        # Publisher for aggregated sensor data
        self.data_pub = self.create_publisher(
            Float32MultiArray,
            '/sensor_data_collector/data',
            10
        )
        
        # Timer to publish aggregated data
        self.timer = self.create_timer(0.01, self.publish_sensor_data)  # 100 Hz
        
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
    
    def publish_sensor_data(self):
        """Aggregated sensor data를 토픽으로 발행"""
        msg = Float32MultiArray()
        # Format: [prox1-8, raw1-8, tof1-8] = 24 values
        msg.data = (
            self.proximity_distances +
            self.raw_distances +
            self.tof_distances
        )
        self.data_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorDataCollectorNode()
    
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

