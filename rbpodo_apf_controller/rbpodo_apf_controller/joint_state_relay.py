"""Joint state relay node to fix QoS compatibility.

Relays /joint_states from RELIABLE publisher to BEST_EFFORT subscriber
to ensure robot_state_publisher can receive messages properly.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class JointStateRelay(Node):
    def __init__(self):
        super().__init__('joint_state_relay')
        
        # Subscribe with RELIABLE QoS (to match servo_vr_node)
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Publish with BEST_EFFORT QoS (to match robot_state_publisher)
        best_effort_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        self.sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            reliable_qos
        )
        
        self.pub = self.create_publisher(
            JointState,
            '/joint_states_relayed',
            best_effort_qos
        )
        
        self.get_logger().info('Joint state relay initialized')
        self.get_logger().info('  Subscribing to /joint_states (RELIABLE)')
        self.get_logger().info('  Publishing to /joint_states_relayed (BEST_EFFORT)')
    
    def joint_state_callback(self, msg):
        """Relay joint state message with updated timestamp."""
        relayed_msg = JointState()
        relayed_msg.header = msg.header
        relayed_msg.header.stamp = self.get_clock().now().to_msg()
        relayed_msg.name = msg.name
        relayed_msg.position = msg.position
        relayed_msg.velocity = msg.velocity if msg.velocity else []
        relayed_msg.effort = msg.effort if msg.effort else []
        
        self.pub.publish(relayed_msg)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

