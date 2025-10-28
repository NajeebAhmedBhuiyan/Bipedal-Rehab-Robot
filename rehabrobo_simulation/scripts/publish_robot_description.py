#!/usr/bin/env python3
# publish_robot_description.py
# Usage: python3 publish_robot_description.py /path/to/model_gz.urdf

import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

class URDFPublisher(Node):
    def __init__(self, urdf_path):
        super().__init__('urdf_publisher_node')
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,   # latch
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.pub = self.create_publisher(String, '/robot_description', qos)
        try:
            with open(urdf_path, 'r') as f:
                self.urdf = f.read()
        except Exception as e:
            self.get_logger().error(f'Failed to read URDF at {urdf_path}: {e}')
            raise

        # publish at 1 Hz for a few seconds so late subscribers get it
        self.timer = self.create_timer(1.0, self.timer_cb)
        self.count = 0
        self.get_logger().info(f'Publishing /robot_description from: {urdf_path}')

    def timer_cb(self):
        msg = String()
        msg.data = self.urdf
        self.pub.publish(msg)
        self.count += 1
        # stop after 10 publishes (keeps the node alive long enough for subscribers)
        if self.count >= 10:
            self.get_logger().info('Published robot_description 10 times — stopping publisher timer.')
            # cancel the timer so callback stops being called
            self.timer.cancel()
            # do NOT call rclpy.shutdown() here; let main() shutdown cleanly

def main(args=None):
    rclpy.init(args=args)
    if len(sys.argv) < 2:
        print('Usage: publish_robot_description.py /full/path/to/model_gz.urdf', file=sys.stderr)
        return 1
    urdf_path = sys.argv[1]
    node = URDFPublisher(urdf_path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0

if __name__ == '__main__':
    sys.exit(main())
