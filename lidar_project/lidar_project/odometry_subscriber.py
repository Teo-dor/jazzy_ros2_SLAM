import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry

class OdometrySubscriber(Node):
    def __init__(self):
        super().__init__("odometry_subscriber")
        self.subscriber =self.create_subscription(
                    Odometry,
                    '/odom',
                    self.listener_callback,
                    10
                )
    def listener_callback(self, msg):
        self.get_logger().info(f"I heard: {msg.twist.twist.linear.x}")

def main(args=None):
    rclpy.init(args=args)

    odometry_subscriber = OdometrySubscriber()
    try:
        rclpy.spin(odometry_subscriber)
    except KeyboardInterrupt:
        pass
    finally:
        odometry_subscriber.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()