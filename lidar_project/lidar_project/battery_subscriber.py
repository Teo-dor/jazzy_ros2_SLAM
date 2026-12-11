"""
Description:
    This node subscribes to the /battery topic from battery_publisher

"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

class BatterySubscriber(Node):
    def __init__(self):
        super().__init__('battery_subscriber')
        self.subscriber =self.create_subscription(
            BatteryState,
            '/battery_topic',
            self.listener_callback,
            10
        )
        self.voltage = 0
        self.current = 0
        self.p = 0
    def listener_callback(self, msg):
        self.get_logger().info(f"I heard: \n percentage = {msg.percentage} \n voltage = {msg.voltage}V \n current = {msg.current}mA")
        self.voltage = msg.voltage
        self.current = msg.current
        self.p = msg.percentage

def main(args=None):
    rclpy.init(args=args)

    battery_subscriber = BatterySubscriber()

    rclpy.spin(battery_subscriber)

    battery_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()