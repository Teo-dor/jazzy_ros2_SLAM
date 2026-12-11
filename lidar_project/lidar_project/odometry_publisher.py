'''
Description:
    This Node publishes the odometry data from wheel encoders to the /odom topic

------
Publishing Topics:
    The channel containing odometry data
    /odom- nav_msgs/Odometry

Subscription Topics:
None
'''
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry

import RPi.GPIO as GPIO
import time
import threading
import math

from lidar_project_interfaces.msg import WheelPolarity

def wrap_to_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi

class OdometryPublisher(Node):
    
    def __init__(self):
        super().__init__('odometry_publisher')
        self.publisher = self.create_publisher(Odometry, '/odom', 10)

        self.subscriber =self.create_subscription(
                            WheelPolarity,
                            '/wheel_polarity',
                            self._polarity_callback,
                            10
                        )

        self.right_polarity = 1
        self.left_polarity = 1
        
        timer_period = 0.04
        self.timer = self.create_timer(timer_period, self.timer_callback)
        GPIO.setmode(GPIO.BOARD)
        GPIO.setwarnings(False)
        self.SENSOR_PIN_R = 29 
        self.SENSOR_PIN_L = 22
        GPIO.setup(self.SENSOR_PIN_L, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        GPIO.setup(self.SENSOR_PIN_R, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        
        self.R = 0.03 #Radius in Meters
        self.W = 0.106 #width in meters
        self.steps = 20 #20 steps in one full rotation
        self.time = time.monotonic()
        self.ticks = [0,0]
        self.lock = threading.Lock()
        self.v = [0,0]
        self.x = 0
        self.y = 0
        self.yaw = 0
        self.counter = [0,0]

        GPIO.add_event_detect(
            self.SENSOR_PIN_L,
            GPIO.FALLING,
            callback=self.wheel_callback_l
        )
    
        GPIO.add_event_detect(
            self.SENSOR_PIN_R,
            GPIO.FALLING,
            callback=self.wheel_callback_r
        )

    def wheel_callback_r(self, channel):
        with self.lock:
            self.ticks[0] +=1

    def wheel_callback_l(self, channel):
        with self.lock:
            self.ticks[1] +=1

    def timer_callback(self):
        with self.lock:
            if self.ticks[0] != 0:
                self.v[0] = self.right_polarity*(math.pi*2*self.R*self.ticks[0]/(time.monotonic() - self.time))/self.steps
                self.ticks[0] = 0
                self.counter[0] = 0
            elif self.ticks[0] == 0:
                self.counter[0] += 1
        
            if self.counter[0] >= 5:
                self.v[0] = 0

            if self.ticks[1] != 0:
                self.v[1] = self.left_polarity*(math.pi*2*self.R*self.ticks[1]/(time.monotonic() - self.time))/self.steps
                self.ticks[1] = 0
                self.counter[1] = 0
            elif self.ticks[1] == 0:
                self.counter[1] += 1
        
            if self.counter[1] >= 5:
                self.v[1] = 0

        
        dt = time.monotonic() - self.time
        self.time = time.monotonic()
        self.time = time.monotonic()

        omega = (self.v[0] - self.v[1])/self.W
        v_linear = (self.v[0] + self.v[1])/2
        d_yaw = omega * dt
        yaw_mid = wrap_to_pi(self.yaw + 0.5*d_yaw)
        self.x += v_linear*math.cos(yaw_mid)*dt
        self.y += v_linear*math.sin(yaw_mid)*dt

        self.yaw = wrap_to_pi(self.yaw + d_yaw)
        
        msg = Odometry()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'

        msg.child_frame_id = 'base_link'

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(self.yaw/2.0) 
        msg.pose.pose.orientation.w = math.cos(self.yaw/2.0)

        msg.twist.twist.linear.x = v_linear
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.x = 0.0
        msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = omega

        msg.pose.covariance[0] = 0.05 # variation(x)
        msg.pose.covariance[7] = 0.05 # variation(y)
        msg.pose.covariance[35] = 0.1 # variation(yaw)

        msg.twist.covariance[0] = 0.02 # var(vs)
        msg.twist.covariance[35] = 0.05 # var(vyaw = angular z)

        self.publisher.publish(msg)

        self.get_logger().info(f'Publishing: pos x: {msg.pose.pose.position.x:.4f} \t v: {v_linear:.4f} \t yaw: {self.yaw*180/math.pi:.4f}')

    def _polarity_callback(self, msg: WheelPolarity):
        if msg.wheel == "left":
            with self.lock:
                self.left_polarity = msg.polarity
        else:
            with self.lock:
                self.right_polarity = msg.polarity
    
def main(args=None):
    rclpy.init(args=args)

    odometry_publisher = OdometryPublisher()
    try:
        rclpy.spin(odometry_publisher)
    finally:
        # Destroy the Node
        odometry_publisher.destroy_node()
        # Shutdown ROS 2 communication
        rclpy.shutdown()

if __name__ == '__main__':
    #Execute the main function if the script is run directly through the terminal
    main()

    

