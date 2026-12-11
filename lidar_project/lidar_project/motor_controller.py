import rclpy
from rclpy.node import Node
import RPi.GPIO as GPIO

class MotorController(Node):
	def __init__(self):
		super().__init__('motor_controller')

		GPIO.setmode(GPIO.BOARD)
		GPIO.setwarnings(False)
		self.motor_pin = 12
		GPIO.setup(self.motor_pin, GPIO.OUT, initial=GPIO.LOW)

		GPIO.output(self.motor_pin, GPIO.HIGH)

		self.get_logger().info('RPLIDAR motor started')

	def stop_motor(self):
		GPIO.output(self.motor_pin, GPIO.LOW)
		GPIO.cleanup()
		
		self.get_logger().info('RPLIDAR motor stopped')

def main(args=None):
	rclpy.init(args=args)
	
	node = MotorController()

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.stop_motor()
		node.destroy_node()
		rclpy.shutdown()
if __name__ == '__main__':
	main()
