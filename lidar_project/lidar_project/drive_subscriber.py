import rclpy
from rclpy.node import Node
import RPi.GPIO as GPIO
import threading
import time

from std_msgs.msg import String

L1, L2, R1, R2 = 18, 11, 13, 16
PWMPinA, PWMPinB = 32, 33
STBY = 15

class DriveSubscriber(Node):
    def __init__(self):
        super().__init__("drive_subscriber")

        self.declare_parameter("speed_l", 80.0)
        self.declare_parameter("speed_r", 75.0)
        self.declare_parameter("pwm_freq", 1000.0)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._cleaned_up = False
        self._forward = False

        self.key = ""
        self._last_key_time = time.monotonic()
        self._timeout_sec = 0.52 # From testing
        self._watchdog_timer = self.create_timer(0.05, self._check_drive_timeout)

        self._init_gpio()

        self.subscriber_key = self.create_subscription(
            String,
            '/drive',
            self.listener_callback_key,
            10
        )
    def _init_gpio(self) -> None:
        GPIO.setmode(GPIO.BOARD)

        GPIO.setup(R1, GPIO.OUT)
        GPIO.setup(R2, GPIO.OUT)
        GPIO.setup(L1, GPIO.OUT)
        GPIO.setup(L2, GPIO.OUT)
        GPIO.setup(PWMPinA, GPIO.OUT)
        GPIO.setup(PWMPinB, GPIO.OUT)
        GPIO.setup(STBY, GPIO.OUT)

        freq = float(self.get_parameter("pwm_freq").value)
        self._pwm_r = GPIO.PWM(PWMPinA, freq)
        self._pwm_l = GPIO.PWM(PWMPinB, freq)
        self._pwm_r.start(0.0)
        self._pwm_l.start(0.0)
        GPIO.output(STBY, GPIO.HIGH)

    def _speeds(self) -> tuple[float, float]:
        speed_l = max(0.0, min(100.0, float(self.get_parameter("speed_l").value)))
        speed_r = max(0.0, min(100.0, float(self.get_parameter("speed_r").value)))
        return speed_l, speed_r

    def _apply_pins(
        self,
        r1: bool,
        r2: bool,
        l1: bool,
        l2: bool,
        duty_l: float,
        duty_r: float,
    ) -> None:
        if self._cleaned_up:
            return
        GPIO.output(R1, r1)
        GPIO.output(R2, r2)
        GPIO.output(L1, l1)
        GPIO.output(L2, l2)
        self._pwm_r.ChangeDutyCycle(duty_r)
        self._pwm_l.ChangeDutyCycle(duty_l)

    def stop(self) -> None:
        with self._lock:
            self._apply_pins(False, False, False, False, 0, 0)
        self._forward = False

    def forward(self) -> None:
        speed_l, speed_r = self._speeds()
        if self._forward == True:
            self._apply_pins(True, False, False, True, speed_l, speed_r)
        else:
            for i in range(1, 11):
                with self._lock:
                    self._apply_pins(True, False, False, True, speed_l*i/10, speed_r*i/10)
                    time.sleep(0.03)
        self._forward = True
    
    def reverse(self) -> None:
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._apply_pins(False, True, True, False, speed_l, speed_r)
        self._forward = False

    def left_turn(self) -> None:
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._apply_pins(True, False, True, False, speed_l, speed_r)
        self._forward = False

    def right_turn(self) -> None:
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._apply_pins(False, True, False, True, speed_l, speed_r)
        self._forward = False
   
    def cleanup_gpio(self) -> None:
        with self._lock:
            if self._cleaned_up:
                return
            self._cleaned_up = True
            self._stop_event.set()
            try:
                GPIO.output(STBY, GPIO.LOW)
                GPIO.output(R1, False)
                GPIO.output(R2, False)
                GPIO.output(L1, False)
                GPIO.output(L2, False)
                self._pwm_l.stop()
                self._pwm_r.stop()
            finally:
                GPIO.cleanup()

    def listener_callback_key(self, msg):
        with self._lock:
            self.key = msg.data
            self._last_key_time = time.monotonic()
        
    def _check_drive_timeout(self):
            should_stop = False
            now = time.monotonic()
            with self._lock:
                if (now - self._last_key_time) >= self._timeout_sec:
                    self.key = ""
            if should_stop:
                self.stop()
def _drive_loop(node: DriveSubscriber):
    cmd = ""
    valid_keys = {"w", "a", "s", "d", "q"}
    try:
        while rclpy.ok() and not node._stop_event.is_set():
            with node._lock:
                if node.key in valid_keys:
                    cmd = node.key
                else:
                    cmd = ""
            if cmd == "q":
                raise KeyboardInterrupt
            elif cmd == "w":
                node.forward()
            elif cmd == "a":
                node.left_turn()
            elif cmd == "s":
                node.reverse()
            elif cmd == "d":
                node.right_turn()
            else:
                node.stop()
            time.sleep(0.02)
    except KeyboardInterrupt:
        node._stop_event.set()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = DriveSubscriber()

    kb_thread = threading.Thread(target=_drive_loop, args=(node,), daemon=True)
    kb_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.cleanup_gpio()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        kb_thread.join(timeout=1.0)

