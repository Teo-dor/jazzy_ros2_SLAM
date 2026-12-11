import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
import RPi.GPIO as GPIO

from lidar_project_interfaces.msg import WheelPolarity

R1, R2, L1, L2 = 18, 11, 13, 16
PWMPinA, PWMPinB = 33, 32
STBY = 15



class DriveNode(Node):

    def __init__(self) -> None:
        super().__init__("drive")

        self.publisher = self.create_publisher(WheelPolarity, '/wheel_polarity', 10)

        self.declare_parameter("speed_l", 80.0)
        self.declare_parameter("speed_r", 80.0)
        self.declare_parameter("pwm_freq", 1000.0)
        self.declare_parameter("hold_timeout", 0.15)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._last_cmd_time = 0.0
        self._active_motion: str | None = None
        self._cleaned_up = False

        self._init_gpio()

        # Periodically stop motors if no key command arrived within hold_timeout.
        self._watchdog_timer = self.create_timer(0.05, self._watchdog_callback)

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
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._active_motion = None
            self._apply_pins(False, False, False, False, speed_l, speed_r)

    def forward(self) -> None:
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._active_motion = "forward"
            self._last_cmd_time = time.monotonic()
            self._apply_pins(False, True, True, False, speed_l, speed_r)
            self.publish("right", 1)
            self.publish("left", 1)

    def reverse(self) -> None:
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._active_motion = "reverse"
            self._last_cmd_time = time.monotonic()
            self._apply_pins(True, False, False, True, speed_l, speed_r)
            self.publish("right", -1)
            self.publish("left", -1)
            
    def left_turn(self) -> None:
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._active_motion = "left_turn"
            self._last_cmd_time = time.monotonic()
            self._apply_pins(True, False, True, False, speed_l, speed_r)
            self.publish("right", 1)
            self.publish("left", -1)


    def right_turn(self) -> None:
        speed_l, speed_r = self._speeds()
        with self._lock:
            self._active_motion = "right_turn"
            self._last_cmd_time = time.monotonic()
            self._apply_pins(False, True, False, True, speed_l, speed_r)
            self.publish("right", -1)
            self.publish("left", 1)

    def _watchdog_callback(self) -> None:
        timeout = float(self.get_parameter("hold_timeout").value)
        with self._lock:
            if self._active_motion is not None and (
                time.monotonic() - self._last_cmd_time
            ) > timeout:
                self._active_motion = None
                speed_l, speed_r = self._speeds()
                self._apply_pins(False, False, False, False, speed_l, speed_r)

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
    def publish(self, wheel, polarity):
        msg = WheelPolarity()
        
        msg.polarity = polarity
        msg.wheel = wheel

        self.publisher.publish(msg)

def _read_key_raw() -> str:
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def _keyboard_loop(node: DriveNode) -> None:
    key_actions = {
        "w": node.forward,
        "s": node.reverse,
        "a": node.left_turn,
        "d": node.right_turn,
    }
    print(
        "Press W/A/S/D to move. Hold key to keep moving; release to stop. Press Q to quit."
    )
    try:
        while rclpy.ok() and not node._stop_event.is_set():
            if not sys.stdin.isatty():
                time.sleep(0.1)
                continue
            ch = _read_key_raw().lower()
            if ch == "q":
                node.get_logger().info("Quit key pressed; shutting down drive node.")
                node.stop()
                node._stop_event.set()
                if rclpy.ok():
                    rclpy.shutdown()
                break
            if ch == "\x03":  # Ctrl+C in raw mode
                node.stop()
                node._stop_event.set()
                if rclpy.ok():
                    rclpy.shutdown()
                break
            action = key_actions.get(ch)
            if action is not None:
                action()
    except Exception as exc:
        node.get_logger().error(f"Keyboard loop error: {exc}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DriveNode()

    kb_thread = threading.Thread(target=_keyboard_loop, args=(node,), daemon=True)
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


if __name__ == "__main__":
    main()