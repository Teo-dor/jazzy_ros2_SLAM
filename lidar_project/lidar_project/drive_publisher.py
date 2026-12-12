import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from lidar_project_interfaces.msg import WheelPolarity

class DrivePublisher(Node):
    def __init__(self):
        super().__init__("drive_publisher")

        self.publisher_drive = self.create_publisher(String, "/drive", 10)
        self.publisher_polarity = self.create_publisher(WheelPolarity, '/wheel_polarity', 10)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()

        self._last_key_time = None
        self._timeout_sec = 0.25
        self._watchdog_timer = self.create_timer(0.05, self._check_drive_timeout)
        self._is_driving = True

    def publish_polarity(self, wheel, polarity):
        if not rclpy.ok() or self._stop_event.is_set():
            return
        msg = WheelPolarity()
        
        msg.polarity = polarity
        msg.wheel = wheel

        self.publisher_polarity.publish(msg)

            
    def publish_key(self, key):
        if not rclpy.ok() or self._stop_event.is_set():
            return
        msg = String()
        msg.data = key

        self.publisher_drive.publish(msg)
        self.get_logger().info(f'Publishing: {key}')
    def _check_drive_timeout(self):

        with self._lock:
            should_stop = False
            if self._is_driving and self._last_key_time is not None:
                if (time.monotonic() - self._last_key_time) >= self._timeout_sec:
                    self._is_driving = False
                    should_stop = True
                    
            elif self._is_driving == False and self._last_key_time is not None:
                if (time.monotonic() - self._last_key_time) <= self._timeout_sec:
                    self._is_driving = True

        if should_stop:
            self.publish_key("x")
            self.publish_polarity("left", 0)
            self.publish_polarity("right", 0)

def _read_key_raw( )-> str:
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)      
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def _keyboard_loop(node: DrivePublisher) -> None:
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
                node._stop_event.set()
                if rclpy.ok():
                    rclpy.shutdown()
                break
            if ch == "\x03":  # Ctrl+C in raw mode
                node._stop_event.set()
                if rclpy.ok():
                    rclpy.shutdown()
                break
            with node._lock:
                node._last_key_time = time.monotonic() 
                node._is_driving = True

            if ch is not None:
                node.publish_key(ch)
                if ch == "w":
                    node.publish_polarity("left", 1)
                    node.publish_polarity("right", 1)
                elif ch == "a":
                    node.publish_polarity("left", -1)
                    node.publish_polarity("right", 1)
                elif ch == "s":
                    node.publish_polarity("left", -1)
                    node.publish_polarity("right", -1)
                elif ch == "d":
                    node.publish_polarity("left", 1)
                    node.publish_polarity("right", -1)
                                

    except Exception as exc:
        node.get_logger().error(f"Keyboard loop error: {exc}")

def main(args=None) -> None:
    rclpy.init(args=args)
    node = DrivePublisher()

    kb_thread = threading.Thread(target=_keyboard_loop, args=(node,), daemon=True)
    kb_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        kb_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()