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
        self._timeout_sec = 0.50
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
        should_stop = False
        now = time.monotonic()
        with self._lock:
            if self._is_driving and self._last_key_time is not None:
                if (now - self._last_key_time) >= self._timeout_sec:
                    self._is_driving = False
                    should_stop = True
                    self._last_key_time = None
                    
            elif self._is_driving == False and self._last_key_time is not None:
                if (now - self._last_key_time) <= self._timeout_sec:
                    self._is_driving = True

        if should_stop:
            self.publish_key("x")
            self.publish_polarity("left", 0)
            self.publish_polarity("right", 0)


def _keyboard_loop(node: DrivePublisher) -> None:
    valid_keys = {"w", "a", "s", "d"}
    print(
        "Press W/A/S/D to move. Hold key to keep moving; release to stop. Press Q to quit."
    )
    if not sys.stdin.isatty():
        node.get_logger().warning("stdin is not a TTY; keyboard loop exiting.")
        return
    
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while rclpy.ok() and not node._stop_event.is_set():
            ch = sys.stdin.read(1)
            if not ch:
                continue
            ch = ch.lower()
            if ch == "q" or ch == "\x03":
                node.get_logger().info("Quit key pressed; shutting down drive node.")
                node._stop_event.set()
                if rclpy.ok():
                    rclpy.shutdown()
                break
            
            if ch in valid_keys:
                with node._lock:
                    node._last_key_time = time.monotonic() 
                    node._is_driving = True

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
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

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