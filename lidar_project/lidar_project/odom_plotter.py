import math
import threading

import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class OdomPlotter(Node):

    def __init__(self, arrow_step: int = 10):
        super().__init__("odom_plotter")

        

        self.arrow_step = max(1, arrow_step)
        self._lock = threading.Lock()

        self.xs: list[float] = []
        self.ys: list[float] = []
        self.yaws: list[float] = []

        self.subscription = self.create_subscription(
            Odometry,
            "/odom",
            self._odom_callback,
            10,
        )
        self.get_logger().info("Subscribed to /odom — waiting for messages...")

    @staticmethod
    def _yaw_from_z_quat(z: float, w: float) -> float:
        # Valid when roll = 0 and pitch = 0 (pure rotation around Z).
        return 2.0 * math.atan2(z, w)

    def _odom_callback(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        yaw = self._yaw_from_z_quat(qz, qw)

        with self._lock:
            self.xs.append(x)
            self.ys.append(y)
            self.yaws.append(yaw)

    def get_snapshot(self) -> tuple[list[float], list[float], list[float]]:
        with self._lock:
            return list(self.xs), list(self.ys), list(self.yaws)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomPlotter(arrow_step=10)

    # Run rclpy spin in a background thread so Matplotlib owns the main GUI thread.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    plt.ion()
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_title("2D Odometry Trajectory (/odom)")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, linestyle="--", alpha=0.5)

    (path_line,) = ax.plot([], [], "-b", linewidth=1.8, label="Trajectory")
    (start_pt,) = ax.plot([], [], "go", markersize=7, label="Start")
    (current_pt,) = ax.plot([], [], "ro", markersize=7, label="Current")
    quiver = None
    ax.legend(loc="best")

    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            xs, ys, yaws = node.get_snapshot()

            if xs:
                path_line.set_data(xs, ys)
                start_pt.set_data([xs[0]], [ys[0]])
                current_pt.set_data([xs[-1]], [ys[-1]])

                if quiver is not None:
                    quiver.remove()
                    quiver = None

                idx = list(range(0, len(xs), node.arrow_step))
                if (len(xs) - 1) not in idx:
                    idx.append(len(xs) - 1)

                ax_x = [xs[i] for i in idx]
                ax_y = [ys[i] for i in idx]
                u = [math.cos(yaws[i]) for i in idx]
                v = [math.sin(yaws[i]) for i in idx]

                quiver = ax.quiver(
                    ax_x,
                    ax_y,
                    u,
                    v,
                    angles="xy",
                    scale_units="xy",
                    scale=4.0,
                    width=0.004,
                    color="tab:orange",
                    alpha=0.8,
                )

                ax.relim()
                ax.autoscale_view()

            fig.canvas.draw_idle()
            fig.canvas.flush_events()
            plt.pause(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        plt.ioff()
        plt.close(fig)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()