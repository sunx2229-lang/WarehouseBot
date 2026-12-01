
import time
import argparse
import re
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    ReliabilityPolicy,
    qos_profile_sensor_data
)

from std_msgs.msg import String, Int32, Empty
from nav_msgs.msg import Odometry


class RegressionTest(Node):

    def __init__(self, log_path):

        super().__init__("warehouse_regression_test")

        self.log_path = Path(log_path)

        self.current_state = None
        self.pending = None

        self.events = []

        self.last_odom = 0.0
        self.stopped_since = None

        qos = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.state_sub = self.create_subscription(
            String, "/delivery/state",
            self.on_state, qos
        )

        self.queue_sub = self.create_subscription(
            Int32, "/delivery/queue_size",
            self.on_queue, qos
        )

        self.odom_sub = self.create_subscription(
            Odometry, "/odom",
            self.on_odom, qos_profile_sensor_data
        )

        self.task_pub = self.create_publisher(
            String, "/delivery/task", 10
        )

        self.cancel_pub = self.create_publisher(
            Empty, "/delivery/cancel", 10
        )

        self.reset_pub = self.create_publisher(
            Empty, "/delivery/reset", 10
        )

    def on_state(self, msg):

        self.current_state = msg.data
        self.events.append(msg.data)

        print(f"[STATE] {msg.data}", flush=True)

    def on_queue(self, msg):

        self.pending = msg.data

        print(f"[QUEUE] {msg.data}", flush=True)

    def on_odom(self, msg):

        now = time.monotonic()

        self.last_odom = now

        twist = msg.twist.twist

        stopped = (
            abs(twist.linear.x) < 0.02
            and abs(twist.linear.y) < 0.02
            and abs(twist.angular.z) < 0.05
        )

        if stopped:

            if self.stopped_since is None:
                self.stopped_since = now

        else:

            self.stopped_since = None

    def check(self, condition, message):

        if not condition:
            raise RuntimeError(message)

    def wait_for(self, condition, name,
                 timeout=30.0, normal=False):

        deadline = time.monotonic() + timeout

        while rclpy.ok():

            if normal and self.current_state in {
                "FAILED", "CANCELED", "CANCELING"
            }:
                raise RuntimeError(
                    f"Unexpected state: {self.current_state}"
                )

            if condition():
                return

            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"Timeout: {name}"
                )

            rclpy.spin_once(
                self, timeout_sec=0.05
            )

        raise RuntimeError("ROS2 shutdown")

    def spin_for(self, seconds):

        deadline = time.monotonic() + seconds

        while time.monotonic() < deadline:

            rclpy.spin_once(
                self, timeout_sec=0.05
            )

    def stopped(self):

        now = time.monotonic()

        return (
            self.stopped_since is not None
            and now - self.stopped_since >= 1.0
            and now - self.last_odom < 0.5
        )

    def submit(self, pickup, dropoff):

        self.task_pub.publish(
            String(data=f"{pickup} {dropoff}")
        )

    def log_since(self, offset):

        with self.log_path.open("rb") as f:

            f.seek(offset)

            return f.read().decode(
                "utf-8", errors="replace"
            )

    def prepare(self):

        self.check(
            self.log_path.is_file(),
            "Manager log not found"
        )

        self.wait_for(
            lambda: (
                self.task_pub.get_subscription_count() == 1
                and self.cancel_pub.get_subscription_count() == 1
                and self.reset_pub.get_subscription_count() == 1
                and self.count_publishers("/delivery/state") == 1
                and self.count_publishers("/delivery/queue_size") == 1
                and self.current_state is not None
                and self.pending is not None
            ),
            "Manager connection",
            timeout=20.0
        )

        self.check(
            self.current_state == "IDLE"
            and self.pending == 0,
            "Start with IDLE and an empty queue"
        )

        self.wait_for(
            self.stopped,
            "Robot stationary"
        )

        print("[PASS] T03: System ready")

    def test_invalid_task(self):

        offset = self.log_path.stat().st_size
        mark = len(self.events)

        self.submit("unknown", "dropoff_b")

        self.wait_for(
            lambda: "Unknown station" in self.log_since(offset),
            "Invalid task rejection",
            timeout=5.0
        )

        self.spin_for(1.0)

        self.check(
            self.current_state == "IDLE"
            and self.pending == 0
            and len(self.events) == mark,
            "Invalid task was not rejected"
        )

        print("[PASS] T08: Invalid task rejected")

    def test_delivery_queue(self):

        offset = self.log_path.stat().st_size

        mark = len(self.events)

        start = time.monotonic()

        self.submit("pickup_a", "dropoff_b")

        self.wait_for(
            lambda: self.current_state == "GO_PICKUP",
            "First order started",
            normal=True
        )

        self.submit("dropoff_b", "pickup_a")

        self.wait_for(
            lambda: self.pending == 1,
            "Second order queued",
            normal=True
        )

        self.wait_for(
            lambda: (
                self.events[mark:].count("COMPLETED") == 2
                and self.current_state == "IDLE"
                and self.pending == 0
            ),
            "Two deliveries completed",
            timeout=800.0,
            normal=True
        )

        expected = [
            "GO_PICKUP",
            "LOADING",
            "GO_DROPOFF",
            "UNLOADING",
            "RETURN_HOME",
            "COMPLETED",
            "IDLE"
        ]

        self.check(
            self.events[mark:] == expected * 2,
            "Unexpected FSM transitions"
        )

        log = self.log_since(offset)

        starts = re.findall(
            r"START #(\d+) \| (\S+) -> (\S+)",
            log
        )

        finishes = re.findall(
            r"FINISHED #(\d+)",
            log
        )

        self.check(
            len(starts) == 2
            and starts[0][1:] == ("pickup_a", "dropoff_b")
            and starts[1][1:] == ("dropoff_b", "pickup_a")
            and finishes == [x[0] for x in starts],
            "FIFO order mismatch"
        )

        elapsed = time.monotonic() - start

        print("[PASS] T04: Delivery completed")
        print("[PASS] T05: FIFO order verified")
        print(f"Two-delivery wall time: {elapsed:.2f} s")

    def test_cancel_and_reset(self):

        self.submit("pickup_a", "dropoff_b")

        self.wait_for(
            lambda: self.current_state == "GO_PICKUP",
            "Cancel-test navigation",
            normal=True
        )

        self.submit("dropoff_b", "pickup_a")

        self.wait_for(
            lambda: self.pending == 1,
            "Pending order retained",
            normal=True
        )

        self.check(
            self.current_state == "GO_PICKUP",
            "Cancel test must happen before loading"
        )

        start = time.monotonic()

        self.cancel_pub.publish(Empty())

        self.wait_for(
            lambda: self.current_state == "CANCELED",
            "Cancel confirmation"
        )

        elapsed = time.monotonic() - start

        self.stopped_since = None

        self.wait_for(
            self.stopped,
            "Stop after cancellation",
            timeout=15.0
        )

        self.check(
            self.pending == 1,
            "Pending order lost after cancellation"
        )

        print("[PASS] T06: Cancel and stop")
        print(f"Cancel confirmation: {elapsed:.3f} s")

        # 仅用于本项目的仿真回归实验
        # 取消发生在装货之前
        # 已确认停车，剩余订单仍在队列中

        mark = len(self.events)

        self.reset_pub.publish(Empty())

        self.wait_for(
            lambda: (
                "COMPLETED" in self.events[mark:]
                and self.current_state == "IDLE"
                and self.pending == 0
            ),
            "Resume pending order",
            timeout=400.0,
            normal=False
        )

        print("[PASS] T07: Queue recovery")

    def test_timeout(self):

        offset = self.log_path.stat().st_size

        start = time.monotonic()

        self.submit("pickup_a", "dropoff_b")

        self.wait_for(
            lambda: self.current_state == "FAILED",
            "Navigation timeout",
            timeout=30.0
        )

        self.stopped_since = None

        self.wait_for(
            self.stopped,
            "Stop after timeout",
            timeout=15.0
        )

        self.check(
            "NAVIGATION TIMEOUT" in self.log_since(offset),
            "FAILED was not caused by timeout"
        )

        elapsed = time.monotonic() - start

        print("[PASS] T09: Navigation timeout")
        print(f"Timeout and stop: {elapsed:.3f} s")


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--log",
        default="/tmp/warehouse_system.log"
    )

    parser.add_argument(
        "--timeout-test",
        action="store_true"
    )

    args = parser.parse_args()

    rclpy.init()

    node = None

    try:

        node = RegressionTest(args.log)

        node.prepare()

        if args.timeout_test:

            node.test_timeout()

        else:

            node.test_invalid_task()

            node.test_delivery_queue()

            node.test_cancel_and_reset()

        print("========== REGRESSION PASS ==========")

        return 0

    except Exception as e:

        print(f"[FAIL] {e}", flush=True)

        return 1

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
