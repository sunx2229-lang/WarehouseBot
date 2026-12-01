
import time

import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import NavigateToPose


class NavigationReadiness(Node):

    def __init__(self):

        super().__init__("navigation_readiness_check")

        self.names = [
            "map_server",
            "amcl",
            "planner_server",
            "controller_server",
            "bt_navigator"
        ]

        self.lifecycle_clients = {
            name: self.create_client(
                GetState,
                f"/{name}/get_state"
            )
            for name in self.names
        }

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            "/navigate_to_pose"
        )

    def is_active(self, name):

        client = self.lifecycle_clients[name]

        if not client.service_is_ready():
            return False

        future = client.call_async(
            GetState.Request()
        )

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=1.0
        )

        if not future.done():

            client.remove_pending_request(future)

            return False

        try:

            result = future.result()

            return (
                result is not None
                and result.current_state.id
                == State.PRIMARY_STATE_ACTIVE
            )

        except Exception:
            return False

    def wait_until_ready(self):

        deadline = time.monotonic() + 300.0

        last_log = 0.0

        while rclpy.ok():

            states = {
                name: self.is_active(name)
                for name in self.names
            }

            action_ready = (
                self.nav_client.server_is_ready()
            )

            if all(states.values()) and action_ready:

                self.get_logger().info(
                    "NAVIGATION READY"
                )

                return True

            now = time.monotonic()

            if now >= deadline:

                self.get_logger().error(
                    "Navigation readiness timeout"
                )

                return False

            if now - last_log >= 5.0:

                waiting = [
                    name
                    for name, active in states.items()
                    if not active
                ]

                if not action_ready:
                    waiting.append("navigate_to_pose")

                self.get_logger().info(
                    "Waiting for: " + ", ".join(waiting)
                )

                last_log = now

            rclpy.spin_once(
                self,
                timeout_sec=0.2
            )

        return False


def main():

    rclpy.init()

    node = NavigationReadiness()

    try:

        return 0 if node.wait_until_ready() else 1

    except KeyboardInterrupt:

        return 130

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
