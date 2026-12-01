
import time

import rclpy

from rclpy.node import Node
from rclpy.time import Time

from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State

from tf2_ros import Buffer, TransformListener


def main():

    rclpy.init()

    node = Node('localization_readiness_check')

    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)

    map_client = node.create_client(
        GetState, '/map_server/get_state'
    )

    amcl_client = node.create_client(
        GetState, '/amcl/get_state'
    )

    def is_active(client):

        if not client.service_is_ready():
            return False

        future = client.call_async(GetState.Request())

        rclpy.spin_until_future_complete(
            node, future, timeout_sec=1.0
        )

        if not future.done():
            client.remove_pending_request(future)
            return False

        result = future.result()

        return (
            result is not None and
            result.current_state.id ==
            State.PRIMARY_STATE_ACTIVE
        )

    node.get_logger().info(
        'Waiting for localization and initial pose...'
    )

    last_log = 0.0
    exit_code = 1

    try:

        while rclpy.ok():

            rclpy.spin_once(
                node, timeout_sec=0.2
            )

            map_ready = is_active(map_client)
            amcl_ready = is_active(amcl_client)

            tf_ready = buffer.can_transform(
                'map',
                'base_footprint',
                Time()
            )

            if map_ready and amcl_ready and tf_ready:

                node.get_logger().info(
                    'LOCALIZATION READY. Starting navigation.'
                )

                exit_code = 0
                break

            now = time.monotonic()

            if now - last_log >= 5.0:

                node.get_logger().info(
                    f'Map: {map_ready} | '
                    f'AMCL: {amcl_ready} | '
                    f'TF: {tf_ready}'
                )

                last_log = now

            time.sleep(0.2)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
