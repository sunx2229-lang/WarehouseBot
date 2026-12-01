
from pathlib import Path

import rclpy
from nav2_msgs.srv import GetCostmap


def main():

    rclpy.init()

    node = rclpy.create_node('costmap_snapshot')

    try:

        client = node.create_client(
            GetCostmap,
            '/global_costmap/get_costmap'
        )

        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('Costmap service unavailable')

        future = client.call_async(GetCostmap.Request())

        rclpy.spin_until_future_complete(
            node, future, timeout_sec=10.0
        )

        if not future.done() or future.result() is None:
            raise RuntimeError('Costmap request failed')

        msg = future.result().map

        w = msg.metadata.size_x
        h = msg.metadata.size_y
        resolution = msg.metadata.resolution

        if w == 0 or h == 0 or len(msg.data) != w * h:
            raise RuntimeError('Invalid costmap')

        path = Path(__file__).parent / 'warehouse_costmap.txt'

        with path.open('w') as f:

            f.write(f'{w} {h} {resolution}\n')

            for y in range(h):

                row = msg.data[y*w:(y+1)*w]

                f.write(' '.join(map(str, row)) + '\n')

        print('========== COSTMAP SAVED ==========')
        print(f'Size: {w} x {h}')
        print(f'Resolution: {resolution} m')
        print(f'Total cells: {w*h}')
        print(f'Blocked cells: {sum(c >= 190 for c in msg.data)}')
        print(f'Output: {path}')

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
