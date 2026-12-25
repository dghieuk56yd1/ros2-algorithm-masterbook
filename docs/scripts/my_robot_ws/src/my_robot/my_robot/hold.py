"""Service client that asks once and leaves:  ros2 run my_robot hold on|off"""
import sys

import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool


def main():
    rclpy.init()
    node = Node("hold_client")
    # --8<-- [start:client]
    client = node.create_client(SetBool, "safety_gate/hold")
    if not client.wait_for_service(timeout_sec=2.0):        # never wait forever
        sys.exit("safety_gate is not running")
    future = client.call_async(SetBool.Request(data=sys.argv[1:] != ["off"]))
    rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
    if not future.done():
        sys.exit("safety_gate did not answer")
    print(future.result().message)
    # --8<-- [end:client]
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
