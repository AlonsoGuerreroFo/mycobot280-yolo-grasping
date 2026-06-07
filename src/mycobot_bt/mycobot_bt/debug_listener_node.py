#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class DebugListenerNode(Node):
    def __init__(self):
        super().__init__('bt_debug_listener')
        self.create_subscription(String, '/bt/debug', self._cb, 10)
        print("[bt_debug] Escuchando /bt/debug — esperando mensajes...\n")

    def _cb(self, msg: String):
        print(f"[BT] {msg.data}")


def main(args=None):
    rclpy.init(args=args)
    node = DebugListenerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
