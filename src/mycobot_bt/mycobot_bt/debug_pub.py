from std_msgs.msg import String


def bt_debug(node, msg: str):
    """Publica un mensaje de debug en /bt/debug si el nodo tiene el publisher."""
    if hasattr(node, 'bt_debug_pub'):
        node.bt_debug_pub.publish(String(data=msg))
