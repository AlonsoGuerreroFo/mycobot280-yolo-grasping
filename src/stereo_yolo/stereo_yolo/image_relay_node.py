#!/usr/bin/env python3
"""
Relay de imágenes con throttle y compresión JPEG.

Suscribe /color/image_raw y /yolo/debug/image y republica versiones
reducidas en calidad/resolución a máximo MAX_FPS fotogramas por segundo
como sensor_msgs/CompressedImage.

Tópicos de salida:
  /color/image_relay/compressed
  /yolo/debug/image_relay/compressed
"""

import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image


MAX_FPS   = 14
MIN_DELAY = 1.0 / MAX_FPS   # segundos entre frames publicados


class ImageRelayNode(Node):

    def __init__(self):
        super().__init__('image_relay_node')

        self.declare_parameter('scale',   0.5)   # factor de escala (0.5 = mitad)
        self.declare_parameter('quality', 50)    # calidad JPEG 0-100
        self.declare_parameter('max_fps', MAX_FPS)

        self._scale   = self.get_parameter('scale').value
        self._quality = self.get_parameter('quality').value
        self._delay   = 1.0 / self.get_parameter('max_fps').value

        self._bridge = CvBridge()
        self._last_color = 0.0
        self._last_yolo  = 0.0

        self._pub_color = self.create_publisher(
            CompressedImage, '/color/image_relay/compressed', 5)
        self._pub_yolo  = self.create_publisher(
            CompressedImage, '/yolo/debug/image_relay/compressed', 5)

        self.create_subscription(Image, '/color/image_raw',    self._cb_color, 5)
        self.create_subscription(Image, '/yolo/debug/image',   self._cb_yolo,  5)

        self.get_logger().info(
            f'image_relay listo — scale={self._scale} quality={self._quality} '
            f'max_fps={self.get_parameter("max_fps").value}'
        )

    def _compress(self, msg: Image) -> CompressedImage | None:
        try:
            cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge error: {e}')
            return None

        if self._scale != 1.0:
            h, w = cv_img.shape[:2]
            cv_img = cv2.resize(
                cv_img,
                (int(w * self._scale), int(h * self._scale)),
                interpolation=cv2.INTER_AREA,
            )

        ok, buf = cv2.imencode('.jpg', cv_img, [cv2.IMWRITE_JPEG_QUALITY, self._quality])
        if not ok:
            return None

        out = CompressedImage()
        out.header   = msg.header
        out.format   = 'jpeg'
        out.data     = buf.tobytes()
        return out

    def _cb_color(self, msg: Image):
        now = time.monotonic()
        if now - self._last_color < self._delay:
            return
        self._last_color = now
        out = self._compress(msg)
        if out:
            self._pub_color.publish(out)

    def _cb_yolo(self, msg: Image):
        now = time.monotonic()
        if now - self._last_yolo < self._delay:
            return
        self._last_yolo = now
        out = self._compress(msg)
        if out:
            self._pub_yolo.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImageRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
