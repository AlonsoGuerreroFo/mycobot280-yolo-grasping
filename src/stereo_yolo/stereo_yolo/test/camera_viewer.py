#!/usr/bin/env python3
"""
camera_viewer.py  —  Muestra en vivo las imágenes de color y profundidad de la Astra Pro.

Ventanas:
  "Astra | Color"  — imagen RGB con FPS real en pantalla
  "Astra | Depth"  — profundidad en falso color JET, rango 0–4 m

Cierra todo con Q o Escape.
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np


DEPTH_MAX_M = 4.0


class CameraViewer(Node):
    def __init__(self):
        super().__init__('camera_viewer')

        self.declare_parameter('color_topic', '/color/image_raw')
        self.declare_parameter('depth_topic', '/depth/image_raw')

        color_topic = self.get_parameter('color_topic').value
        depth_topic = self.get_parameter('depth_topic').value

        self.bridge = CvBridge()
        self.latest_color = None
        self.latest_depth = None

        # Contadores de FPS
        self._color_times: list[float] = []
        self._depth_times: list[float] = []

        qos = QoSProfile(
            depth=2,                                   # cola pequeña → siempre el frame más reciente
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(Image, color_topic, self._color_cb, qos)
        self.create_subscription(Image, depth_topic, self._depth_cb, qos)

        self.create_timer(1.0 / 30.0, self._display)

        cv2.namedWindow('Astra | Color', cv2.WINDOW_NORMAL)
        cv2.namedWindow('Astra | Depth', cv2.WINDOW_NORMAL)

        self.get_logger().info(
            f'[camera_viewer] Listo | color: {color_topic} | depth: {depth_topic}\n'
            f'  Presiona Q o Escape para salir.'
        )

    # ── Callbacks ──────────────────────────────────────────────────────────
    def _color_cb(self, msg: Image):
        try:
            self.latest_color = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self._tick(self._color_times)
        except Exception as e:
            self.get_logger().warn(f'color cv_bridge: {e}')

    def _depth_cb(self, msg: Image):
        try:
            raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if raw.dtype == np.uint16:
                self.latest_depth = raw.astype(np.float32) / 1000.0
            else:
                self.latest_depth = raw.astype(np.float32)
            self._tick(self._depth_times)
        except Exception as e:
            self.get_logger().warn(f'depth cv_bridge: {e}')

    # ── Helpers ────────────────────────────────────────────────────────────
    @staticmethod
    def _tick(buf: list[float], window: float = 2.0):
        now = time.monotonic()
        buf.append(now)
        while buf and now - buf[0] > window:
            buf.pop(0)

    @staticmethod
    def _fps(buf: list[float], window: float = 2.0) -> float:
        if len(buf) < 2:
            return 0.0
        return (len(buf) - 1) / min(window, buf[-1] - buf[0] + 1e-9)

    @staticmethod
    def _overlay_fps(img: np.ndarray, fps: float, label: str) -> np.ndarray:
        out = img.copy()
        text = f'{label}  {fps:.1f} fps'
        cv2.putText(out, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (0, 255, 100), 2, cv2.LINE_AA)
        return out

    # ── Display timer ──────────────────────────────────────────────────────
    def _display(self):
        if self.latest_color is not None:
            fps_c = self._fps(self._color_times)
            frame = self._overlay_fps(self.latest_color, fps_c, 'Color')
            cv2.imshow('Astra | Color', frame)

        if self.latest_depth is not None:
            fps_d = self._fps(self._depth_times)
            norm    = np.clip(self.latest_depth / DEPTH_MAX_M, 0.0, 1.0)
            colored = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_JET)
            colored[self.latest_depth == 0] = 0
            colored = self._overlay_fps(colored, fps_d, 'Depth')
            cv2.imshow('Astra | Depth', colored)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            cv2.destroyAllWindows()
            raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    node = CameraViewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
