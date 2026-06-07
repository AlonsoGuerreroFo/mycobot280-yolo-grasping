#!/usr/bin/env python3
"""
conveyor_roi_node.py — ROI monitor para banda transportadora.

Subscribes:
  /yolo/detections        — vision_msgs/Detection2DArray
  /color/image_raw        — sensor_msgs/Image (para overlay de debug)

Publishes:
  /conveyor/object_in_roi — std_msgs/Bool  (True = objeto estable en ROI)
  /conveyor/debug/image   — sensor_msgs/Image

Parameters:
  roi_x, roi_y            — esquina superior-izquierda de la ROI (píxeles)
  roi_w, roi_h            — ancho y alto de la ROI (píxeles)
  stability_frames        — frames consecutivos requeridos para confirmar (default 10)
  target_class            — nombre de clase YOLO a filtrar (vacío = cualquier clase)
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray

from cv_bridge import CvBridge
import cv2


class ConveyorRoiNode(Node):
    def __init__(self):
        super().__init__('conveyor_roi_node')

        # ── Parámetros ───────────────────────────────────────────────────────
        self.declare_parameter('roi_x',            220)
        self.declare_parameter('roi_y',            160)
        self.declare_parameter('roi_w',            200)
        self.declare_parameter('roi_h',            160)
        self.declare_parameter('stability_frames',  10)
        self.declare_parameter('target_class',       '')

        self.roi_x            = self.get_parameter('roi_x').value
        self.roi_y            = self.get_parameter('roi_y').value
        self.roi_w            = self.get_parameter('roi_w').value
        self.roi_h            = self.get_parameter('roi_h').value
        self.stability_frames = self.get_parameter('stability_frames').value
        self.target_class     = self.get_parameter('target_class').value

        # ── Estado interno ───────────────────────────────────────────────────
        self._counter      = 0       # frames consecutivos con objeto en ROI
        self._movimiento   = True    # True = esperando objeto, False = objeto estable
        self._latest_image = None
        self._bridge       = CvBridge()

        # ── Subscripciones ───────────────────────────────────────────────────
        self.create_subscription(
            Detection2DArray, '/yolo/detections', self._det_cb, 10)
        self.create_subscription(
            Image, '/color/image_raw', self._img_cb, 10)

        # ── Publicadores ─────────────────────────────────────────────────────
        self._pub_roi   = self.create_publisher(Bool,  '/conveyor/object_in_roi', 10)
        self._pub_debug = self.create_publisher(Image, '/conveyor/debug/image',   10)

        cv2.namedWindow('Conveyor ROI', cv2.WINDOW_NORMAL)

        self.get_logger().info(
            f'[roi] Nodo iniciado | ROI: ({self.roi_x},{self.roi_y}) '
            f'{self.roi_w}x{self.roi_h}px | '
            f'stability={self.stability_frames} frames | '
            f'clase={"cualquiera" if not self.target_class else self.target_class}'
        )

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _img_cb(self, msg: Image):
        self._latest_image = msg

    def _det_cb(self, msg: Detection2DArray):
        x1 = self.roi_x
        y1 = self.roi_y
        x2 = self.roi_x + self.roi_w
        y2 = self.roi_y + self.roi_h

        # Buscar si alguna detección tiene su centro dentro de la ROI
        in_roi = False
        for det in msg.detections:
            if self.target_class and det.results:
                if det.results[0].hypothesis.class_id != self.target_class:
                    continue

            cx = det.bbox.center.position.x
            cy = det.bbox.center.position.y

            if x1 <= cx <= x2 and y1 <= cy <= y2:
                in_roi = True
                break

        # Estabilidad temporal (opción C)
        if in_roi:
            self._counter = min(self._counter + 1, self.stability_frames)
        else:
            self._counter = 0

        stable     = self._counter >= self.stability_frames
        movimiento = not stable   # False = objeto estable en ROI

        if movimiento != self._movimiento:
            self._movimiento = movimiento
            if not movimiento:
                self.get_logger().info('[roi] Objeto estable en ROI → movimiento=False')
            else:
                self.get_logger().info('[roi] ROI vacía → movimiento=True')

        out = Bool()
        out.data = stable   # True = objeto en ROI (movimiento=False)
        self._pub_roi.publish(out)

        self._publish_debug(x1, y1, x2, y2, msg)

    # ── Debug visual ──────────────────────────────────────────────────────────

    def _publish_debug(self, x1, y1, x2, y2, det_msg: Detection2DArray):
        if self._latest_image is None:
            return

        try:
            img = self._bridge.imgmsg_to_cv2(self._latest_image, 'bgr8').copy()
        except Exception as e:
            self.get_logger().warn(f'[roi] cv_bridge: {e}')
            return

        # Color del rectángulo: verde = estable, naranja = esperando
        color = (0, 200, 0) if not self._movimiento else (0, 140, 255)

        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)

        label = f"movimiento={'True' if self._movimiento else 'False'}  [{self._counter}/{self.stability_frames}]"
        cv2.putText(img, label, (x1, max(y1 - 8, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        # Marcar centros de detecciones que estén en ROI
        for det in det_msg.detections:
            cx = int(det.bbox.center.position.x)
            cy = int(det.bbox.center.position.y)
            if x1 <= cx <= x2 and y1 <= cy <= y2:
                cv2.circle(img, (cx, cy), 6, (0, 255, 255), -1)

        cv2.imshow('Conveyor ROI', img)
        cv2.waitKey(1)

        debug_msg = self._bridge.cv2_to_imgmsg(img, 'bgr8')
        debug_msg.header = self._latest_image.header
        self._pub_debug.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ConveyorRoiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
