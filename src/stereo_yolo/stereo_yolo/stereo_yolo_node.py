#!/usr/bin/env python3
"""
stereo_yolo_node.py — YOLO + depth 3D localisation for Orbbec Astra Pro.

Subscribes (synced):
  /color/image_raw    — RGB from usb_cam
  /depth/image_raw    — depth from astra_camera (uint16 mm)
  /depth/camera_info  — intrinsics (fx, fy, cx, cy)

Publishes:
  /yolo/detections    — vision_msgs/Detection2DArray (2D bboxes + class)
  /yolo/poses         — geometry_msgs/PoseArray (3D centroids, depth frame)
  /yolo/debug/image   — annotated RGB with bboxes and depth labels

TF frames:
  yolo_<class>_<i>  as child of the depth camera frame
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

import message_filters
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose, BoundingBox2D
from geometry_msgs.msg import PoseArray, Pose, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration as _Duration

from cv_bridge import CvBridge
import colorsys as _colorsys
from ultralytics import YOLO
import cv2
import numpy as np
import tf2_ros
import time as _time
import threading
import queue as _queue

# YOLOE importado lazy para no fallar si no está instalado
try:
    from ultralytics import YOLOE as _YOLOE_CLS
    _YOLOE_AVAILABLE = True
except ImportError:
    _YOLOE_AVAILABLE = False


class AstraYoloNode(Node):
    def __init__(self):
        super().__init__('stereo_yolo_node')

        # ── Parameters ──────────────────────────────────────────────────────
        self.declare_parameter('color_topic',      '/color/image_raw')
        self.declare_parameter('depth_topic',      '/depth/image_raw')
        self.declare_parameter('depth_info_topic', '/depth/camera_info')
        self.declare_parameter('model_path',       '/home/alonso/robotec_ws/yolo11n-seg.pt')
        self.declare_parameter('confidence',       0.35)
        self.declare_parameter('sync_slop',        0.1)
        self.declare_parameter('min_depth',        0.3)
        self.declare_parameter('max_depth',        4.0)
        self.declare_parameter('target_classes', [-1])  # -1 = todas las clases
        self.declare_parameter('vocab_classes',  '')    # '' = modo YOLO11; 'fork,apple' = modo YOLOE
        self.declare_parameter('device',  'auto')       # 'auto' | 'cuda' | 'cpu'
        self.declare_parameter('half',    True)         # FP16 en GPU
        self.declare_parameter('imgsz',   640)          # 320 = más rápido, 640 = más preciso

        color_topic      = self.get_parameter('color_topic').value
        depth_topic      = self.get_parameter('depth_topic').value
        depth_info_topic = self.get_parameter('depth_info_topic').value
        model_path       = self.get_parameter('model_path').value
        self.confidence  = self.get_parameter('confidence').value
        sync_slop        = self.get_parameter('sync_slop').value
        self.min_depth   = self.get_parameter('min_depth').value
        self.max_depth   = self.get_parameter('max_depth').value
        target_classes   = self.get_parameter('target_classes').value
        filtered         = [c for c in target_classes if c >= 0]
        self._classes    = filtered if filtered else None

        vocab_str             = self.get_parameter('vocab_classes').value.strip()
        self._vocab_classes   = [c.strip() for c in vocab_str.split(',') if c.strip()]
        self._use_yoloe       = bool(self._vocab_classes)
        if self._use_yoloe:
            self._classes = None  # YOLOE filtra por vocab, no por IDs COCO

        import torch as _torch
        _device_param = self.get_parameter('device').value
        if _device_param == 'auto':
            self._device = 'cuda' if _torch.cuda.is_available() else 'cpu'
        else:
            self._device = _device_param
        self._half  = self.get_parameter('half').value and self._device == 'cuda'
        self._imgsz = self.get_parameter('imgsz').value

        # ── Modelo ───────────────────────────────────────────────────────────
        self.get_logger().info(f'[yolo] Loading model: {model_path}  device={self._device}  half={self._half}  imgsz={self._imgsz}')
        if self._use_yoloe:
            if not _YOLOE_AVAILABLE:
                raise RuntimeError('vocab_classes requiere YOLOE pero no está instalado: pip install ultralytics')
            self.model = _YOLOE_CLS(model_path)
            text_pe = self.model.get_text_pe(self._vocab_classes)
            self.model.set_classes(self._vocab_classes, text_pe)
            self.class_names = {i: name for i, name in enumerate(self._vocab_classes)}
            self.get_logger().info(f'[yolo] Modo YOLOE — vocab: {self._vocab_classes}')
        else:
            self.model       = YOLO(model_path)
            self.class_names = self.model.names
            self.get_logger().info('[yolo] Modo YOLO11 estándar')

        self.model.fuse()
        # Warmup: compila kernels CUDA antes de que llegue el primer frame real
        import numpy as _np
        _dummy = _np.zeros((480, 640, 3), dtype=_np.uint8)
        self.model(_dummy, device=self._device, half=self._half,
                   imgsz=self._imgsz, verbose=False)
        self.get_logger().info(f'[yolo] Warmup completado en {self._device}')

        # ── Camera intrinsics (filled from CameraInfo) ───────────────────
        self.fx = self.fy = self.cx = self.cy = None
        self.depth_frame_id = 'camera_depth_optical_frame'

        # ── Bridge & TF ──────────────────────────────────────────────────
        self.bridge         = CvBridge()
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # ── Latest annotated frame (written by callback, read by display timer) ──
        self._latest_frame    = None
        self._last_frame_time = None          # None = nunca recibido
        self._node_start      = _time.monotonic()
        # ── Caché de grids UV (se regeneran solo si cambia la resolución) ──
        self._uv_cache_shape  = None          # (H, W) del último cálculo
        self._u_grid          = None
        self._v_grid          = None
        # ── Worker thread de inferencia (desacopla ROS executor de GPU) ──
        self._infer_queue  = _queue.Queue(maxsize=1)
        self._infer_thread = threading.Thread(
            target=self._inference_worker, daemon=True)
        self._infer_thread.start()

        # ── Publishers ───────────────────────────────────────────────────
        self.det_pub    = self.create_publisher(Detection2DArray, '/yolo/detections',   10)
        self.pose_pub   = self.create_publisher(PoseArray,        '/yolo/poses',        10)
        self.dbg_pub    = self.create_publisher(Image,            '/yolo/debug/image',  10)
        self.marker_pub = self.create_publisher(MarkerArray,      '/yolo/markers',      10)

        # ── CameraInfo subscriber ────────────────────────────────────────
        self.create_subscription(CameraInfo, depth_info_topic, self._info_cb, 10)

        # ── Synchronised color + depth ───────────────────────────────────
        # Use RELIABLE to match what astra_camera and usb_cam publish
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        color_sub = message_filters.Subscriber(self, Image, color_topic, qos_profile=qos)
        depth_sub = message_filters.Subscriber(self, Image, depth_topic, qos_profile=qos)
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [color_sub, depth_sub], queue_size=10, slop=sync_slop)
        self._sync.registerCallback(self._frame_cb)

        # ── Display timer (main-thread safe) ────────────────────────────
        cv2.namedWindow('YOLO | Astra', cv2.WINDOW_NORMAL)
        self.create_timer(1.0 / 30.0, self._display)
        # ── Watchdog: avisa si no llegan frames ──────────────────────────
        self.create_timer(8.0, self._frame_watchdog)

        if self._use_yoloe:
            classes_str = ', '.join(self._vocab_classes)
        elif self._classes:
            classes_str = ', '.join(f'{i}={self.class_names[i]}' for i in self._classes)
        else:
            classes_str = 'todas'
        self.get_logger().info(
            f'[yolo] Ready\n'
            f'  color: {color_topic}\n'
            f'  depth: {depth_topic}\n'
            f'  model: {model_path}\n'
            f'  conf : {self.confidence}  depth: [{self.min_depth}, {self.max_depth}] m\n'
            f'  clases filtradas: {classes_str}'
        )

    # ── Camera info ──────────────────────────────────────────────────────────
    def _info_cb(self, msg: CameraInfo):
        if self.fx is not None:
            return
        K = msg.k   # row-major 3x3
        self.fx = K[0]
        self.fy = K[4]
        self.cx = K[2]
        self.cy = K[5]
        if msg.header.frame_id:
            self.depth_frame_id = msg.header.frame_id
        self.get_logger().info(
            f'[yolo] Intrinsics: fx={self.fx:.1f} fy={self.fy:.1f} '
            f'cx={self.cx:.1f} cy={self.cy:.1f} | frame: {self.depth_frame_id}'
        )

    # ── Watchdog de frames ───────────────────────────────────────────────────
    def _frame_watchdog(self):
        if self._last_frame_time is None:
            elapsed = _time.monotonic() - self._node_start
            if elapsed > 15.0:
                self.get_logger().warn(
                    f'[yolo] Sin frames después de {elapsed:.0f}s — '
                    f'¿camera_watchdog_node activo? Revisa /depth/image_raw y /color/image_raw'
                )
        else:
            elapsed = _time.monotonic() - self._last_frame_time
            if elapsed > 10.0:
                self.get_logger().warn(
                    f'[yolo] Sin frames desde hace {elapsed:.0f}s — '
                    f'el watchdog debería reiniciar las cámaras'
                )

    # ── ROS callback: solo cv_bridge + encolar (no bloquea el executor) ─────
    def _frame_cb(self, color_msg: Image, depth_msg: Image):
        now = _time.monotonic()
        self._last_frame_time = now
        # Diagnóstico: loguea FPS del sync cada 30 llamadas
        self._sync_count = getattr(self, '_sync_count', 0) + 1
        self._sync_t0    = getattr(self, '_sync_t0',    now)
        if self._sync_count % 30 == 0:
            elapsed = now - self._sync_t0
            fps = 30.0 / elapsed if elapsed > 0 else 0.0
            self.get_logger().info(f'[yolo] sync_cb fps={fps:.1f}  count={self._sync_count}')
            self._sync_t0 = now
        try:
            color_bgr = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
            depth_raw = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'[yolo] cv_bridge error: {e}')
            return
        # Reemplazar frame anterior si el worker no lo procesó aún (siempre el más reciente)
        while not self._infer_queue.empty():
            try:
                self._infer_queue.get_nowait()
            except _queue.Empty:
                break
        self._infer_queue.put_nowait((color_msg, depth_msg, color_bgr, depth_raw))

    # ── Worker thread: inferencia GPU, depth, publicaciones ──────────────────
    def _inference_worker(self):
        while True:
            item = self._infer_queue.get()
            if item is None:
                break
            try:
                self._process_frame(*item)
            except Exception as e:
                self.get_logger().error(f'[yolo] Error en worker: {e}')

    def _process_frame(self, color_msg: Image, depth_msg: Image,
                       color_bgr, depth_raw):
        _t0 = _time.perf_counter()
        H, W = color_bgr.shape[:2]

        # ── Depth / XYZ arrays ───────────────────────────────────────────
        depth_ok = self.fx is not None
        Z = X = Y = None
        if depth_ok:
            Z = depth_raw.astype(np.float32) / 1000.0 if depth_raw.dtype == np.uint16 \
                else depth_raw.astype(np.float32)
            if Z.shape != (H, W):
                Z = cv2.resize(Z, (W, H), interpolation=cv2.INTER_NEAREST)
            Z[~np.isfinite(Z) | (Z <= 0)] = np.nan
            Z[(Z < self.min_depth) | (Z > self.max_depth)] = np.nan
            if self._uv_cache_shape != (H, W):
                self._u_grid = np.tile(np.arange(W), (H, 1)).astype(np.float32)
                self._v_grid = np.tile(np.arange(H).reshape(-1, 1), (1, W)).astype(np.float32)
                self._uv_cache_shape = (H, W)
            X = (self._u_grid - self.cx) * Z / self.fx
            Y = (self._v_grid - self.cy) * Z / self.fy

        _t_depth = _time.perf_counter()
        # ── Inferencia ───────────────────────────────────────────────────
        results = self.model(
            color_bgr,
            conf=self.confidence,
            verbose=False,
            device=self._device,
            half=self._half,
            imgsz=self._imgsz,
            classes=None if self._use_yoloe else self._classes,
        )
        _t_infer = _time.perf_counter()
        result = results[0]
        boxes  = result.boxes
        masks  = result.masks

        det_array         = Detection2DArray()
        det_array.header  = color_msg.header
        pose_array        = PoseArray()
        pose_array.header = color_msg.header
        pose_array.header.frame_id = self.depth_frame_id
        now = self.get_clock().now().to_msg()

        marker_array = MarkerArray()
        _delete_all = Marker()
        _delete_all.action = Marker.DELETEALL
        _delete_all.header.stamp = now
        _delete_all.header.frame_id = self.depth_frame_id
        marker_array.markers.append(_delete_all)
        _marker_lifetime = _Duration(sec=0, nanosec=600_000_000)  # 0.6s auto-expire

        # ── Una sola llamada a result.plot() ─────────────────────────────
        annotated = result.plot()
        _t_plot = _time.perf_counter()

        if boxes is not None and len(boxes) > 0:
            boxes_xyxy = boxes.xyxy.cpu().numpy()
            class_ids  = boxes.cls.cpu().numpy().astype(int)
            confs      = boxes.conf.cpu().numpy()

            mask_array = None
            if masks is not None and masks.data is not None:
                m = masks.data.cpu().numpy()
                if m.shape[1] != H or m.shape[2] != W:
                    mask_array = np.stack([
                        cv2.resize(m[k], (W, H), interpolation=cv2.INTER_LINEAR)
                        for k in range(m.shape[0])
                    ])
                else:
                    mask_array = m

            for i, (box, cls_id, conf) in enumerate(zip(boxes_xyxy, class_ids, confs)):
                x1i = max(0, min(W - 1, int(box[0])))
                x2i = max(0, min(W - 1, int(box[2])))
                y1i = max(0, min(H - 1, int(box[1])))
                y2i = max(0, min(H - 1, int(box[3])))

                det  = Detection2D()
                det.header = color_msg.header
                bbox = BoundingBox2D()
                bbox.center.position.x = float((x1i + x2i) / 2.0)
                bbox.center.position.y = float((y1i + y2i) / 2.0)
                bbox.size_x = float(x2i - x1i)
                bbox.size_y = float(y2i - y1i)
                det.bbox = bbox
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = self.class_names.get(cls_id, str(cls_id))
                hyp.hypothesis.score    = float(conf)
                det.results = [hyp]
                det_array.detections.append(det)

                pose = Pose()
                pose.orientation.w = 1.0
                if depth_ok and Z is not None:
                    region_mask = (mask_array[i][y1i:y2i, x1i:x2i] > 0.5
                                   if mask_array is not None and i < mask_array.shape[0]
                                   else np.ones((y2i - y1i, x2i - x1i), dtype=bool))
                    good = region_mask & np.isfinite(Z[y1i:y2i, x1i:x2i])
                    if np.any(good):
                        pz = float(np.nanmedian(Z[y1i:y2i, x1i:x2i][good]))
                        px = float(np.nanmedian(X[y1i:y2i, x1i:x2i][good]))
                        py = float(np.nanmedian(Y[y1i:y2i, x1i:x2i][good]))
                        if np.isfinite(pz):
                            pose.position.x = px
                            pose.position.y = py
                            pose.position.z = pz
                            t = TransformStamped()
                            t.header.stamp    = now
                            t.header.frame_id = self.depth_frame_id
                            t.child_frame_id  = f'yolo_{self.class_names.get(cls_id, f"obj{cls_id}")}_{i}'
                            t.transform.translation.x = px
                            t.transform.translation.y = py
                            t.transform.translation.z = pz
                            t.transform.rotation.w    = 1.0
                            self.tf_broadcaster.sendTransform(t)

                            # ── Cube marker ──────────────────────────────
                            _mid = i * 2
                            _class_name = self.class_names.get(cls_id, f'obj{cls_id}')
                            _h = (cls_id * 0.618033988749895) % 1.0
                            _r, _g, _b = _colorsys.hsv_to_rgb(_h, 0.85, 0.90)
                            cube_m = Marker()
                            cube_m.header.stamp    = now
                            cube_m.header.frame_id = self.depth_frame_id
                            cube_m.ns     = 'yolo_cubes'
                            cube_m.id     = _mid
                            cube_m.type   = Marker.CUBE
                            cube_m.action = Marker.ADD
                            cube_m.pose.position.x  = px
                            cube_m.pose.position.y  = py
                            cube_m.pose.position.z  = pz
                            cube_m.pose.orientation.w = 1.0
                            cube_m.scale.x = cube_m.scale.y = cube_m.scale.z = 0.06
                            cube_m.color.r = _r
                            cube_m.color.g = _g
                            cube_m.color.b = _b
                            cube_m.color.a = 0.55
                            cube_m.lifetime = _marker_lifetime
                            marker_array.markers.append(cube_m)

                            # ── Text label (clase + confianza) ────────────
                            text_m = Marker()
                            text_m.header.stamp    = now
                            text_m.header.frame_id = self.depth_frame_id
                            text_m.ns     = 'yolo_labels'
                            text_m.id     = _mid + 1
                            text_m.type   = Marker.TEXT_VIEW_FACING
                            text_m.action = Marker.ADD
                            text_m.pose.position.x  = px
                            text_m.pose.position.y  = py - 0.07  # arriba en optical frame
                            text_m.pose.position.z  = pz
                            text_m.pose.orientation.w = 1.0
                            text_m.scale.z  = 0.04
                            text_m.color.r  = text_m.color.g = text_m.color.b = 1.0
                            text_m.color.a  = 1.0
                            text_m.text     = f'{_class_name} {conf:.2f}'
                            text_m.lifetime = _marker_lifetime
                            marker_array.markers.append(text_m)

                            lpt = (x1i + 4, y2i - 6)
                            cv2.putText(annotated, f'{pz:.2f}m', lpt,
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                                        (0, 0, 0), 3, cv2.LINE_AA)
                            cv2.putText(annotated, f'{pz:.2f}m', lpt,
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                                        (0, 255, 200), 2, cv2.LINE_AA)
                pose_array.poses.append(pose)

        self.det_pub.publish(det_array)
        self.pose_pub.publish(pose_array)
        self.marker_pub.publish(marker_array)
        self._latest_frame = annotated

        dbg_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        dbg_msg.header = color_msg.header
        self.dbg_pub.publish(dbg_msg)
        _t_end = _time.perf_counter()

        n = len(det_array.detections)
        self.get_logger().info(
            f'[yolo] timing  depth={(_t_depth-_t0)*1000:.1f}ms  '
            f'infer={(_t_infer-_t_depth)*1000:.1f}ms  '
            f'plot={(_t_plot-_t_infer)*1000:.1f}ms  '
            f'post={(_t_end-_t_plot)*1000:.1f}ms  '
            f'total={(_t_end-_t0)*1000:.1f}ms  '
            f'det={n}'
        )

    # ── Display timer (runs in executor thread — safe for OpenCV GUI) ────────
    def _display(self):
        if self._latest_frame is not None:
            cv2.imshow('YOLO | Astra', self._latest_frame)
        else:
            placeholder = np.zeros((480, 640, 3), dtype=np.uint8)
            elapsed = _time.monotonic() - self._node_start
            cv2.putText(placeholder, 'ESPERANDO CAMARA...',
                        (90, 210), cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (0, 200, 255), 2, cv2.LINE_AA)
            cv2.putText(placeholder, f'Tiempo sin signal: {elapsed:.0f}s',
                        (130, 260), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (150, 150, 150), 1, cv2.LINE_AA)
            cv2.putText(placeholder, 'Revisa /depth/image_raw  /color/image_raw',
                        (60, 300), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (100, 100, 100), 1, cv2.LINE_AA)
            cv2.imshow('YOLO | Astra', placeholder)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            cv2.destroyAllWindows()
            raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    node = AstraYoloNode()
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
