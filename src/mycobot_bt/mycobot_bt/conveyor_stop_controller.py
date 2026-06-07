#!/usr/bin/env python3
"""
ConveyorStopController — parada por ROI

Cuando YOLO detecta un objeto de forma continua por confirm_sec (0.5 s),
espera a que el objeto entre en la zona de interés (/conveyor/object_in_roi)
y entonces manda STOP a la banda.
"""

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection2DArray


class ConveyorStopController(Node):

    _IDLE        = 'IDLE'
    _CONFIRMING  = 'CONFIRMING'
    _WAITING_ROI = 'WAITING_ROI'  # objeto confirmado, esperando que entre en ROI
    _STOPPING    = 'STOPPING'     # stop enviado, rearmando

    def __init__(self):
        super().__init__('conveyor_stop_controller')

        self.declare_parameter('confirm_sec',        0.5)   # segundos continuos para confirmar
        self.declare_parameter('max_gap_sec',        0.4)   # gap máximo tolerado en CONFIRMING
        self.declare_parameter('rearm_delay_sec',    8.0)   # espera tras STOP antes de rearmar
        self.declare_parameter('roi_timeout_sec',   30.0)   # timeout si el objeto nunca entra en ROI
        self.declare_parameter('target_class',       '')    # clase a agarrar; '' = cualquier clase

        self._confirm_sec  = self.get_parameter('confirm_sec').value
        self._max_gap      = self.get_parameter('max_gap_sec').value
        self._rearm_delay  = self.get_parameter('rearm_delay_sec').value
        self._roi_timeout  = self.get_parameter('roi_timeout_sec').value
        self._target_class = self.get_parameter('target_class').value.strip()

        self._state              = self._IDLE
        self._freq_out           = 0.0
        self._pre_stop_speed     = 20.0   # velocidad guardada antes del STOP
        self._first_seen_at      = 0.0
        self._last_seen_at       = 0.0
        self._roi_wait_start_at  = 0.0
        self._stop_sent_at       = 0.0
        self._object_in_roi      = False
        self._trigger_sent       = False
        self._telemetry_received = False

        self._cmd_pub     = self.create_publisher(String, '/cmd/dashboard_input',       10)
        self._debug_pub   = self.create_publisher(String, '/conveyor_stop_controller/debug', 10)
        self._trigger_pub = self.create_publisher(Bool,   '/bt/start_grasp',               10)
        self.create_subscription(String,           '/conveyor/telemetry',    self._cb_telemetry,   10)
        self.create_subscription(Detection2DArray, '/yolo/detections',       self._cb_detections,  10)
        self.create_subscription(Bool,             '/conveyor/object_in_roi', self._cb_roi,         10)
        self.create_subscription(String,           '/bt/target_class',        self._cb_target_class, 10)
        self.create_subscription(Bool,             '/bt/done',                self._cb_bt_done,      10)
        self.create_timer(0.05, self._tick)  # 20 Hz

        class_info = f'"{self._target_class}"' if self._target_class else 'cualquier clase'
        self.get_logger().info(
            f'ConveyorStopController listo — '
            f'confirm={self._confirm_sec:.1f} s  '
            f'roi_timeout={self._roi_timeout:.0f} s  '
            f'clase={class_info}'
        )

    # ------------------------------------------------------------------ #

    def _cb_roi(self, msg: Bool):
        self._object_in_roi = msg.data

    def _cb_telemetry(self, msg: String):
        try:
            self._freq_out = float(json.loads(msg.data).get('freq_out_hz', 0.0))
            self._telemetry_received = True
        except Exception:
            pass

    def _cb_detections(self, msg: Detection2DArray):
        if self._state in (self._WAITING_ROI, self._STOPPING):
            return

        # Verificar si alguna detección es de la clase objetivo
        if self._target_class:
            target = self._target_class.lower()
            found = any(
                d.results and target in d.results[0].hypothesis.class_id.lower()
                for d in msg.detections
            )
        else:
            found = len(msg.detections) > 0

        if not found:
            self._target_class_seen = False
            return

        self._target_class_seen = True
        now = time.monotonic()
        self._last_seen_at = now

        if self._state == self._IDLE:
            self._first_seen_at = now
            self._state = self._CONFIRMING
            label = self._target_class or 'objeto'
            self.get_logger().info(f'"{label}" detectado → CONFIRMING')

    # ------------------------------------------------------------------ #

    def _tick(self):
        now = time.monotonic()

        if self._state == self._IDLE:
            return

        # ── CONFIRMING ────────────────────────────────────────────────────
        if self._state == self._CONFIRMING:
            if now - self._last_seen_at > self._max_gap:
                self._reset('Detección inestable → IDLE')
                return
            if now - self._first_seen_at >= self._confirm_sec:
                self._roi_wait_start_at = now
                self._state = self._WAITING_ROI
                self.get_logger().info(
                    f'Objeto confirmado ({self._confirm_sec:.1f} s) — esperando ROI...'
                )
            return

        # ── WAITING_ROI ───────────────────────────────────────────────────
        if self._state == self._WAITING_ROI:
            if self._object_in_roi:
                self._send_stop()
                return
            if now - self._roi_wait_start_at > self._roi_timeout:
                self._reset(f'Timeout {self._roi_timeout:.0f} s sin entrar en ROI → IDLE')
            return

        # ── STOPPING ──────────────────────────────────────────────────────
        if self._state == self._STOPPING:
            if not self._trigger_sent and self._freq_out < 1.0 and self._object_in_roi:
                trig = Bool()
                trig.data = True
                self._trigger_pub.publish(trig)
                self._trigger_sent = True
                self.get_logger().info('Banda parada + objeto en ROI → BT disparado (/bt/start_grasp)')
            if now - self._stop_sent_at > self._rearm_delay:
                self._reset('Rearmado → esperando próximo objeto')
            return

    # ------------------------------------------------------------------ #

    def _send_stop(self):
        if self._freq_out > 0.0:
            self._pre_stop_speed = self._freq_out
        msg      = String()
        msg.data = json.dumps({'action': 'stop', 'source': 'ros_local'}, separators=(',', ':'))
        self._cmd_pub.publish(msg)
        dbg = String(); dbg.data = f'STOP sent at freq={self._freq_out:.1f} Hz'
        self._debug_pub.publish(dbg)
        self._state        = self._STOPPING
        self._stop_sent_at = time.monotonic()
        self.get_logger().info(f'STOP enviado — freq={self._freq_out:.1f} Hz')

    def _cb_bt_done(self, msg: Bool):
        if not msg.data:
            return
        cmd = json.dumps({
            'action':   'forward',
            'speed_hz': self._pre_stop_speed,
            'hz':       self._pre_stop_speed,
        }, separators=(',', ':'))
        fwd = String()
        fwd.data = cmd
        self._cmd_pub.publish(fwd)
        self.get_logger().info(f'[bt/done] reanudando banda → forward @ {self._pre_stop_speed:.1f} Hz')

    def _cb_target_class(self, msg: String):
        nuevo = msg.data.strip()
        if nuevo != self._target_class:
            self._target_class = nuevo
            self.get_logger().info(f'[target_class] actualizado → "{self._target_class}"')
            self._reset('target_class cambió — reiniciando detección')

    def _reset(self, reason: str = ''):
        self._state             = self._IDLE
        self._first_seen_at     = 0.0
        self._last_seen_at      = 0.0
        self._roi_wait_start_at = 0.0
        self._trigger_sent      = False
        if reason:
            self.get_logger().info(reason)


def main(args=None):
    rclpy.init(args=args)
    node = ConveyorStopController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
