#!/usr/bin/env python3
"""
camera_watchdog_node.py
Monitorea /depth/image_raw y /color/image_raw.
Si cualquiera deja de publicar más de timeout_sec segundos, mata y
reinicia el driver correspondiente en un hilo de fondo.
"""
import threading
import time
import subprocess

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraWatchdog(Node):
    def __init__(self):
        super().__init__('camera_watchdog')

        self.declare_parameter('timeout_sec',       10.0)
        self.declare_parameter('restart_delay_sec',  3.0)
        self.declare_parameter('check_period_sec',   5.0)
        self.declare_parameter('depth_topic',  '/depth/image_raw')
        self.declare_parameter('color_topic',  '/color/image_raw')
        self.declare_parameter('astra_serial', '18011010143')
        self.declare_parameter('video_device', '/dev/video2')

        self._timeout       = self.get_parameter('timeout_sec').value
        self._restart_delay = self.get_parameter('restart_delay_sec').value
        self._serial        = self.get_parameter('astra_serial').value
        self._video_dev     = self.get_parameter('video_device').value
        depth_topic         = self.get_parameter('depth_topic').value
        color_topic         = self.get_parameter('color_topic').value
        check_period        = self.get_parameter('check_period_sec').value

        now = self.get_clock().now()
        self._last_depth = now
        self._last_color = now
        self._lock       = threading.Lock()
        self._restarting = False

        self.create_subscription(Image, depth_topic, self._depth_cb, 10)
        self.create_subscription(Image, color_topic, self._color_cb, 10)
        self.create_timer(check_period, self._check)

        self.get_logger().info(
            f'[watchdog] Monitoreando cámaras  timeout={self._timeout}s  '
            f'check_period={check_period}s'
        )

    # ── callbacks ────────────────────────────────────────────────────────────

    def _depth_cb(self, _):
        self._last_depth = self.get_clock().now()

    def _color_cb(self, _):
        self._last_color = self.get_clock().now()

    # ── health check ─────────────────────────────────────────────────────────

    def _check(self):
        with self._lock:
            if self._restarting:
                return

        now        = self.get_clock().now()
        depth_age  = (now - self._last_depth).nanoseconds / 1e9
        color_age  = (now - self._last_color).nanoseconds / 1e9
        depth_dead = depth_age > self._timeout
        color_dead = color_age > self._timeout

        if not depth_dead and not color_dead:
            return

        self.get_logger().warn(
            f'[watchdog] Sin frames — depth: {depth_age:.1f}s  '
            f'color: {color_age:.1f}s — reiniciando drivers...'
        )
        threading.Thread(
            target=self._do_restart,
            args=(depth_dead, color_dead),
            daemon=True,
        ).start()

    # ── restart ──────────────────────────────────────────────────────────────

    def _do_restart(self, restart_depth: bool, restart_color: bool):
        with self._lock:
            self._restarting = True
        try:
            if restart_depth:
                subprocess.run(['pkill', '-f', 'astra_camera_node'], timeout=5)
                self.get_logger().info('[watchdog] astra_camera_node detenido')
            if restart_color:
                subprocess.run(['pkill', '-f', 'usb_cam_node'], timeout=5)
                self.get_logger().info('[watchdog] usb_cam_node detenido')

            time.sleep(self._restart_delay)

            if restart_depth:
                subprocess.Popen([
                    'ros2', 'run', 'astra_camera', 'astra_camera_node',
                    '--ros-args',
                    '-p', f'serial_number:={self._serial}',
                    '-p', 'use_uvc_camera:=false',
                    '-p', 'enable_color:=false',
                    '-p', 'enable_depth:=true',
                    '-p', 'enable_ir:=false',
                    '-p', 'depth_registration:=false',
                    '-p', 'depth_width:=640',
                    '-p', 'depth_height:=480',
                    '-p', 'depth_fps:=30',
                ])
                self.get_logger().info('[watchdog] astra_camera_node relanzado')

            if restart_color:
                subprocess.Popen([
                    'ros2', 'run', 'usb_cam', 'usb_cam_node_exe',
                    '--ros-args',
                    '-r', 'image_raw:=/color/image_raw',
                    '-r', 'camera_info:=/color/camera_info',
                    '-p', f'video_device:={self._video_dev}',
                    '-p', 'image_width:=640',
                    '-p', 'image_height:=480',
                    '-p', 'pixel_format:=yuyv',
                    '-p', 'framerate:=30.0',
                    '-p', 'camera_name:=astra_color',
                    '-p', 'camera_frame_id:=camera_color_optical_frame',
                    '-p', 'io_method:=mmap',
                ])
                self.get_logger().info('[watchdog] usb_cam_node relanzado')

            # Resetear timestamps para no re-disparar inmediatamente
            now = self.get_clock().now()
            self._last_depth = now
            self._last_color = now

        except Exception as e:
            self.get_logger().error(f'[watchdog] Error al reiniciar: {e}')
        finally:
            with self._lock:
                self._restarting = False


def main(args=None):
    rclpy.init(args=args)
    node = CameraWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
