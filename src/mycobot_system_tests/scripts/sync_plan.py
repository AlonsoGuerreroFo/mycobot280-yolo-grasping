#!/usr/bin/env python3
import os
import time
import math
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32

import pymycobot
from packaging import version

MIN_REQUIRE_VERSION = '3.6.1'
current_version = pymycobot.__version__
if version.parse(current_version) < version.parse(MIN_REQUIRE_VERSION):
    raise RuntimeError(
        f'pymycobot >= {MIN_REQUIRE_VERSION} requerido. Version actual: {current_version}. '
        f'Ejecuta: pip install --upgrade pymycobot'
    )
from pymycobot import MyCobot280

RECONNECT_DELAY = 3.0   # segundos entre intentos de reconexión
SERIAL_TIMEOUT  = 5.0   # segundos sin respuesta antes de reconectar


class SyncPlan(Node):
    def __init__(self):
        super().__init__('sync_plan')

        self.joint_order = [
            'link1_to_link2',
            'link2_to_link3',
            'link3_to_link4',
            'link4_to_link5',
            'link5_to_link6',
            'link6_to_link6_flange',
        ]

        self._port = self._detect_port()
        self.mc = None
        self._mc_lock = threading.Lock()
        self._last_ok = time.time()
        self._draining = False   # True mientras reconecta: descarta mensajes en cola
        self._connect()

        self.create_subscription(JointState, 'joint_states', self.joint_states_callback, 10)
        self.create_subscription(Int32, '/gripper_cmd',   self._gripper_cmd_cb,   10)
        self.create_subscription(Int32, '/reset_joint6',  self._reset_joint6_cb,  10)

        # Watchdog: reconecta si el robot no responde en SERIAL_TIMEOUT segundos
        self.create_timer(2.0, self._watchdog_cb)

        self.get_logger().info('sync_plan listo. Escuchando /joint_states, /gripper_cmd y /reset_joint6...')

    # ------------------------------------------------------------------ #

    def _detect_port(self) -> str:
        port_acm = os.popen('ls /dev/ttyACM* 2>/dev/null').readline().strip()
        port_usb = os.popen('ls /dev/ttyUSB* 2>/dev/null').readline().strip()
        port = port_acm if port_acm else port_usb
        if not port:
            raise RuntimeError('No se encontró el robot en /dev/ttyACM* ni /dev/ttyUSB*.')
        return port

    def _connect(self):
        """Abre la conexión serial y configura fresh_mode. Reintenta hasta lograrlo."""
        while rclpy.ok():
            try:
                self.get_logger().info(f'Conectando al robot en {self._port} @ 115200...')
                mc = MyCobot280(self._port, 115200)
                time.sleep(0.1)
                if mc.get_fresh_mode() == 0:
                    mc.set_fresh_mode(1)
                    time.sleep(0.05)
                try:
                    mc.init_gripper(1, 50, 1)
                    time.sleep(1.0)
                except Exception as e:
                    self.get_logger().warn(f'init_gripper falló (continuando): {e}')
                with self._mc_lock:
                    self.mc = mc
                self._last_ok = time.time()
                self.get_logger().info('Robot conectado.')
                return
            except Exception as e:
                self.get_logger().error(f'Error de conexión: {e} — reintentando en {RECONNECT_DELAY}s')
                time.sleep(RECONNECT_DELAY)

    def _reconnect(self):
        """Cierra la conexión actual y vuelve a conectar en un hilo daemon.
        Durante la reconexión activa _draining para descartar mensajes en cola."""
        self.get_logger().warn('Reconectando al robot — descartando movimientos pendientes...')
        self._draining = True
        with self._mc_lock:
            try:
                if self.mc:
                    self.mc._serial_port.close()
            except Exception:
                pass
            self.mc = None
        t = threading.Thread(target=self._connect_and_resume, daemon=True)
        t.start()

    def _connect_and_resume(self):
        """Reconecta y espera 1s extra antes de aceptar nuevos comandos."""
        self._connect()
        time.sleep(1.0)   # deja que la cola de mensajes acumulados expire
        self._draining = False
        self.get_logger().info('Robot reconectado — aceptando nuevos movimientos.')

    def _watchdog_cb(self):
        if time.time() - self._last_ok > SERIAL_TIMEOUT:
            self.get_logger().error(
                f'Sin respuesta del robot por {SERIAL_TIMEOUT}s — reconectando'
            )
            self._reconnect()

    # ------------------------------------------------------------------ #

    def _reset_joint6_cb(self, msg: Int32):
        try:
            with self._mc_lock:
                if self.mc is None:
                    return
                angles = self.mc.get_angles()
            if angles and len(angles) == 6:
                angles[5] = 0.0
                with self._mc_lock:
                    self.mc.send_angles(angles, 35)
                self._last_ok = time.time()
                self.get_logger().info(f'reset_joint6 → {angles}')
            else:
                self.get_logger().warn('reset_joint6: no se pudieron leer ángulos')
        except Exception as e:
            self.get_logger().warn(f'reset_joint6 falló: {e}')
            self._reconnect()

    def _gripper_cmd_cb(self, msg: Int32):
        value = max(0, min(100, msg.data))
        self.get_logger().info(f'Garra → {value}')
        try:
            with self._mc_lock:
                if self.mc is None:
                    return
                self.mc.set_gripper_value(value, 80, 1)
            self._last_ok = time.time()
        except Exception as e:
            self.get_logger().warn(f'gripper_cmd falló: {e}')
            self._reconnect()

    def joint_states_callback(self, msg: JointState):
        if self._draining:
            self.get_logger().warn('Movimiento descartado (robot reconectando...)', throttle_duration_sec=2.0)
            return

        joint_map = {name: msg.position[i] for i, name in enumerate(msg.name)}
        angles = []
        for joint in self.joint_order:
            if joint not in joint_map:
                return
            angles.append(round(math.degrees(joint_map[joint]), 3))

        try:
            with self._mc_lock:
                if self.mc is None:
                    return
                self.mc.send_angles(angles, 35)
            self._last_ok = time.time()
            self.get_logger().info(f'Enviando angulos: {angles}')
        except Exception as e:
            self.get_logger().error(f'send_angles falló: {e} — reconectando')
            self._reconnect()


def main(args=None):
    rclpy.init(args=args)
    node = SyncPlan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
