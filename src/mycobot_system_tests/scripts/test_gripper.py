#!/usr/bin/env python3
"""
Test interactivo para la garra adaptativa del myCobot 280 M5.

Controla la garra directamente vía pymycobot sin necesitar el stack ROS2.
Requiere solo que el robot esté conectado por USB.

Uso:
  python3 test_gripper.py
  (o: ros2 run mycobot_system_tests test_gripper.py)

Comandos:
  o / open         — abrir garra al máximo
  c / close        — cerrar garra al máximo
  v <0-100>        — mover a valor específico (0=abierto, 100=cerrado)
  g / get          — leer posición actual
  t / test         — ciclo automático: abre → cierra → abre
  s / stop         — detener garra
  q / quit         — salir
"""
import os
import time

import pymycobot
from packaging import version

MIN_VERSION = '3.6.1'
if version.parse(pymycobot.__version__) < version.parse(MIN_VERSION):
    raise RuntimeError(
        f'pymycobot >= {MIN_VERSION} requerido. '
        f'Versión actual: {pymycobot.__version__}. '
        f'Ejecuta: pip install --upgrade pymycobot'
    )

from pymycobot import MyCobot280

GRIPPER_TYPE = 1   # 1 = Adaptive gripper
SPEED        = 80  # velocidad default (0-100)


def detect_port() -> str:
    port_usb = os.popen('ls /dev/ttyUSB* 2>/dev/null').readline().strip()
    port_acm = os.popen('ls /dev/ttyACM* 2>/dev/null').readline().strip()
    port = port_usb if port_usb else port_acm
    if not port:
        raise RuntimeError(
            'No se encontró el robot en /dev/ttyUSB* ni /dev/ttyACM*. '
            'Verifica la conexión USB.'
        )
    return port


def print_help():
    print("""
Comandos disponibles:
  o / open         — abrir garra (valor 0)
  c / close        — cerrar garra (valor 100)
  v <0-100>        — mover a valor específico
  g / get          — leer posición actual
  t / test         — ciclo automático: abre → cierra → abre
  s / stop         — detener garra
  q / quit         — salir
  h / help         — mostrar este menú
""")


def run_test_cycle(mc: MyCobot280):
    print('  [test] Abriendo...')
    mc.set_gripper_value(0, SPEED, GRIPPER_TYPE)
    time.sleep(2.0)

    val = mc.get_gripper_value(GRIPPER_TYPE)
    print(f'  [test] Valor tras abrir: {val}')

    print('  [test] Cerrando...')
    mc.set_gripper_value(100, SPEED, GRIPPER_TYPE)
    time.sleep(2.0)

    val = mc.get_gripper_value(GRIPPER_TYPE)
    print(f'  [test] Valor tras cerrar: {val}')

    print('  [test] Abriendo de nuevo...')
    mc.set_gripper_value(0, SPEED, GRIPPER_TYPE)
    time.sleep(2.0)

    val = mc.get_gripper_value(GRIPPER_TYPE)
    print(f'  [test] Valor final: {val}')
    print('  [test] Ciclo completado.')


def main():
    port = detect_port()
    print(f'Conectando al robot en {port} @ 115200...')
    mc = MyCobot280(port, 115200)
    time.sleep(0.1)

    print('Inicializando garra...')
    mc.init_gripper()
    time.sleep(1.0)

    val = mc.get_gripper_value(GRIPPER_TYPE)
    print(f'Garra lista. Posición actual: {val}')
    print_help()

    while True:
        try:
            raw = input('gripper> ').strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if not raw:
            continue

        parts = raw.split()
        cmd = parts[0]

        if cmd in ('q', 'quit', 'salir'):
            break

        elif cmd in ('h', 'help'):
            print_help()

        elif cmd in ('o', 'open', 'abrir'):
            mc.set_gripper_value(0, SPEED, GRIPPER_TYPE)
            print('  Abriendo garra...')

        elif cmd in ('c', 'close', 'cerrar'):
            mc.set_gripper_value(100, SPEED, GRIPPER_TYPE)
            print('  Cerrando garra...')

        elif cmd == 'v':
            if len(parts) < 2:
                print('  Uso: v <0-100>')
                continue
            try:
                val = int(parts[1])
                if not 0 <= val <= 100:
                    raise ValueError
            except ValueError:
                print('  Valor inválido. Usa un entero entre 0 y 100.')
                continue
            mc.set_gripper_value(val, SPEED, GRIPPER_TYPE)
            print(f'  Moviendo garra a {val}...')

        elif cmd in ('g', 'get'):
            val = mc.get_gripper_value(GRIPPER_TYPE)
            moving = mc.is_gripper_moving()
            print(f'  Posición actual: {val}  |  En movimiento: {moving}')

        elif cmd in ('t', 'test'):
            run_test_cycle(mc)

        elif cmd in ('s', 'stop'):
            mc.gripper_stop()
            print('  Garra detenida.')

        else:
            print(f'  Comando desconocido: "{cmd}". Escribe "h" para ayuda.')

    print('Saliendo.')


if __name__ == '__main__':
    main()
