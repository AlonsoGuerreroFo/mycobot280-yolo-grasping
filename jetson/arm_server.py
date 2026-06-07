#!/usr/bin/env python3
"""
Servidor HTTP para control directo del myCobot 280 vía pymycobot.
No requiere ROS2 — corre standalone.

MoveIt (a través de arm_http_bridge.py) envía ángulos vía:
  POST /joints        → ángulos en grados
  POST /joints/rad    → ángulos en radianes (se convierten internamente)
  POST /gripper       → valor 0–100
  GET  /joints        → ángulos actuales
  GET  /api/status    → estado del servidor
"""

import glob
import math
import threading
import time
from typing import List, Optional

import uvicorn
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel

import pymycobot
from packaging import version
from pymycobot import MyCobot280

MIN_PYMYCOBOT = "3.6.1"
if version.parse(pymycobot.__version__) < version.parse(MIN_PYMYCOBOT):
    raise RuntimeError(
        f"pymycobot >= {MIN_PYMYCOBOT} requerido. "
        f"Actual: {pymycobot.__version__}. Ejecuta: pip install --upgrade pymycobot"
    )

# ============================================================
# CONFIGURACIÓN
# ============================================================

SERVER_HOST    = "0.0.0.0"
SERVER_PORT    = 8020
ROBOT_BAUD     = 115200
DEFAULT_SPEED  = 35       # velocidad por defecto (1–100)
RECONNECT_DELAY = 3.0

# ============================================================
# CONEXIÓN CON EL ROBOT
# ============================================================

class RobotConnection:
    def __init__(self):
        self.mc: Optional[MyCobot280] = None
        self._lock = threading.Lock()
        self._port = self._detect_port()
        self._connect()

    def _detect_port(self) -> str:
        ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
        if not ports:
            raise RuntimeError("Robot no encontrado en /dev/ttyACM* ni /dev/ttyUSB*")
        return ports[0]

    def _connect(self):
        while True:
            try:
                mc = MyCobot280(self._port, ROBOT_BAUD)
                time.sleep(0.1)
                if mc.get_fresh_mode() == 0:
                    mc.set_fresh_mode(1)
                    time.sleep(0.05)
                try:
                    mc.init_gripper(1, 50, 1)
                    time.sleep(1.0)
                except Exception:
                    pass
                with self._lock:
                    self.mc = mc
                print(f"[arm_server] Robot conectado en {self._port}")
                return
            except Exception as e:
                print(f"[arm_server] Error de conexión: {e} — reintentando en {RECONNECT_DELAY}s")
                time.sleep(RECONNECT_DELAY)

    def _reconnect(self):
        with self._lock:
            try:
                if self.mc:
                    self.mc._serial_port.close()
            except Exception:
                pass
            self.mc = None
        t = threading.Thread(target=self._connect, daemon=True)
        t.start()

    def send_angles(self, angles: List[float], speed: int = DEFAULT_SPEED):
        with self._lock:
            if self.mc is None:
                raise RuntimeError("Robot desconectado")
            self.mc.send_angles(angles, speed)

    def get_angles(self) -> Optional[List[float]]:
        with self._lock:
            if self.mc is None:
                return None
            try:
                return self.mc.get_angles()
            except Exception:
                return None

    def set_gripper(self, value: int, speed: int = 80):
        with self._lock:
            if self.mc is None:
                raise RuntimeError("Robot desconectado")
            self.mc.set_gripper_value(value, speed, 1)


robot = RobotConnection()

# ============================================================
# MODELOS DE DATOS
# ============================================================

class JointsCmd(BaseModel):
    angles: List[float]           # 6 ángulos en GRADOS
    speed: int = DEFAULT_SPEED

class JointsRadCmd(BaseModel):
    angles_rad: List[float]       # 6 ángulos en RADIANES
    speed: int = DEFAULT_SPEED

class GripperCmd(BaseModel):
    value: int                    # 0 = cerrado, 100 = abierto
    speed: int = 80

# ============================================================
# API
# ============================================================

app = FastAPI(title="myCobot Arm Server")
command_seq = 0


@app.post("/joints")
async def set_joints(cmd: JointsCmd):
    """Recibe 6 ángulos en grados y los ejecuta en el robot."""
    global command_seq
    if len(cmd.angles) != 6:
        raise HTTPException(status_code=400, detail="Se necesitan exactamente 6 ángulos")
    angles = [round(float(a), 3) for a in cmd.angles]
    try:
        robot.send_angles(angles, max(1, min(100, cmd.speed)))
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    command_seq += 1
    print(f"[arm_server] → {angles}°  speed={cmd.speed}")
    return {"ok": True, "seq": command_seq, "angles": angles, "speed": cmd.speed}


@app.post("/joints/rad")
async def set_joints_rad(cmd: JointsRadCmd):
    """Recibe 6 ángulos en radianes, los convierte a grados y los ejecuta."""
    global command_seq
    if len(cmd.angles_rad) != 6:
        raise HTTPException(status_code=400, detail="Se necesitan exactamente 6 ángulos")
    angles = [round(math.degrees(a), 3) for a in cmd.angles_rad]
    try:
        robot.send_angles(angles, max(1, min(100, cmd.speed)))
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    command_seq += 1
    print(f"[arm_server] → {angles}°  speed={cmd.speed}")
    return {"ok": True, "seq": command_seq, "angles": angles, "speed": cmd.speed}


@app.get("/joints")
async def get_joints():
    """Devuelve los ángulos actuales del robot en grados."""
    angles = robot.get_angles()
    return {"ok": True, "angles": angles}


@app.post("/gripper")
async def set_gripper(cmd: GripperCmd):
    """Controla la garra: 0 = cerrado, 100 = abierto."""
    value = max(0, min(100, cmd.value))
    try:
        robot.set_gripper(value, max(1, min(100, cmd.speed)))
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    print(f"[arm_server] Gripper → {value}")
    return {"ok": True, "value": value}


@app.get("/api/status")
async def status():
    return {
        "ok": True,
        "port": robot._port,
        "connected": robot.mc is not None,
        "latest_command_seq": command_seq,
    }


if __name__ == "__main__":
    uvicorn.run(app, host=SERVER_HOST, port=SERVER_PORT, log_level="info")
