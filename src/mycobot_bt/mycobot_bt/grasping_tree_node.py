#!/usr/bin/env python3
import csv
import json
import os
import pickle
import threading
import time
from datetime import datetime

import numpy as np
import py_trees
import rclpy
import uvicorn
from fastapi import FastAPI
from pydantic import BaseModel
from py_trees.common import Access
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String

from mycobot_bt.trees.grasping_tree import create_behavior_tree

_MODEL_PATH = os.path.expanduser("~/ros2WS/mycobot_grasping/grasp_correction_model.pkl")
_CSV_PATH   = os.path.expanduser("~/ros2WS/mycobot_grasping/grasp_training_data.csv")
_CSV_HEADER = ["timestamp", "cx", "cy", "cz", "bbox_w", "bbox_h",
               "delta_x", "delta_y", "delta_z"]


class GraspingTreeNode(Node):
    def __init__(self):
        super().__init__("mycobot_bt_grasping_tree")
        self.declare_parameter("start_delay_sec", 20.0)
        self.declare_parameter("target_class", "toy forklift")
        self.declare_parameter("api_port", 8021)
        self.declare_parameter("model_path", _MODEL_PATH)
        self.declare_parameter("csv_path", _CSV_PATH)

        self.start_delay_sec = float(self.get_parameter("start_delay_sec").value)
        self.target_class    = self.get_parameter("target_class").value
        self.model_path = os.path.expanduser(self.get_parameter("model_path").value)
        self.csv_path   = os.path.expanduser(self.get_parameter("csv_path").value)

        self._triggered       = False
        self._last_belt_speed = 20.0   # fallback si no llega telemetría antes del stop

        self.bt_debug_pub      = self.create_publisher(String, "/bt/debug",        10)
        self._target_class_pub = self.create_publisher(String, "/bt/target_class", 10)
        self._bt_done_pub      = self.create_publisher(Bool,   "/bt/done",         10)
        self.create_subscription(Bool,   '/bt/start_grasp',     self._cb_start_grasp, 10)
        self.create_subscription(String, '/conveyor/telemetry', self._cb_telemetry,   10)
        self._start_api_server(int(self.get_parameter("api_port").value))
        self._publish_target_class()
        self.tree = create_behavior_tree(self)
        self.tree.setup(node=self, timeout=15.0)

        self._ensure_csv()
        self.get_logger().info(
            f"[mycobot_bt] Grasping tree listo. "
            f"Primer tick en {self.start_delay_sec:.1f}s"
        )

    def _cb_telemetry(self, msg: String):
        try:
            freq = float(json.loads(msg.data).get('freq_out_hz', 0.0) or 0.0)
            if freq > 0.0:
                self._last_belt_speed = freq
        except Exception:
            pass

    def resume_belt(self):
        msg = Bool()
        msg.data = True
        self._bt_done_pub.publish(msg)
        self.get_logger().info(f'[banda] señal /bt/done enviada (speed guardada: {self._last_belt_speed:.1f} Hz)')

    def _publish_target_class(self):
        msg = String()
        msg.data = self.target_class
        self._target_class_pub.publish(msg)

    def _cb_start_grasp(self, msg: Bool):
        if msg.data and not self._triggered:
            self._triggered = True
            self.get_logger().info('Trigger recibido — iniciando intento de agarre')

    def _start_api_server(self, port: int):
        app = FastAPI()
        node = self

        class _Req(BaseModel):
            target: str

        @app.post("/grasp_target")
        def set_target(req: _Req):
            node.target_class = req.target.strip()
            node.get_logger().info(f"[target_class] actualizado → '{node.target_class}'")
            node._publish_target_class()
            return {"ok": True, "target_class": node.target_class}

        @app.get("/grasp_target")
        def get_target():
            return {"target_class": node.target_class}

        threading.Thread(
            target=lambda: uvicorn.run(app, host="0.0.0.0", port=port, log_level="warning"),
            daemon=True,
        ).start()
        self.get_logger().info(f"[API] FastAPI escuchando en 0.0.0.0:{port}")

    # ── blackboard ──────────────────────────────────────────────────────────

    def get_bb_features(self):
        """Lee features YOLO del blackboard tras el último intento o None."""
        try:
            bb = py_trees.blackboard.Client(name="trainer_reader_bb")
            bb.register_key("selected_yolo_pose", Access.READ)
            bb.register_key("target_bbox_w", Access.READ)
            bb.register_key("target_bbox_h", Access.READ)
            pose = getattr(bb, "selected_yolo_pose", None)
            if pose is None:
                return None
            bbox_w = float(getattr(bb, "target_bbox_w", 1.0) or 1.0)
            bbox_h = float(getattr(bb, "target_bbox_h", 1.0) or 1.0)
            p = pose.pose.position
            return (p.x, p.y, p.z, bbox_w, bbox_h)
        except Exception:
            return None

    # ── trainer ─────────────────────────────────────────────────────────────

    def save_sample(self, features, delta_cm):
        dx, dy, dz = [v / 100.0 for v in delta_cm]
        cx, cy, cz, bw, bh = features
        with open(self.csv_path, "a", newline="") as f:
            csv.writer(f).writerow(
                [datetime.now().isoformat(), cx, cy, cz, bw, bh, dx, dy, dz]
            )
        self.get_logger().info(
            f"[trainer] muestra guardada: Δ=({dx*100:.1f},{dy*100:.1f},{dz*100:.1f})cm"
        )

    def count_samples(self):
        if not os.path.exists(self.csv_path):
            return 0
        with open(self.csv_path) as f:
            return max(0, sum(1 for _ in f) - 1)

    def train(self):
        try:
            from sklearn.linear_model import LinearRegression
            from sklearn.metrics import mean_absolute_error, r2_score
        except ImportError:
            print("  [trainer] falta scikit-learn: pip install scikit-learn")
            return

        rows = []
        with open(self.csv_path) as f:
            for row in csv.DictReader(f):
                rows.append(row)
        n = len(rows)
        if n < 5:
            print(f"  [trainer] solo {n} muestras — necesitas al menos 5 para entrenar")
            return

        cz = np.array([[float(r["cz"])] for r in rows])
        dx = np.array([float(r["delta_x"]) for r in rows])

        lr_x = LinearRegression()
        lr_x.fit(cz, dx)
        dx_pred = lr_x.predict(cz)

        mae_cm = mean_absolute_error(dx, dx_pred) * 100
        r2     = r2_score(dx, dx_pred)
        slope  = lr_x.coef_[0] * 100   # cm/m
        bias   = lr_x.intercept_ * 100  # cm

        print(f"  [trainer] entrenado con {n} muestras (LinearRegression: cz → ΔX):")
        print(f"    X  : MAE={mae_cm:.2f}cm   R²={r2:.3f}")
        print(f"    fórmula: ΔX = {slope:.1f}cm/m × cz + {bias:.1f}cm")
        print(f"    Y,Z: sin corrección (ruido, media≈0)")

        from mycobot_bt.grasp_model import CzLinearCorrectionModel
        model = CzLinearCorrectionModel(lr_x)

        os.makedirs(os.path.dirname(self.model_path), exist_ok=True)
        with open(self.model_path, "wb") as f:
            pickle.dump(model, f)
        print(f"  [trainer] modelo guardado → {self.model_path}")

    def _ensure_csv(self):
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, "w", newline="") as f:
                csv.writer(f).writerow(_CSV_HEADER)


# ── helpers de loop ──────────────────────────────────────────────────────────

def _run_one_attempt(node: GraspingTreeNode, executor):
    """Ejecuta el BT hasta SUCCESS o FAILURE y retorna el status."""
    node.tree.root.stop(py_trees.common.Status.INVALID)
    while rclpy.ok():
        executor.spin_once(timeout_sec=0.05)
        node.tree.tick()
        status = node.tree.root.status
        if status in (py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE):
            return status
        time.sleep(0.05)
    return py_trees.common.Status.FAILURE


def _trainer_prompt(node: GraspingTreeNode) -> bool:
    """Pregunta error y acción siguiente. Retorna False para salir."""
    features = node.get_bb_features()

    if features:
        raw = input("\nError observado (dx dy dz cm) [Enter=skip] > ").strip()
        if raw:
            parts = raw.split()
            if len(parts) == 3:
                try:
                    delta_cm = [float(p) for p in parts]
                    node.save_sample(features, delta_cm)
                    print(f"  Muestra #{node.count_samples()} guardada.")
                except ValueError:
                    print("  Valores inválidos — muestra no guardada.")
            else:
                print("  Formato: <dx> <dy> <dz>  (ej: -2.5 1.0 0.0)")
    else:
        print("\n  (YOLO no detectó nada — muestra no disponible)")

    while True:
        raw = input(
            "  [Enter]=otro intento  'train'  'status'  'q'=salir > "
        ).strip().lower()
        if raw == "":
            return True
        if raw == "q":
            return False
        if raw == "train":
            node.train()
        elif raw == "status":
            n = node.count_samples()
            model_ok = os.path.exists(node.model_path)
            print(f"  Muestras: {n}   Modelo: {'✓ activo' if model_ok else '✗ sin entrenar'}")
        else:
            print("  Opciones: Enter | train | status | q")


# ── main ─────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = GraspingTreeNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    print(f"\n[mycobot_bt] Esperando {node.start_delay_sec:.0f}s para que todo arranque...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < node.start_delay_sec and rclpy.ok():
        executor.spin_once(timeout_sec=0.1)
    print("[mycobot_bt] Listo. Esperando trigger en /bt/start_grasp ...\n")

    try:
        while rclpy.ok():
            # Esperar trigger del ConveyorStopController
            while rclpy.ok() and not node._triggered:
                executor.spin_once(timeout_sec=0.1)
            if not rclpy.ok():
                break
            node._triggered = False

            print("[mycobot_bt] Trigger recibido — ejecutando intento de agarre.")
            status = _run_one_attempt(node, executor)
            label = "EXITO" if status == py_trees.common.Status.SUCCESS else "FALLO"
            print(f"\n[BT] Intento terminado: {label}. Reanudando banda...\n")
            node.resume_belt()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
