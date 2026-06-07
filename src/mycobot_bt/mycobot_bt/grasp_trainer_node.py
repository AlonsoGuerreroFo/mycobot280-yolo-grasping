#!/usr/bin/env python3
"""
Nodo de entrenamiento offline para corrección de agarre.

Corre en paralelo al pipeline. Después de cada intento, el usuario escribe
el error observado en X Y Z (en cm, con signo). El nodo captura los features
YOLO más recientes del target y guarda la muestra en un CSV.

Con "train": entrena un MLPRegressor, imprime MAE y R² por eje, y guarda el
modelo en .pkl para que ApplyGraspCorrection lo use automáticamente.

Comandos:
  <dx> <dy> <dz>   — registrar error de agarre en cm  (ej: -2.5 1.0 0.0)
  train             — entrenar con todos los datos acumulados
  status            — mostrar cuántas muestras hay
  quit              — salir
"""
import csv
import os
import pickle
import threading
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

_MODEL_PATH = os.path.expanduser("~/ros2WS/mycobot_grasping/grasp_correction_model.pkl")
_CSV_PATH = os.path.expanduser("~/ros2WS/mycobot_grasping/grasp_training_data.csv")
_CSV_HEADER = ["timestamp", "cx", "cy", "cz", "bbox_w", "bbox_h",
               "delta_x", "delta_y", "delta_z"]


class GraspTrainerNode(Node):
    def __init__(self):
        super().__init__("grasp_trainer_node")
        self.declare_parameter("target_class", "toy forklift")
        self.declare_parameter("model_path", _MODEL_PATH)
        self.declare_parameter("csv_path", _CSV_PATH)

        self.target_class = self.get_parameter("target_class").value
        self.model_path = os.path.expanduser(self.get_parameter("model_path").value)
        self.csv_path = os.path.expanduser(self.get_parameter("csv_path").value)

        self._lock = threading.Lock()
        self._latest_poses = []
        self._latest_classes = []
        self._latest_bboxes = []

        self.create_subscription(PoseArray, "/yolo/poses", self._pose_cb, 10)
        self.create_subscription(Detection2DArray, "/yolo/detections", self._det_cb, 10)

        self._ensure_csv()
        self.get_logger().info(
            f"[grasp_trainer] listo — target='{self.target_class}'\n"
            f"  CSV:   {self.csv_path}\n"
            f"  Model: {self.model_path}"
        )

    # ── suscriptores ────────────────────────────────────────────────────────

    def _pose_cb(self, msg: PoseArray):
        with self._lock:
            self._latest_poses = list(msg.poses)

    def _det_cb(self, msg: Detection2DArray):
        with self._lock:
            self._latest_classes = [
                (d.results[0].hypothesis.class_id if d.results else "")
                for d in msg.detections
            ]
            self._latest_bboxes = [(d.bbox.size_x, d.bbox.size_y) for d in msg.detections]

    # ── API pública ──────────────────────────────────────────────────────────

    def get_latest_features(self):
        """Retorna (cx,cy,cz,bbox_w,bbox_h) del target más reciente o None."""
        with self._lock:
            classes = list(self._latest_classes)
            poses = list(self._latest_poses)
            bboxes = list(self._latest_bboxes)

        for i, cls in enumerate(classes[: len(poses)]):
            if self.target_class.lower() in cls.lower():
                p = poses[i]
                bw, bh = bboxes[i] if i < len(bboxes) else (1.0, 1.0)
                return (p.x, p.y, p.z, float(bw), float(bh))
        return None

    def save_sample(self, features, delta_cm):
        dx, dy, dz = [v / 100.0 for v in delta_cm]  # cm → m
        cx, cy, cz, bw, bh = features
        row = [datetime.now().isoformat(), cx, cy, cz, bw, bh, dx, dy, dz]
        with open(self.csv_path, "a", newline="") as f:
            csv.writer(f).writerow(row)
        self.get_logger().info(
            f"[grasp_trainer] guardado: features=({cx:.3f},{cy:.3f},{cz:.3f},"
            f"{bw:.0f},{bh:.0f}) Δ=({dx*100:.1f},{dy*100:.1f},{dz*100:.1f})cm"
        )

    def count_samples(self):
        if not os.path.exists(self.csv_path):
            return 0
        with open(self.csv_path) as f:
            return max(0, sum(1 for _ in f) - 1)  # descontar cabecera

    def train(self):
        try:
            from sklearn.linear_model import LinearRegression
            from sklearn.metrics import mean_absolute_error, r2_score
        except ImportError:
            self.get_logger().error(
                "[grasp_trainer] falta scikit-learn: pip install scikit-learn"
            )
            return

        rows = []
        with open(self.csv_path) as f:
            for row in csv.DictReader(f):
                rows.append(row)
        n = len(rows)
        if n < 5:
            self.get_logger().warn(
                f"[grasp_trainer] solo {n} muestras — necesitas al menos 5"
            )
            return

        cz = np.array([[float(r["cz"])] for r in rows])
        dx = np.array([float(r["delta_x"]) for r in rows])

        lr_x = LinearRegression()
        lr_x.fit(cz, dx)
        dx_pred = lr_x.predict(cz)

        mae_cm = mean_absolute_error(dx, dx_pred) * 100
        r2     = r2_score(dx, dx_pred)
        slope  = lr_x.coef_[0] * 100
        bias   = lr_x.intercept_ * 100

        self.get_logger().info(
            f"[grasp_trainer] entrenado con {n} muestras (LinearRegression: cz → ΔX):\n"
            f"  X  : MAE={mae_cm:.2f}cm   R²={r2:.3f}\n"
            f"  formula: DX = {slope:.1f}cm/m x cz + {bias:.1f}cm\n"
            f"  Y,Z: sin correccion (ruido, media~0)"
        )

        from mycobot_bt.grasp_model import CzLinearCorrectionModel
        model = CzLinearCorrectionModel(lr_x)

        os.makedirs(os.path.dirname(self.model_path), exist_ok=True)
        with open(self.model_path, "wb") as f:
            pickle.dump(model, f)
        self.get_logger().info(f"[grasp_trainer] modelo guardado → {self.model_path}")

    # ── interno ──────────────────────────────────────────────────────────────

    def _ensure_csv(self):
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, "w", newline="") as f:
                csv.writer(f).writerow(_CSV_HEADER)


# ── loop de entrada (hilo principal) ────────────────────────────────────────

def _input_loop(node: GraspTrainerNode):
    print("\n╔══ Grasp Trainer ═══════════════════════════════════════╗")
    print("║  Tras cada intento escribe el error: <dx> <dy> <dz> cm ║")
    print("║  Comandos: train | status | quit                        ║")
    print("╚════════════════════════════════════════════════════════╝\n")

    while rclpy.ok():
        try:
            raw = input("Error (cm) o comando > ").strip()
        except (EOFError, KeyboardInterrupt):
            break

        if not raw:
            continue

        cmd = raw.lower()

        if cmd == "quit":
            break

        if cmd == "status":
            n = node.count_samples()
            model_ok = os.path.exists(node.model_path)
            print(f"  Muestras: {n}   Modelo: {'✓' if model_ok else '✗'}")
            continue

        if cmd == "train":
            node.train()
            continue

        parts = raw.split()
        if len(parts) != 3:
            print("  Formato: <dx> <dy> <dz>  (ej: -2.5 1.0 0.0)")
            continue
        try:
            delta_cm = [float(p) for p in parts]
        except ValueError:
            print("  Valores inválidos — usa números (ej: -2.5 1.0 0.0)")
            continue

        features = node.get_latest_features()
        if features is None:
            print(f"  Sin detección reciente de '{node.target_class}'"
                  " — ¿YOLO está corriendo?")
            continue

        node.save_sample(features, delta_cm)
        print(f"  Muestra #{node.count_samples()} guardada.")


def main(args=None):
    rclpy.init(args=args)
    node = GraspTrainerNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    _input_loop(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
