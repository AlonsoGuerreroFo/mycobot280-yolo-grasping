import os
import pickle
from copy import deepcopy

import numpy as np
import py_trees
from py_trees.common import Access

from mycobot_bt.debug_pub import bt_debug

_MODEL_PATH_DEFAULT = os.path.expanduser(
    "~/ros2WS/mycobot_grasping/grasp_correction_model.pkl"
)


class ApplyGraspCorrection(py_trees.behaviour.Behaviour):
    """Predice y aplica un delta de corrección (Δx,Δy,Δz) a la grasp pose.

    Usa un MLPRegressor entrenado con grasp_trainer_node. Features: centroide
    YOLO en camera frame (x,y,z) + bbox (w,h). Si el modelo no existe, pasa
    sin modificar nada para no romper el pipeline.
    """

    def __init__(
        self,
        name: str,
        node,
        pose_key: str = "apple_grasp_pose",
        yolo_pose_key: str = "selected_yolo_pose",
        bbox_w_key: str = "target_bbox_w",
        bbox_h_key: str = "target_bbox_h",
        model_path: str = _MODEL_PATH_DEFAULT,
    ):
        super().__init__(name)
        self.node = node
        self.pose_key = pose_key
        self.yolo_pose_key = yolo_pose_key
        self.bbox_w_key = bbox_w_key
        self.bbox_h_key = bbox_h_key
        self.model_path = os.path.expanduser(model_path)
        self._model = None
        self._model_mtime = None

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.pose_key, Access.WRITE)
        self.bb.register_key(self.yolo_pose_key, Access.READ)
        self.bb.register_key(self.bbox_w_key, Access.READ)
        self.bb.register_key(self.bbox_h_key, Access.READ)

    def _load_model_if_needed(self):
        if not os.path.exists(self.model_path):
            return None
        mtime = os.path.getmtime(self.model_path)
        if self._model is None or mtime != self._model_mtime:
            with open(self.model_path, "rb") as f:
                self._model = pickle.load(f)
            self._model_mtime = mtime
            bt_debug(self.node, f"Modelo de corrección cargado ({self.model_path})")
        return self._model

    def update(self):
        model = self._load_model_if_needed()
        if model is None:
            bt_debug(self.node, "Sin modelo de corrección — descendiendo sin ajuste")
            return py_trees.common.Status.SUCCESS

        grasp_pose = getattr(self.bb, self.pose_key, None)
        yolo_pose = getattr(self.bb, self.yolo_pose_key, None)
        if grasp_pose is None or yolo_pose is None:
            bt_debug(self.node, "ApplyGraspCorrection: faltan poses en blackboard — skip")
            return py_trees.common.Status.SUCCESS

        bbox_w = float(getattr(self.bb, self.bbox_w_key, 1.0) or 1.0)
        bbox_h = float(getattr(self.bb, self.bbox_h_key, 1.0) or 1.0)
        p = yolo_pose.pose.position
        features = np.array([[p.x, p.y, p.z, bbox_w, bbox_h]])

        try:
            delta = model.predict(features)[0]  # [dx, dy, dz] en metros
        except Exception as e:
            bt_debug(self.node, f"ApplyGraspCorrection: predicción falló ({e}) — skip")
            return py_trees.common.Status.SUCCESS

        # delta contiene el error observado (gripper - objeto), la corrección
        # es la opuesta: mover el target en la dirección contraria al error.
        corrected = deepcopy(grasp_pose)
        corrected.pose.position.x -= float(delta[0])
        corrected.pose.position.y -= float(delta[1])
        corrected.pose.position.z -= float(delta[2])
        setattr(self.bb, self.pose_key, corrected)

        bt_debug(
            self.node,
            f"Corrección: Δ=({delta[0]*100:.1f},{delta[1]*100:.1f},{delta[2]*100:.1f})cm"
            f" → grasp ({corrected.pose.position.x:.3f},"
            f"{corrected.pose.position.y:.3f},{corrected.pose.position.z:.3f})m",
        )
        return py_trees.common.Status.SUCCESS
