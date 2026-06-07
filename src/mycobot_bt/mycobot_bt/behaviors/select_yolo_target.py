import re
from copy import deepcopy

import py_trees
from geometry_msgs.msg import TransformStamped
from py_trees.common import Access
from tf2_ros import StaticTransformBroadcaster

from mycobot_bt.debug_pub import bt_debug


class SelectYoloTarget(py_trees.behaviour.Behaviour):
    """Filtra las detecciones YOLO por clase y pone la pose seleccionada en el blackboard.

    No aplica corrección de coordenadas: stereo_yolo_node ya hace back-projection
    en el frame óptico estándar (camera_depth_optical_frame). TransformPose se encargará
    de la transformación a base_link vía TF2.
    """

    def __init__(
        self,
        name: str,
        node,
        target_class: str = "apple",
        classes_key: str = "yolo_class_names",
        poses_key: str = "yolo_poses",
        target_pose_key: str = "selected_yolo_pose",
        debug_frame_prefix: str = "mycobot_target",
    ):
        super().__init__(name)
        self.node = node
        self.target_class = target_class
        self.classes_key = classes_key
        self.poses_key = poses_key
        self.target_pose_key = target_pose_key
        self.debug_frame_prefix = debug_frame_prefix

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.classes_key, Access.READ)
        self.bb.register_key(self.poses_key, Access.READ)
        self.bb.register_key("yolo_bboxes", Access.READ)
        self.bb.register_key(self.target_pose_key, Access.WRITE)
        self.bb.register_key("target_bbox_w", Access.WRITE)
        self.bb.register_key("target_bbox_h", Access.WRITE)

        self.broadcaster = None

    def setup(self, **kwargs):
        self.broadcaster = StaticTransformBroadcaster(self.node)

    def update(self):
        target_class = getattr(self.node, "target_class", self.target_class)
        classes = list(getattr(self.bb, self.classes_key, []) or [])
        poses = list(getattr(self.bb, self.poses_key, []) or [])

        selected_index = self._find_target_index(classes, poses, target_class)
        if selected_index is None:
            bt_debug(self.node,
                f"No se encontró ningún '{target_class}' entre las detecciones")
            return py_trees.common.Status.FAILURE

        selected_class = classes[selected_index]
        selected_pose = deepcopy(poses[selected_index])
        setattr(self.bb, self.target_pose_key, selected_pose)

        bboxes = list(getattr(self.bb, "yolo_bboxes", []) or [])
        if selected_index < len(bboxes):
            bbox_w, bbox_h = bboxes[selected_index]
        else:
            bbox_w, bbox_h = 1.0, 1.0
        setattr(self.bb, "target_bbox_w", float(bbox_w))
        setattr(self.bb, "target_bbox_h", float(bbox_h))

        self._publish_debug_tf(selected_pose, selected_class, selected_index)

        p = selected_pose.pose.position
        bt_debug(self.node,
            f"'{selected_class}' encontrado en ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) m "
            f"[frame cámara] bbox={bbox_w:.0f}x{bbox_h:.0f}px")
        return py_trees.common.Status.SUCCESS

    def _find_target_index(self, classes, poses, target_class):
        for i, class_name in enumerate(classes[: len(poses)]):
            if target_class.lower() not in class_name.lower():
                continue
            if poses[i].header.frame_id:
                return i
        return None

    def _publish_debug_tf(self, pose, class_name, index):
        if self.broadcaster is None or not pose.header.frame_id:
            return
        safe_class = re.sub(r"[^A-Za-z0-9_]+", "_", class_name.strip()) or "object"
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = pose.header.frame_id
        transform.child_frame_id = f"{self.debug_frame_prefix}_{safe_class}_{index}"
        transform.transform.translation.x = pose.pose.position.x
        transform.transform.translation.y = pose.pose.position.y
        transform.transform.translation.z = pose.pose.position.z
        transform.transform.rotation = pose.pose.orientation
        self.broadcaster.sendTransform(transform)
