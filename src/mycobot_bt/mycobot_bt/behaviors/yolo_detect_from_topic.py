import py_trees
import rclpy
from geometry_msgs.msg import PoseStamped
from py_trees.common import Access
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import PoseArray

from mycobot_bt.debug_pub import bt_debug


class YoloDetectFromTopic(py_trees.behaviour.Behaviour):
    """Lee las detecciones de stereo_yolo_node desde los topics en lugar del servicio Robotino.

    Suscribe /yolo/detections (Detection2DArray) y /yolo/poses (PoseArray).
    Los índices entre ambos mensajes coinciden (publicados en el mismo callback).
    Espera datos frescos (timestamp posterior al momento en que se llamó initialise).
    """

    def __init__(
        self,
        name: str,
        node,
        detections_topic: str = "/yolo/detections",
        poses_topic: str = "/yolo/poses",
        classes_key: str = "yolo_class_names",
        poses_key: str = "yolo_poses",
        timeout_sec: float = 5.0,
    ):
        super().__init__(name)
        self.node = node
        self.detections_topic = detections_topic
        self.poses_topic = poses_topic
        self.classes_key = classes_key
        self.poses_key = poses_key
        self.timeout_sec = timeout_sec

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.classes_key, Access.WRITE)
        self.bb.register_key(self.poses_key, Access.WRITE)
        self.bb.register_key("yolo_bboxes", Access.WRITE)

        self._latest_classes = None
        self._latest_poses_msg = None
        self._latest_detections = []
        self._start_time = None
        self._searching_logged = False

    def setup(self, **kwargs):
        self.node.create_subscription(
            Detection2DArray,
            self.detections_topic,
            self._det_cb,
            10,
        )
        self.node.create_subscription(
            PoseArray,
            self.poses_topic,
            self._pose_cb,
            10,
        )

    def _det_cb(self, msg: Detection2DArray):
        self._latest_classes = [
            d.results[0].hypothesis.class_id if d.results else ""
            for d in msg.detections
        ]
        self._latest_detections = list(msg.detections)

    def _pose_cb(self, msg: PoseArray):
        self._latest_poses_msg = msg

    def initialise(self):
        self._start_time = self.node.get_clock().now()
        self._latest_classes = None
        self._latest_poses_msg = None
        self._latest_detections = []
        self._searching_logged = False

    def update(self):
        if self._latest_classes is None or self._latest_poses_msg is None:
            elapsed = (self.node.get_clock().now() - self._start_time).nanoseconds * 1e-9
            if elapsed > self.timeout_sec:
                bt_debug(self.node,
                    f"Sin detecciones después de {self.timeout_sec:.0f}s — ¿YOLO está corriendo?")
                return py_trees.common.Status.FAILURE
            if not self._searching_logged:
                bt_debug(self.node, "Buscando objetos con YOLO...")
                self._searching_logged = True
            return py_trees.common.Status.RUNNING

        msg_time = rclpy.time.Time.from_msg(self._latest_poses_msg.header.stamp)
        if msg_time < self._start_time:
            return py_trees.common.Status.RUNNING

        count = min(len(self._latest_classes), len(self._latest_poses_msg.poses))

        pose_stamped_list = []
        for i in range(count):
            ps = PoseStamped()
            ps.header = self._latest_poses_msg.header
            ps.pose = self._latest_poses_msg.poses[i]
            pose_stamped_list.append(ps)

        bboxes = []
        for i in range(count):
            d = self._latest_detections[i]
            bboxes.append((d.bbox.size_x, d.bbox.size_y))

        setattr(self.bb, self.classes_key, self._latest_classes[:count])
        setattr(self.bb, self.poses_key, pose_stamped_list)
        setattr(self.bb, "yolo_bboxes", bboxes)

        clases_str = ", ".join(self._latest_classes[:count]) if count else "ninguno"
        bt_debug(self.node, f"Detectado(s) {count} objeto(s): [{clases_str}]")
        return py_trees.common.Status.SUCCESS
