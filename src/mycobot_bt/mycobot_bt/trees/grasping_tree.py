import math

import py_trees

from mycobot_bt.behaviors.align_gripper_y import AlignGripperY
from mycobot_bt.behaviors.apply_grasp_correction import ApplyGraspCorrection
from mycobot_bt.behaviors.current_pose_with_offset import CurrentPoseWithOffset
from mycobot_bt.behaviors.reset_gripper_joint import ResetGripperJoint
from mycobot_bt.behaviors.gripper_control import GripperControl, GRIPPER_OPEN, GRIPPER_CLOSE
from mycobot_bt.behaviors.lidar_refine_position import LidarRefinePosition
from mycobot_bt.behaviors.offset_pose import OffsetPose
from mycobot_bt.behaviors.select_yolo_target import SelectYoloTarget
from mycobot_bt.behaviors.set_joint_values import SetJointValues
from mycobot_bt.behaviors.set_pose import SetPose
from mycobot_bt.behaviors.transform_pose import TransformPose
from mycobot_bt.behaviors.verify_grasp_lidar import VerifyGraspWithLidar
from mycobot_bt.behaviors.yolo_detect_from_topic import YoloDetectFromTopic

# Pose de captura: brazo en posicion donde la camara Astra ve la mesa.
# Orden: link1_to_link2, link2_to_link3, link3_to_link4,
#        link4_to_link5, link5_to_link6, link6_to_link6_flange
CAPTURE_IMAGE_JOINTS = [
    math.radians(-165.0),
    math.radians(0.0),
    math.radians(-25.0),
    math.radians(-65.0),
    math.radians(0.0),
    math.radians(0.0),
]

# Pose de entrega: base a 0° con el brazo en posición segura para soltar
DROP_JOINTS = [
    math.radians(0.0),
    math.radians(0.0),
    math.radians(-25.0),
    math.radians(-65.0),
    math.radians(0.0),
    math.radians(0.0),
]

GRASP_MAX_RETRIES = 3


def create_behavior_tree(node):
    target_class = node.get_parameter("target_class").value
    node.get_logger().info(f"[grasping_tree] target_class = '{target_class}'")

    root = py_trees.composites.Sequence(name="GraspingTree", memory=True)

    # ------------------------------------------------------------------ #
    # Cada intento completo:
    #   1. Volver a capture pose  (brazo fuera del camino)
    #   2. Abrir garra
    #   3. Re-detectar con YOLO   (objeto puede haber sido empujado)
    #   4. Re-refinar con LIDAR   (brazo en pose neutral → sin interferencia)
    #   5. Aproximarse y agarrar
    #   6. Verificar con LIDAR    (FAILURE → dispara retry)
    # ------------------------------------------------------------------ #
    grasp_attempt = py_trees.composites.Sequence(name="GraspAttempt", memory=True)

    # 1. Volver a pose de captura en cada intento
    grasp_attempt.add_child(
        SetJointValues(
            name="MoveToCaptureImagePose",
            node=node,
            joint_values=CAPTURE_IMAGE_JOINTS,
            group_name="arm",
            execute=True,
        )
    )

    # 2. Abrir garra
    grasp_attempt.add_child(
        GripperControl(name="OpenGripper", node=node, value=GRIPPER_OPEN, wait_sec=1.5)
    )

    # 3. Re-detectar con YOLO
    grasp_attempt.add_child(YoloDetectFromTopic(name="DetectObjects", node=node))

    select_target = py_trees.composites.Sequence(name="FindTarget", memory=True)
    select_target.add_child(
        SelectYoloTarget(name="SelectTarget", node=node, target_class=target_class)
    )
    no_object = py_trees.composites.Sequence(name="NoObjectFound", memory=True)
    no_object.add_child(py_trees.behaviours.Failure(name="NoObjectStopsTree"))

    grasp_attempt.add_child(
        py_trees.composites.Selector(
            name="HandleTargetSelection",
            memory=False,
            children=[select_target, no_object],
        )
    )

    grasp_attempt.add_child(
        TransformPose(
            name="TransformTargetToBase",
            node=node,
            input_key="selected_yolo_pose",
            output_key="selected_yolo_pose_base_link",
            target_frame="base_link",
            debug_child_frame_id="bt_selected_target_base_link",
            fixed_z=0.08,
        )
    )

    # 4. Refinar con LIDAR — brazo en capture pose, sin interferir con el objeto
    grasp_attempt.add_child(
        LidarRefinePosition(
            name="LidarRefinePosition",
            node=node,
            pose_key="selected_yolo_pose_base_link",
            lidar_position_key="lidar_object_position",
            search_radius=0.05,
            min_points=3,
            max_correction_m=0.08,
        )
    )

    # Calcular approach pose desde posición refinada
    grasp_attempt.add_child(
        OffsetPose(
            name="MakeApproachPose",
            node=node,
            input_key="selected_yolo_pose_base_link",
            output_key="apple_approach_pose",
            fixed_z=0.08,
            offset_x=0.0,
            offset_y=0.02,
            offset_z=0.145,
            pointing_down=True,
            debug_child_frame_id="bt_apple_approach_pose",
        )
    )

    # 5. Aproximarse y agarrar
    grasp_attempt.add_child(
        SetPose(
            name="MoveAboveObject",
            node=node,
            pose_key="apple_approach_pose",
            group_name="arm",
            pose_link="gripper_base",
            execute=True,
            position_only=True,
            velocity_scaling=0.5,
            acceleration_scaling=0.5,
            planning_time=25.0,
            planning_attempts=10,
            max_retries=3,
        )
    )
    # grasp_attempt.add_child(
    #     AlignGripperY(name="AlignGripperWithY", node=node, planning_time=10.0, angle_offset_deg=15.0)
    # )
    grasp_attempt.add_child(
        CurrentPoseWithOffset(
            name="MakeGraspPose",
            node=node,
            output_key="apple_grasp_pose",
            offset_z=-0.07,
            end_effector_frame="gripper_base",
            target_frame="base_link",
        )
    )
    grasp_attempt.add_child(ApplyGraspCorrection(name="ApplyGraspCorrection", node=node))
    grasp_attempt.add_child(
        SetPose(
            name="DescendToGrasp",
            node=node,
            pose_key="apple_grasp_pose",
            group_name="arm",
            pose_link="gripper_base",
            execute=True,
            cartesian=True,
            velocity_scaling=0.2,
            acceleration_scaling=0.2,
            planning_time=15.0,
            planning_attempts=10,
            max_retries=3,
        )
    )
    grasp_attempt.add_child(
        GripperControl(name="CloseGripper1", node=node, value=GRIPPER_CLOSE, wait_sec=2.0)
    )
    grasp_attempt.add_child(
        GripperControl(name="CloseGripper2", node=node, value=GRIPPER_CLOSE, wait_sec=3.0)
    )
    grasp_attempt.add_child(
        SetPose(
            name="LiftObject",
            node=node,
            pose_key="apple_approach_pose",
            group_name="arm",
            pose_link="gripper_base",
            execute=True,
            position_only=True,
            velocity_scaling=0.2,
            acceleration_scaling=0.2,
            planning_time=15.0,
            planning_attempts=10,
            max_retries=3,
        )
    )

    # 6. Verificar con LIDAR — FAILURE dispara el retry
    grasp_attempt.add_child(
        VerifyGraspWithLidar(
            name="VerifyGraspWithLidar",
            node=node,
            lidar_position_key="lidar_object_position",
            search_radius=0.08,
            min_points=5,
        )
    )

    # 7. Entrega: rotar base a 0° y soltar objeto
    grasp_attempt.add_child(
        SetJointValues(
            name="RotateToDropZone",
            node=node,
            joint_values=DROP_JOINTS,
            group_name="arm",
            execute=True,
            velocity_scaling=0.4,
            acceleration_scaling=0.4,
        )
    )
    grasp_attempt.add_child(
        GripperControl(name="ReleaseObject", node=node, value=GRIPPER_OPEN, wait_sec=1.5)
    )

    root.add_child(
        py_trees.decorators.Retry(
            name="GraspWithRetry",
            child=grasp_attempt,
            num_failures=GRASP_MAX_RETRIES,
        )
    )

    return py_trees.trees.BehaviourTree(root)
