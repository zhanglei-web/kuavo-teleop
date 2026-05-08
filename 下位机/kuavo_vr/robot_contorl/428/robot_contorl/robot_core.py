#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence

import rospy
from sensor_msgs.msg import JointState

from kuavo_msgs.msg import armTargetPoses, lejuClawState, sensorsData, twoArmHandPoseCmd
from kuavo_msgs.srv import (
    changeArmCtrlMode,
    changeArmCtrlModeRequest,
    controlLejuClaw,
    controlLejuClawRequest,
    fkSrv,
    twoArmHandPoseCmdSrv,
)


@dataclass
class ArmPose:
    position: List[float]          # [x, y, z]
    orientation_xyzw: List[float]  # [x, y, z, w]


def _as_float_list(values: Sequence[float], expected_len: int, name: str) -> List[float]:
    if values is None:
        raise ValueError(f"{name} is None")
    out = [float(v) for v in values]
    if len(out) != expected_len:
        raise ValueError(f"{name} length must be {expected_len}, got {len(out)}")
    return out


def normalize_quaternion_xyzw(quat_xyzw: Sequence[float]) -> List[float]:
    q = _as_float_list(quat_xyzw, 4, "quat_xyzw")
    n = math.sqrt(sum(v * v for v in q))
    if n < 1e-8:
        raise ValueError("Quaternion norm is too small.")
    return [v / n for v in q]


def quat_multiply_xyzw(q1: Sequence[float], q2: Sequence[float]) -> List[float]:
    x1, y1, z1, w1 = normalize_quaternion_xyzw(q1)
    x2, y2, z2, w2 = normalize_quaternion_xyzw(q2)

    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    return normalize_quaternion_xyzw([x, y, z, w])


def lerp_vec(prev_vec: Sequence[float], new_vec: Sequence[float], alpha: float) -> List[float]:
    alpha = max(0.0, min(1.0, float(alpha)))
    if prev_vec is None:
        return [float(v) for v in new_vec]
    return [(1.0 - alpha) * float(a) + alpha * float(b) for a, b in zip(prev_vec, new_vec)]


def lerp_quat_xyzw(prev_q: Sequence[float], new_q: Sequence[float], alpha: float) -> List[float]:
    alpha = max(0.0, min(1.0, float(alpha)))
    if prev_q is None:
        return normalize_quaternion_xyzw(new_q)

    a = normalize_quaternion_xyzw(prev_q)
    b = normalize_quaternion_xyzw(new_q)

    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0.0:
        b = [-x for x in b]

    q = [(1.0 - alpha) * x + alpha * y for x, y in zip(a, b)]
    return normalize_quaternion_xyzw(q)


class KuavoDirectCore:
    """
    ROS backend:
    - 手臂：/ik/two_arm_hand_pose_cmd_srv + /kuavo_arm_traj
    - 手臂模式：/arm_traj_change_mode
    - 夹爪：/control_robot_leju_claw
    """

    def __init__(
        self,
        host: str = "192.168.26.12",
        port: int = 9090,
        sdk_quat_order: str = "xyzw",
        websocket_mode: bool = True,
        auto_reset: bool = False,
        reset_wait: float = 1.5,
        left_quat_offset_xyzw: Optional[Sequence[float]] = None,
        right_quat_offset_xyzw: Optional[Sequence[float]] = None,
        arm_joint_smooth_alpha: float = 0.55,
        arm_max_step_deg: float = 6.0,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.sdk_quat_order = sdk_quat_order.lower().strip()
        self.websocket_mode = bool(websocket_mode)

        if self.sdk_quat_order not in ("xyzw", "wxyz"):
            raise ValueError("sdk_quat_order must be 'xyzw' or 'wxyz'")

        self.left_quat_offset_xyzw = normalize_quaternion_xyzw(
            left_quat_offset_xyzw if left_quat_offset_xyzw is not None else [0.0, 0.0, 0.0, 1.0]
        )
        self.right_quat_offset_xyzw = normalize_quaternion_xyzw(
            right_quat_offset_xyzw if right_quat_offset_xyzw is not None else [0.0, 0.0, 0.0, 1.0]
        )
        self.arm_joint_smooth_alpha = max(0.0, min(1.0, float(arm_joint_smooth_alpha)))
        self.arm_max_step_rad = math.radians(max(0.0, float(arm_max_step_deg)))

        self._ensure_ros_node()

        self._arm_lock = threading.Lock()
        self._claw_lock = threading.Lock()

        self._last_arm_joint_positions = None
        self._last_arm_command_positions = None
        self._last_left_gripper_cmd = None
        self._last_right_gripper_cmd = None
        self._last_left_gripper_observed = None
        self._last_right_gripper_observed = None
        self._last_left_gripper_send_time = 0.0
        self._last_right_gripper_send_time = 0.0

        self._arm_traj_pub = rospy.Publisher("/kuavo_arm_traj", JointState, queue_size=1, tcp_nodelay=True)
        self._arm_target_pub = rospy.Publisher("/kuavo_arm_target_poses", armTargetPoses, queue_size=1)
        self._ik_srv = rospy.ServiceProxy("/ik/two_arm_hand_pose_cmd_srv", twoArmHandPoseCmdSrv)
        self._fk_srv = rospy.ServiceProxy("/ik/fk_srv", fkSrv)
        self._arm_mode_srv = rospy.ServiceProxy("/arm_traj_change_mode", changeArmCtrlMode)
        self._claw_srv = rospy.ServiceProxy("/control_robot_leju_claw", controlLejuClaw)
        self._sensor_sub = rospy.Subscriber(
            "/sensors_data_raw",
            sensorsData,
            self._sensors_data_cb,
            queue_size=1,
        )
        self._claw_state_sub = rospy.Subscriber(
            "/leju_claw_state",
            lejuClawState,
            self._leju_claw_state_cb,
            queue_size=1,
        )

        if auto_reset:
            self.arm_reset(wait=reset_wait)

    @staticmethod
    def _ensure_ros_node() -> None:
        if not rospy.core.is_initialized():
            rospy.init_node("kuavo_direct_core", anonymous=True)

    @staticmethod
    def _service_ok(response) -> bool:
        if hasattr(response, "success"):
            return bool(response.success)
        if hasattr(response, "success_flag"):
            return bool(response.success_flag)
        if hasattr(response, "result"):
            return bool(response.result)
        return True

    @staticmethod
    def _service_message(response) -> str:
        for attr in ("message", "error_reason"):
            if hasattr(response, attr):
                value = getattr(response, attr)
                if value:
                    return str(value)
        return ""

    def _make_ros_pose_with_offset(self, pose: ArmPose, side: str) -> ArmPose:
        pos = _as_float_list(pose.position, 3, "position")
        quat_xyzw = _as_float_list(pose.orientation_xyzw, 4, "orientation_xyzw")

        side_key = side.lower().strip()
        if side_key == "left":
            quat_xyzw = quat_multiply_xyzw(quat_xyzw, self.left_quat_offset_xyzw)
        elif side_key == "right":
            quat_xyzw = quat_multiply_xyzw(quat_xyzw, self.right_quat_offset_xyzw)
        else:
            raise ValueError(f"side must be left/right, got {side}")

        return ArmPose(position=pos, orientation_xyzw=normalize_quaternion_xyzw(quat_xyzw))

    def _sensors_data_cb(self, msg) -> None:
        joint_data = getattr(msg, "joint_data", None)
        if joint_data is None:
            return

        values = None
        for name in ("position", "q", "joint_q", "joint_pos"):
            if hasattr(joint_data, name):
                values = list(getattr(joint_data, name))
                break

        if values is None:
            return

        if len(values) >= 26:
            arm_q = values[12:26]
        elif len(values) == 14:
            arm_q = values
        else:
            return

        self._last_arm_joint_positions = [float(v) for v in arm_q]

    def _leju_claw_state_cb(self, msg) -> None:
        data = getattr(msg, "data", None)
        positions = getattr(data, "position", None) if data is not None else None
        if positions is None or len(positions) < 2:
            return
        self._last_left_gripper_observed = float(positions[0])
        self._last_right_gripper_observed = float(positions[1])

    def arm_reset(self, wait: float = 2.0) -> None:
        msg = armTargetPoses()
        msg.times = [max(0.1, float(wait))]
        msg.values = [0.0] * 14
        with self._arm_lock:
            self._arm_target_pub.publish(msg)
        if wait > 0:
            time.sleep(wait)

    def set_arm_mode(self, mode: int, wait: float = 0.2) -> bool:
        req = changeArmCtrlModeRequest()
        req.control_mode = int(mode)
        with self._arm_lock:
            try:
                res = self._arm_mode_srv(req)
                ok = self._service_ok(res)
                if not ok:
                    rospy.logwarn("Failed to set arm mode %s: %s", mode, self._service_message(res))
                    return False
            except rospy.ServiceException as exc:
                rospy.logwarn("Failed to call /arm_traj_change_mode: %s", exc)
                return False
        if wait > 0:
            time.sleep(wait)
        return True

    def set_fixed_arm_mode(self, wait: float = 0.2) -> None:
        self.set_arm_mode(2, wait=wait)

    def set_auto_swing_arm_mode(self, wait: float = 0.2) -> bool:
        return self.set_arm_mode(1, wait=wait)

    def prepare_vr_mode(self, reset_first: bool = True) -> None:
        if reset_first:
            self.arm_reset(wait=2.0)
        self.set_fixed_arm_mode(wait=0.3)

    def restore_after_vr(
        self,
        arm_wait: float = 2.0,
        arm_mode: int = 1,
        gripper_value: Optional[float] = 0.0,
    ) -> bool:
        ok = True
        if gripper_value is not None:
            ok = self.set_gripper(gripper_value, gripper_value, wait=False) and ok
        self.arm_reset(wait=arm_wait)
        ok = self.set_arm_mode(arm_mode, wait=0.3) and ok
        return ok

    def move_to_arm_pose_direct(
        self,
        left_pose: ArmPose,
        right_pose: ArmPose,
        frame: str = "world",
    ) -> bool:
        seed_q_arm = self.get_last_arm_command_positions_or_none() or self.get_last_arm_joint_positions_or_none()
        q_arm = self.solve_arm_pose_direct(left_pose, right_pose, frame=frame)
        if q_arm is None:
            return False
        q_arm = self._smooth_arm_joint_command(q_arm, seed_q_arm)
        return self.publish_arm_joint_positions_rad(q_arm)

    def _smooth_arm_joint_command(
        self,
        q_arm: Sequence[float],
        seed_q_arm: Optional[Sequence[float]] = None,
    ) -> List[float]:
        target = _as_float_list(q_arm, 14, "q_arm")

        if self._last_arm_command_positions is not None:
            prev = list(self._last_arm_command_positions[:14])
        elif seed_q_arm is not None and len(seed_q_arm) >= 14:
            prev = [float(v) for v in seed_q_arm[:14]]
        else:
            self._last_arm_command_positions = target
            return target

        alpha = self.arm_joint_smooth_alpha
        if alpha >= 0.999 and self.arm_max_step_rad <= 1e-9:
            smoothed = target
        else:
            smoothed = []
            for old, new in zip(prev, target):
                candidate = old + alpha * (new - old)
                if self.arm_max_step_rad > 1e-9:
                    delta = candidate - old
                    if delta > self.arm_max_step_rad:
                        candidate = old + self.arm_max_step_rad
                    elif delta < -self.arm_max_step_rad:
                        candidate = old - self.arm_max_step_rad
                smoothed.append(candidate)

        self._last_arm_command_positions = smoothed
        self._last_arm_joint_positions = smoothed
        return smoothed

    def solve_arm_pose_direct(
        self,
        left_pose: ArmPose,
        right_pose: ArmPose,
        frame: str = "world",
    ) -> Optional[List[float]]:
        frame_key = frame.lower().strip()
        if frame_key not in ("world", "world_frame", "worldframe"):
            raise ValueError(f"Unsupported frame: {frame}")

        left_ros_pose = self._make_ros_pose_with_offset(left_pose, "left")
        right_ros_pose = self._make_ros_pose_with_offset(right_pose, "right")

        req = twoArmHandPoseCmd()
        req.use_custom_ik_param = False
        q0 = self.get_last_arm_command_positions_or_none() or self.get_last_arm_joint_positions_or_none()
        req.joint_angles_as_q0 = q0 is not None
        if q0 is not None:
            req.hand_poses.left_pose.joint_angles = q0[:7]
            req.hand_poses.right_pose.joint_angles = q0[7:14]
        req.hand_poses.left_pose.pos_xyz = left_ros_pose.position
        req.hand_poses.left_pose.quat_xyzw = left_ros_pose.orientation_xyzw
        req.hand_poses.left_pose.elbow_pos_xyz = [0.0, 0.0, 0.0]
        req.hand_poses.right_pose.pos_xyz = right_ros_pose.position
        req.hand_poses.right_pose.quat_xyzw = right_ros_pose.orientation_xyzw
        req.hand_poses.right_pose.elbow_pos_xyz = [0.0, 0.0, 0.0]

        with self._arm_lock:
            try:
                res = self._ik_srv(req)
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(1.0, "Failed to call /ik/two_arm_hand_pose_cmd_srv: %s", exc)
                return None

            if not getattr(res, "success", False):
                rospy.logwarn_throttle(1.0, "Arm IK failed: %s", self._service_message(res))
                return None

            q_arm = [float(v) for v in getattr(res, "q_arm", [])]
            if len(q_arm) < 14:
                hand_poses = getattr(res, "hand_poses", None)
                left_angles = getattr(getattr(hand_poses, "left_pose", None), "joint_angles", [])
                right_angles = getattr(getattr(hand_poses, "right_pose", None), "joint_angles", [])
                q_arm = [float(v) for v in list(left_angles) + list(right_angles)]
                if len(q_arm) < 14:
                    rospy.logwarn_throttle(1.0, "Arm IK returned %d joints, expected 14.", len(q_arm))
                    return None

            self._last_arm_joint_positions = q_arm[:14]
            return q_arm[:14]

    def publish_arm_joint_positions_rad(self, q_arm: Sequence[float]) -> bool:
        q = _as_float_list(q_arm, 14, "q_arm")
        return self.publish_arm_joint_positions_deg([math.degrees(v) for v in q])

    def publish_arm_joint_positions_deg(self, q_arm_deg: Sequence[float]) -> bool:
        q = _as_float_list(q_arm_deg, 14, "q_arm_deg")
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = [f"arm_joint_{i}" for i in range(1, 15)]
        msg.position = q
        self._arm_traj_pub.publish(msg)
        return True

    def get_last_arm_joint_positions_or_none(self) -> Optional[List[float]]:
        if self._last_arm_joint_positions is None:
            return None
        if len(self._last_arm_joint_positions) < 14:
            return None
        return list(self._last_arm_joint_positions[:14])

    def get_last_arm_command_positions_or_none(self) -> Optional[List[float]]:
        if self._last_arm_command_positions is None:
            return None
        if len(self._last_arm_command_positions) < 14:
            return None
        return list(self._last_arm_command_positions[:14])

    def get_arm_joint_positions(self) -> List[float]:
        q_arm = self.get_last_arm_joint_positions_or_none()
        if q_arm is None:
            raise RuntimeError("No /sensors_data_raw arm joint state has been received yet.")
        return q_arm

    @staticmethod
    def _try_extract_pose_obj(pose_obj) -> Optional[ArmPose]:
        if pose_obj is None:
            return None

        if hasattr(pose_obj, "position") and hasattr(pose_obj, "orientation"):
            pos = list(getattr(pose_obj, "position"))
            quat = list(getattr(pose_obj, "orientation"))
            if len(pos) == 3 and len(quat) == 4:
                return ArmPose(
                    position=[float(v) for v in pos],
                    orientation_xyzw=[float(v) for v in quat],
                )

        if hasattr(pose_obj, "pos_xyz") and hasattr(pose_obj, "quat_xyzw"):
            pos = list(getattr(pose_obj, "pos_xyz"))
            quat = list(getattr(pose_obj, "quat_xyzw"))
            if len(pos) == 3 and len(quat) == 4:
                return ArmPose(
                    position=[float(v) for v in pos],
                    orientation_xyzw=[float(v) for v in quat],
                )

        if isinstance(pose_obj, dict):
            pos = pose_obj.get("position", pose_obj.get("pos_xyz", None))
            quat = pose_obj.get("orientation", pose_obj.get("quat_xyzw", None))
            if pos is not None and quat is not None and len(pos) == 3 and len(quat) == 4:
                return ArmPose(
                    position=[float(v) for v in pos],
                    orientation_xyzw=[float(v) for v in quat],
                )

        if isinstance(pose_obj, (list, tuple)) and len(pose_obj) == 7:
            vals = [float(v) for v in pose_obj]
            return ArmPose(position=vals[:3], orientation_xyzw=vals[3:])

        return None

    def get_current_fk_pose(self):
        try:
            curr_q = self.get_arm_joint_positions()
        except RuntimeError:
            return None, None

        with self._arm_lock:
            try:
                res = self._fk_srv(curr_q)
            except rospy.ServiceException as exc:
                rospy.logwarn("Failed to call /ik/fk_srv: %s", exc)
                return None, None

        if not getattr(res, "success", False):
            return None, None

        hand_poses = getattr(res, "hand_poses", None)
        if hand_poses is None:
            return None, None

        left = self._try_extract_pose_obj(getattr(hand_poses, "left_pose", None))
        right = self._try_extract_pose_obj(getattr(hand_poses, "right_pose", None))
        return left, right

    @staticmethod
    def clamp_gripper_value(v: float) -> int:
        return int(round(max(0.0, min(100.0, float(v)))))

    def set_gripper(
        self,
        left_value: Optional[float] = None,
        right_value: Optional[float] = None,
        wait: bool = False,
        timeout: float = 1.0,
    ) -> bool:
        with self._claw_lock:
            if left_value is None and right_value is None:
                return True

            left_target = None
            right_target = None
            if left_value is not None:
                left_target = float(self.clamp_gripper_value(left_value))
            elif self._last_left_gripper_cmd is not None:
                left_target = float(self._last_left_gripper_cmd)
            elif self._last_left_gripper_observed is not None:
                left_target = float(self.clamp_gripper_value(self._last_left_gripper_observed))

            if right_value is not None:
                right_target = float(self.clamp_gripper_value(right_value))
            elif self._last_right_gripper_cmd is not None:
                right_target = float(self._last_right_gripper_cmd)
            elif self._last_right_gripper_observed is not None:
                right_target = float(self.clamp_gripper_value(self._last_right_gripper_observed))

            names = []
            positions = []
            if left_target is not None:
                names.append("left_claw")
                positions.append(left_target)
            if right_target is not None:
                names.append("right_claw")
                positions.append(right_target)

            req = controlLejuClawRequest()
            req.data.name = names
            req.data.position = positions
            req.data.velocity = [50.0] * len(names)
            req.data.effort = [1.0] * len(names)

            try:
                res = self._claw_srv(req)
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(1.0, "Failed to call /control_robot_leju_claw: %s", exc)
                return False

            ok = self._service_ok(res)
            if not ok:
                rospy.logwarn_throttle(1.0, "Leju claw control failed: %s", self._service_message(res))
                return False

            if wait:
                time.sleep(max(0.0, float(timeout)))
            return True

    def maybe_set_gripper(
        self,
        left_value: Optional[float],
        right_value: Optional[float],
        deadband: float = 1.0,
        min_interval: float = 1.0 / 20.0,
    ) -> bool:
        now = time.time()

        send_left = False
        send_right = False

        if left_value is not None:
            left_value = self.clamp_gripper_value(left_value)
            left_ready = now - self._last_left_gripper_send_time >= min_interval
            changed = self._last_left_gripper_cmd is None or abs(left_value - self._last_left_gripper_cmd) >= deadband
            if left_ready and changed:
                send_left = True

        if right_value is not None:
            right_value = self.clamp_gripper_value(right_value)
            right_ready = now - self._last_right_gripper_send_time >= min_interval
            changed = self._last_right_gripper_cmd is None or abs(right_value - self._last_right_gripper_cmd) >= deadband
            if right_ready and changed:
                send_right = True

        if not send_left and not send_right:
            return True

        ok = self.set_gripper(
            left_value=left_value if send_left else None,
            right_value=right_value if send_right else None,
            wait=False,
        )
        if ok:
            if send_left:
                self._last_left_gripper_cmd = left_value
                self._last_left_gripper_send_time = now
            if send_right:
                self._last_right_gripper_cmd = right_value
                self._last_right_gripper_send_time = now
        return ok
