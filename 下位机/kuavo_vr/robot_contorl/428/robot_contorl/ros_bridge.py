#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import threading

import rospy
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from std_msgs.msg import Float32, Float64, Int32

from robot_core import (
    ArmPose,
    KuavoDirectCore,
    lerp_quat_xyzw,
    lerp_vec,
)


class RosArmBridge:
    def __init__(
        self,
        host: str = "192.168.26.12",
        port: int = 9090,
        left_topic: str = "/vr/left_wrist",
        right_topic: str = "/vr/right_wrist",
        msg_type: str = "pose_stamped",
        control_hz: float = 30.0,
        publish_hz: float = 100.0,
        arm_interp_time: float = 0.06,
        smooth_alpha: float = 0.35,
        arm_joint_smooth_alpha: float = 0.55,
        arm_max_step_deg: float = 6.0,
        sdk_quat_order: str = "xyzw",
        pose_frame: str = "world",
        reset_first: bool = False,
        enter_fixed_mode: bool = True,
        left_quat_offset=None,
        right_quat_offset=None,
        left_gripper_topic: str = "/vr/left_gripper",
        right_gripper_topic: str = "/vr/right_gripper",
        enable_gripper: bool = True,
        gripper_msg_type: str = "float32",
        gripper_input_mode: str = "ten",
        gripper_scale: float = 100.0,
        gripper_deadband: float = 1.0,
        gripper_hz: float = 20.0,
        restore_on_exit: bool = True,
        restore_arm_mode: int = 1,
        restore_gripper_value: float = 0.0,
    ) -> None:
        self.control_hz = float(control_hz)
        self.publish_hz = float(publish_hz)
        self.arm_interp_time = float(arm_interp_time)
        self.smooth_alpha = max(0.0, min(1.0, float(smooth_alpha)))
        self.arm_joint_smooth_alpha = max(0.0, min(1.0, float(arm_joint_smooth_alpha)))
        self.arm_max_step_deg = max(0.0, float(arm_max_step_deg))
        self.pose_frame = pose_frame.lower().strip()

        self.enable_gripper = bool(enable_gripper)
        self.gripper_msg_type = gripper_msg_type.lower().strip()
        self.gripper_input_mode = gripper_input_mode.lower().strip()
        self.gripper_scale = float(gripper_scale)
        self.gripper_deadband = float(gripper_deadband)
        self.gripper_hz = float(gripper_hz)
        self.restore_on_exit = bool(restore_on_exit)
        self.restore_arm_mode = int(restore_arm_mode)
        self.restore_gripper_value = float(restore_gripper_value)
        self._restore_done = False

        if self.gripper_msg_type not in ("float32", "float64", "int32"):
            raise ValueError("gripper_msg_type must be one of: float32 / float64 / int32")
        if self.gripper_input_mode not in ("auto", "unit", "ten", "percent", "scaled"):
            raise ValueError("gripper_input_mode must be one of: auto / unit / ten / percent / scaled")
        if self.gripper_hz < 5.0:
            rospy.logwarn(
                "gripper_hz=%.3f is very low; %.3f seconds between claw commands. Use 20 for smooth control.",
                self.gripper_hz,
                1.0 / max(1e-6, self.gripper_hz),
            )
        if self.gripper_deadband > 3.0:
            rospy.logwarn(
                "gripper_deadband=%.3f is high; small claw movements will be ignored. Use 1 for smooth control.",
                self.gripper_deadband,
            )

        self.core = KuavoDirectCore(
            host=host,
            port=port,
            sdk_quat_order=sdk_quat_order,
            auto_reset=False,
            left_quat_offset_xyzw=left_quat_offset,
            right_quat_offset_xyzw=right_quat_offset,
            arm_joint_smooth_alpha=self.arm_joint_smooth_alpha,
            arm_max_step_deg=self.arm_max_step_deg,
        )

        self._lock = threading.Lock()
        self.left_target = None
        self.right_target = None
        self.left_ready = False
        self.right_ready = False

        self.left_gripper_raw = None
        self.right_gripper_raw = None
        self.left_gripper_type = None
        self.right_gripper_type = None
        self._gripper_worker_stop = False
        self._gripper_pending_available = False
        self._gripper_pending_left = None
        self._gripper_pending_right = None
        self._gripper_cond = threading.Condition()
        self._gripper_worker = None

        if enter_fixed_mode:
            if reset_first:
                self.core.prepare_vr_mode(reset_first=True)
            else:
                self.core.set_fixed_arm_mode(wait=0.3)
        elif reset_first:
            self.core.arm_reset(wait=2.0)

        msg_type = msg_type.lower().strip()
        if msg_type == "pose":
            rospy.Subscriber(left_topic, Pose, self._left_pose_cb, queue_size=1, tcp_nodelay=True)
            rospy.Subscriber(right_topic, Pose, self._right_pose_cb, queue_size=1, tcp_nodelay=True)
        elif msg_type == "pose_stamped":
            rospy.Subscriber(left_topic, PoseStamped, self._left_pose_stamped_cb, queue_size=1, tcp_nodelay=True)
            rospy.Subscriber(right_topic, PoseStamped, self._right_pose_stamped_cb, queue_size=1, tcp_nodelay=True)
        elif msg_type == "transform_stamped":
            rospy.Subscriber(left_topic, TransformStamped, self._left_tf_cb, queue_size=1, tcp_nodelay=True)
            rospy.Subscriber(right_topic, TransformStamped, self._right_tf_cb, queue_size=1, tcp_nodelay=True)
        else:
            raise ValueError("msg_type must be one of: pose / pose_stamped / transform_stamped")

        if self.enable_gripper:
            if self.gripper_msg_type == "float32":
                rospy.Subscriber(left_gripper_topic, Float32, self._left_gripper_cb_float32, queue_size=1, tcp_nodelay=True)
                rospy.Subscriber(right_gripper_topic, Float32, self._right_gripper_cb_float32, queue_size=1, tcp_nodelay=True)
            elif self.gripper_msg_type == "float64":
                rospy.Subscriber(left_gripper_topic, Float64, self._left_gripper_cb_float64, queue_size=1, tcp_nodelay=True)
                rospy.Subscriber(right_gripper_topic, Float64, self._right_gripper_cb_float64, queue_size=1, tcp_nodelay=True)
            else:
                rospy.Subscriber(left_gripper_topic, Int32, self._left_gripper_cb_int32, queue_size=1, tcp_nodelay=True)
                rospy.Subscriber(right_gripper_topic, Int32, self._right_gripper_cb_int32, queue_size=1, tcp_nodelay=True)
            self._start_gripper_worker()

        rospy.on_shutdown(self._restore_after_vr_once)

        rospy.loginfo("RosArmBridge initialized.")
        rospy.loginfo(
            "left_topic=%s right_topic=%s msg_type=%s pose_frame=%s control_hz=%.1f arm_joint_smooth_alpha=%.2f arm_max_step_deg=%.2f enable_gripper=%s",
            left_topic, right_topic, msg_type, self.pose_frame, self.control_hz,
            self.arm_joint_smooth_alpha, self.arm_max_step_deg, self.enable_gripper
        )

    @staticmethod
    def _pose_from_pose_msg(msg: Pose) -> ArmPose:
        return ArmPose(
            position=[msg.position.x, msg.position.y, msg.position.z],
            orientation_xyzw=[
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w,
            ],
        )

    @staticmethod
    def _pose_from_pose_stamped_msg(msg: PoseStamped) -> ArmPose:
        return ArmPose(
            position=[msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
            orientation_xyzw=[
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ],
        )

    @staticmethod
    def _pose_from_tf_msg(msg: TransformStamped) -> ArmPose:
        return ArmPose(
            position=[
                msg.transform.translation.x,
                msg.transform.translation.y,
                msg.transform.translation.z,
            ],
            orientation_xyzw=[
                msg.transform.rotation.x,
                msg.transform.rotation.y,
                msg.transform.rotation.z,
                msg.transform.rotation.w,
            ],
        )

    def _update_left(self, new_pose: ArmPose) -> None:
        with self._lock:
            if self.left_target is None or self.smooth_alpha >= 0.999:
                self.left_target = new_pose
            else:
                self.left_target = ArmPose(
                    position=lerp_vec(self.left_target.position, new_pose.position, self.smooth_alpha),
                    orientation_xyzw=lerp_quat_xyzw(
                        self.left_target.orientation_xyzw,
                        new_pose.orientation_xyzw,
                        self.smooth_alpha,
                    ),
                )
            self.left_ready = True

    def _update_right(self, new_pose: ArmPose) -> None:
        with self._lock:
            if self.right_target is None or self.smooth_alpha >= 0.999:
                self.right_target = new_pose
            else:
                self.right_target = ArmPose(
                    position=lerp_vec(self.right_target.position, new_pose.position, self.smooth_alpha),
                    orientation_xyzw=lerp_quat_xyzw(
                        self.right_target.orientation_xyzw,
                        new_pose.orientation_xyzw,
                        self.smooth_alpha,
                    ),
                )
            self.right_ready = True

    def _left_pose_cb(self, msg: Pose) -> None:
        self._update_left(self._pose_from_pose_msg(msg))

    def _right_pose_cb(self, msg: Pose) -> None:
        self._update_right(self._pose_from_pose_msg(msg))

    def _left_pose_stamped_cb(self, msg: PoseStamped) -> None:
        self._update_left(self._pose_from_pose_stamped_msg(msg))

    def _right_pose_stamped_cb(self, msg: PoseStamped) -> None:
        self._update_right(self._pose_from_pose_stamped_msg(msg))

    def _left_tf_cb(self, msg: TransformStamped) -> None:
        self._update_left(self._pose_from_tf_msg(msg))

    def _right_tf_cb(self, msg: TransformStamped) -> None:
        self._update_right(self._pose_from_tf_msg(msg))

    def _set_left_gripper_raw(self, v: float, msg_type: str):
        with self._lock:
            self.left_gripper_raw = float(v)
            self.left_gripper_type = msg_type
        self._enqueue_latest_gripper_command()

    def _set_right_gripper_raw(self, v: float, msg_type: str):
        with self._lock:
            self.right_gripper_raw = float(v)
            self.right_gripper_type = msg_type
        self._enqueue_latest_gripper_command()

    def _left_gripper_cb_float32(self, msg: Float32):
        self._set_left_gripper_raw(msg.data, "float32")

    def _right_gripper_cb_float32(self, msg: Float32):
        self._set_right_gripper_raw(msg.data, "float32")

    def _left_gripper_cb_float64(self, msg: Float64):
        self._set_left_gripper_raw(msg.data, "float64")

    def _right_gripper_cb_float64(self, msg: Float64):
        self._set_right_gripper_raw(msg.data, "float64")

    def _left_gripper_cb_int32(self, msg: Int32):
        self._set_left_gripper_raw(msg.data, "int32")

    def _right_gripper_cb_int32(self, msg: Int32):
        self._set_right_gripper_raw(msg.data, "int32")

    def _convert_gripper_value(self, raw_val, msg_type=None):
        if raw_val is None:
            return None

        raw = float(raw_val)
        mode = self.gripper_input_mode

        if mode == "unit":
            value = raw * 100.0
        elif mode == "ten":
            value = raw * 10.0
        elif mode == "percent":
            value = raw
        elif mode == "scaled":
            value = raw * self.gripper_scale
        else:
            if msg_type == "int32":
                value = raw * 100.0 if raw in (0.0, 1.0) else raw
            else:
                value = raw * 100.0 if 0.0 <= raw <= 1.0 else raw

        return max(0.0, min(100.0, value))

    def _restore_after_vr_once(self) -> None:
        if not self.restore_on_exit or self._restore_done:
            return
        self._restore_done = True
        self._stop_gripper_worker()
        rospy.loginfo("Restoring arm/claw state after VR control.")
        ok = self.core.restore_after_vr(
            arm_wait=2.0,
            arm_mode=self.restore_arm_mode,
            gripper_value=self.restore_gripper_value if self.enable_gripper else None,
        )
        if not ok:
            rospy.logwarn("Failed to fully restore arm/claw state after VR control.")

    def _start_gripper_worker(self) -> None:
        self._gripper_worker = threading.Thread(
            target=self._gripper_worker_loop,
            name="kuavo_gripper_worker",
            daemon=True,
        )
        self._gripper_worker.start()

    def _stop_gripper_worker(self) -> None:
        with self._gripper_cond:
            self._gripper_worker_stop = True
            self._gripper_cond.notify_all()

        if self._gripper_worker is not None and self._gripper_worker.is_alive():
            self._gripper_worker.join(timeout=1.0)

    def _enqueue_gripper_command(self, left_cmd, right_cmd) -> None:
        if left_cmd is None and right_cmd is None:
            return

        with self._gripper_cond:
            self._gripper_pending_left = left_cmd
            self._gripper_pending_right = right_cmd
            self._gripper_pending_available = True
            self._gripper_cond.notify()

    def _enqueue_latest_gripper_command(self) -> None:
        if not self.enable_gripper:
            return

        with self._lock:
            left_raw = self.left_gripper_raw
            right_raw = self.right_gripper_raw
            left_type = self.left_gripper_type
            right_type = self.right_gripper_type

        left_cmd = self._convert_gripper_value(left_raw, left_type)
        right_cmd = self._convert_gripper_value(right_raw, right_type)
        self._enqueue_gripper_command(left_cmd, right_cmd)

    def _gripper_worker_loop(self) -> None:
        while not rospy.is_shutdown():
            with self._gripper_cond:
                while (
                    not self._gripper_pending_available
                    and not self._gripper_worker_stop
                    and not rospy.is_shutdown()
                ):
                    self._gripper_cond.wait(timeout=0.1)

                if self._gripper_worker_stop or rospy.is_shutdown():
                    return

                left_cmd = self._gripper_pending_left
                right_cmd = self._gripper_pending_right
                self._gripper_pending_left = None
                self._gripper_pending_right = None
                self._gripper_pending_available = False

            ok = self.core.maybe_set_gripper(
                left_value=left_cmd,
                right_value=right_cmd,
                deadband=self.gripper_deadband,
                min_interval=1.0 / max(1e-6, self.gripper_hz),
            )
            if not ok:
                rospy.logwarn_throttle(1.0, "Gripper control failed.")

    def run(self) -> None:
        cmd_rate = rospy.Rate(self.control_hz)

        try:
            while not rospy.is_shutdown():
                with self._lock:
                    left_ok = self.left_ready and self.left_target is not None
                    right_ok = self.right_ready and self.right_target is not None
                    left_pose = self.left_target
                    right_pose = self.right_target

                if left_ok and right_ok:
                    ok = self.core.move_to_arm_pose_direct(
                        left_pose=left_pose,
                        right_pose=right_pose,
                        frame=self.pose_frame,
                    )
                    if not ok:
                        rospy.logwarn_throttle(1.0, "Direct arm pose control failed.")

                cmd_rate.sleep()
        except rospy.ROSInterruptException:
            pass
        finally:
            self._stop_gripper_worker()
            self._restore_after_vr_once()


def parse_quat_offset(text: str):
    vals = [float(x.strip()) for x in text.split(",") if x.strip() != ""]
    if len(vals) != 4:
        raise ValueError(f"Quaternion offset must have 4 comma-separated values, got: {text}")
    return vals


def build_argparser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", type=str, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--port", type=int, default=None, help=argparse.SUPPRESS)

    parser.add_argument("--left-topic", type=str, default="/vr/left_wrist")
    parser.add_argument("--right-topic", type=str, default="/vr/right_wrist")
    parser.add_argument(
        "--msg-type",
        type=str,
        default="pose_stamped",
        choices=["pose", "pose_stamped", "transform_stamped"],
    )

    parser.add_argument("--left-gripper-topic", type=str, default="/vr/left_gripper")
    parser.add_argument("--right-gripper-topic", type=str, default="/vr/right_gripper")
    parser.add_argument("--disable-gripper", action="store_true")
    parser.add_argument(
        "--gripper-msg-type",
        type=str,
        default="float32",
        choices=["float32", "float64", "int32"],
    )

    parser.add_argument("--control-hz", type=float, default=30.0)
    parser.add_argument("--publish-hz", type=float, default=100.0, help=argparse.SUPPRESS)
    parser.add_argument("--arm-interp-time", type=float, default=0.06, help=argparse.SUPPRESS)
    parser.add_argument(
        "--tracking-mode",
        type=str,
        default="relative",
        choices=["relative", "direct"],
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--orientation-mode",
        type=str,
        default="hold",
        choices=["hold", "relative", "direct"],
        help=argparse.SUPPRESS,
    )
    parser.add_argument("--vr-position-scale", type=float, default=1.0, help=argparse.SUPPRESS)
    parser.add_argument("--max-position-delta", type=float, default=0.35, help=argparse.SUPPRESS)
    parser.add_argument("--smooth-alpha", type=float, default=0.35)
    parser.add_argument("--arm-joint-smooth-alpha", type=float, default=0.55)
    parser.add_argument("--arm-max-step-deg", type=float, default=6.0)

    parser.add_argument(
        "--sdk-quat-order",
        type=str,
        default="xyzw",
        choices=["xyzw", "wxyz"],
    )
    parser.add_argument(
        "--pose-frame",
        type=str,
        default="world",
        choices=["world"],
    )

    parser.add_argument("--left-quat-offset", type=str, default="0,0,0,1")
    parser.add_argument("--right-quat-offset", type=str, default="0,0,0,1")

    parser.add_argument("--reset-first", action="store_true")
    parser.add_argument("--no-fixed-mode", action="store_true")

    parser.add_argument("--gripper-scale", type=float, default=100.0)
    parser.add_argument(
        "--gripper-input-mode",
        type=str,
        default="ten",
        choices=["auto", "unit", "ten", "percent", "scaled"],
    )
    parser.add_argument("--gripper-deadband", type=float, default=1.0)
    parser.add_argument("--gripper-hz", type=float, default=20.0)
    parser.add_argument("--no-restore-on-exit", action="store_true")
    parser.add_argument("--restore-arm-mode", type=int, default=1)
    parser.add_argument("--restore-gripper-value", type=float, default=0.0)

    return parser


def main():
    parser = build_argparser()
    args, _unknown = parser.parse_known_args()

    rospy.init_node("kuavo_arm_gripper_ros_bridge", anonymous=False)

    bridge = RosArmBridge(
        left_topic=args.left_topic,
        right_topic=args.right_topic,
        msg_type=args.msg_type,
        control_hz=args.control_hz,
        publish_hz=args.publish_hz,
        arm_interp_time=args.arm_interp_time,
        smooth_alpha=args.smooth_alpha,
        arm_joint_smooth_alpha=args.arm_joint_smooth_alpha,
        arm_max_step_deg=args.arm_max_step_deg,
        sdk_quat_order=args.sdk_quat_order,
        pose_frame=args.pose_frame,
        reset_first=args.reset_first,
        enter_fixed_mode=not args.no_fixed_mode,
        left_quat_offset=parse_quat_offset(args.left_quat_offset),
        right_quat_offset=parse_quat_offset(args.right_quat_offset),
        left_gripper_topic=args.left_gripper_topic,
        right_gripper_topic=args.right_gripper_topic,
        enable_gripper=not args.disable_gripper,
        gripper_msg_type=args.gripper_msg_type,
        gripper_input_mode=args.gripper_input_mode,
        gripper_scale=args.gripper_scale,
        gripper_deadband=args.gripper_deadband,
        gripper_hz=args.gripper_hz,
        restore_on_exit=not args.no_restore_on_exit,
        restore_arm_mode=args.restore_arm_mode,
        restore_gripper_value=args.restore_gripper_value,
    )
    bridge.run()


if __name__ == "__main__":
    main()
