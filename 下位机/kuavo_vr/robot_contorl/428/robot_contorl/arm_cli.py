#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Kuavo VR arm + gripper CLI (direct end-effector pose control)"
    )
    parser.add_argument("--host", type=str, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--port", type=int, default=None, help=argparse.SUPPRESS)
    parser.add_argument(
        "--sdk-quat-order",
        type=str,
        default="xyzw",
        choices=["xyzw", "wxyz"],
        help="Quaternion order expected by SDK pose interface",
    )

    subparsers = parser.add_subparsers(dest="cmd", required=True)

    subparsers.add_parser("reset", help="Reset arms")
    subparsers.add_parser("fixed", help="Set fixed arm mode")

    restore = subparsers.add_parser("restore", help="Restore arms/claws after VR control")
    restore.add_argument("--arm-wait", type=float, default=2.0, help="Seconds to wait for arm reset motion")
    restore.add_argument("--arm-mode", type=int, default=1, help="Arm mode after restore: 1=auto_swing_arm, 0=keep_pose")
    restore.add_argument("--gripper-value", type=float, default=0.0, help="Gripper value after restore, 0=open, 100=closed")
    restore.add_argument("--no-gripper", action="store_true", help="Do not command grippers during restore")

    prep = subparsers.add_parser("vr_prepare", help="Prepare robot for VR control")
    prep.add_argument("--no-reset", action="store_true", help="Do not reset before fixed mode")

    vr = subparsers.add_parser("vr", help="Start ROS bridge for VR control")
    vr.add_argument("--left-topic", type=str, default="/vr/left_wrist")
    vr.add_argument("--right-topic", type=str, default="/vr/right_wrist")
    vr.add_argument(
        "--msg-type",
        type=str,
        default="pose_stamped",
        choices=["pose", "pose_stamped", "transform_stamped"],
        help="Message type of wrist pose topics",
    )

    vr.add_argument("--left-gripper-topic", type=str, default="/vr/left_gripper")
    vr.add_argument("--right-gripper-topic", type=str, default="/vr/right_gripper")
    vr.add_argument("--disable-gripper", action="store_true", help="Disable gripper control")
    vr.add_argument(
        "--gripper-msg-type",
        type=str,
        default="float32",
        choices=["float32", "float64", "int32"],
        help="ROS message type of gripper topics",
    )

    vr.add_argument("--control-hz", type=float, default=30.0)
    vr.add_argument("--publish-hz", type=float, default=100.0, help=argparse.SUPPRESS)
    vr.add_argument(
        "--arm-interp-time",
        type=float,
        default=0.06,
        help=argparse.SUPPRESS,
    )
    vr.add_argument(
        "--tracking-mode",
        type=str,
        default="relative",
        choices=["relative", "direct"],
        help=argparse.SUPPRESS,
    )
    vr.add_argument(
        "--orientation-mode",
        type=str,
        default="hold",
        choices=["hold", "relative", "direct"],
        help=argparse.SUPPRESS,
    )
    vr.add_argument("--vr-position-scale", type=float, default=1.0, help=argparse.SUPPRESS)
    vr.add_argument("--max-position-delta", type=float, default=0.35, help=argparse.SUPPRESS)
    vr.add_argument("--smooth-alpha", type=float, default=0.35)
    vr.add_argument(
        "--arm-joint-smooth-alpha",
        type=float,
        default=0.55,
        help="Joint command smoothing alpha after IK; 1 disables low-pass smoothing",
    )
    vr.add_argument(
        "--arm-max-step-deg",
        type=float,
        default=6.0,
        help="Maximum joint command change per control tick in degrees; 0 disables this limit",
    )
    vr.add_argument("--reset-first", action="store_true")
    vr.add_argument("--no-fixed-mode", action="store_true")
    vr.add_argument("--no-restore-on-exit", action="store_true", help="Do not reset arms and restore auto swing mode when VR exits")
    vr.add_argument("--restore-arm-mode", type=int, default=1, help="Arm mode after VR exits: 1=auto_swing_arm, 0=keep_pose")
    vr.add_argument("--restore-gripper-value", type=float, default=0.0, help="Gripper value after VR exits, 0=open, 100=closed")

    vr.add_argument(
        "--pose-frame",
        type=str,
        default="world",
        choices=["world"],
        help="Frame used by end-effector pose control",
    )

    vr.add_argument(
        "--left-quat-offset",
        type=str,
        default="0,0,0,1",
        help="left wrist quaternion offset in xyzw, e.g. 0,-0.7071,0,0.7071",
    )
    vr.add_argument(
        "--right-quat-offset",
        type=str,
        default="0,0,0,1",
        help="right wrist quaternion offset in xyzw, e.g. 0,-0.7071,0,0.7071",
    )

    vr.add_argument(
        "--gripper-scale",
        type=float,
        default=100.0,
        help="Multiply incoming gripper scalar by this value when --gripper-input-mode=scaled",
    )
    vr.add_argument(
        "--gripper-input-mode",
        type=str,
        default="ten",
        choices=["auto", "unit", "ten", "percent", "scaled"],
        help="ten maps VR gripper 0..10 to robot gripper 0..100",
    )
    vr.add_argument(
        "--gripper-deadband",
        type=float,
        default=1.0,
        help="Only send new gripper command when change exceeds this threshold",
    )
    vr.add_argument(
        "--gripper-hz",
        type=float,
        default=20.0,
        help="Max gripper command rate",
    )

    return parser


def parse_xyzw(text: str):
    vals = [float(x.strip()) for x in text.split(",") if x.strip() != ""]
    if len(vals) != 4:
        raise ValueError(f"Expected 4 comma-separated values, got {len(vals)}: {text}")
    return vals


def main():
    parser = build_parser()
    args = parser.parse_args()

    if args.cmd == "vr":
        import sys
        import ros_bridge

        sys.argv = [
            "ros_bridge.py",
            "--sdk-quat-order", args.sdk_quat_order,
            "--left-topic", args.left_topic,
            "--right-topic", args.right_topic,
            "--msg-type", args.msg_type,
            "--control-hz", str(args.control_hz),
            "--smooth-alpha", str(args.smooth_alpha),
            "--arm-joint-smooth-alpha", str(args.arm_joint_smooth_alpha),
            "--arm-max-step-deg", str(args.arm_max_step_deg),
            "--pose-frame", args.pose_frame,
            "--left-quat-offset", args.left_quat_offset,
            "--right-quat-offset", args.right_quat_offset,
            "--gripper-msg-type", args.gripper_msg_type,
            "--gripper-input-mode", args.gripper_input_mode,
            "--gripper-scale", str(args.gripper_scale),
            "--gripper-deadband", str(args.gripper_deadband),
            "--gripper-hz", str(args.gripper_hz),
            "--restore-arm-mode", str(args.restore_arm_mode),
            "--restore-gripper-value", str(args.restore_gripper_value),
        ]

        if not args.disable_gripper:
            sys.argv += [
                "--left-gripper-topic", args.left_gripper_topic,
                "--right-gripper-topic", args.right_gripper_topic,
            ]
        else:
            sys.argv.append("--disable-gripper")

        if args.reset_first:
            sys.argv.append("--reset-first")
        if args.no_fixed_mode:
            sys.argv.append("--no-fixed-mode")
        if args.no_restore_on_exit:
            sys.argv.append("--no-restore-on-exit")

        ros_bridge.main()
        return

    from robot_core import KuavoDirectCore

    core = KuavoDirectCore(
        sdk_quat_order=args.sdk_quat_order,
        auto_reset=False,
    )

    if args.cmd == "reset":
        core.arm_reset(wait=2.0)
        print("[OK] arm_reset done.")
        return

    if args.cmd == "restore":
        ok = core.restore_after_vr(
            arm_wait=args.arm_wait,
            arm_mode=args.arm_mode,
            gripper_value=None if args.no_gripper else args.gripper_value,
        )
        if ok:
            print("[OK] restore done.")
        else:
            print("[WARN] restore finished with warnings.")
        return

    if args.cmd == "fixed":
        core.set_fixed_arm_mode(wait=0.2)
        print("[OK] set_fixed_arm_mode done.")
        return

    if args.cmd == "vr_prepare":
        core.prepare_vr_mode(reset_first=not args.no_reset)
        print("[OK] VR mode prepared.")
        return


if __name__ == "__main__":
    main()
