#!/usr/bin/env python3
from __future__ import annotations

import argparse
import importlib.util
import math
import os
from pathlib import Path
import sys
import time
from typing import Optional

import cv2
import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Float32, Float32MultiArray

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None

from stable_baselines3 import SAC

from week12_sac.env import (
    GRIPPER_INDEX,
    IK_JOINT_NAMES,
    PushEnv,
    ROBOT_JOINT_NAMES,
    WRIST_FLEX_INDEX,
    WRIST_ROLL_INDEX,
)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    if spec is None or spec.loader is None:
        raise ImportError(f"Cannot load module: {path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def resolve_policy(run: str, model_kind: str, explicit_policy: Optional[str]) -> Path:
    if explicit_policy:
        p = Path(explicit_policy).expanduser()
        path = (p if p.is_absolute() else PROJECT_ROOT / p).resolve()
    else:
        candidates = [
            PROJECT_ROOT / "outputs" / run / f"policy_{model_kind}.zip",
            PROJECT_ROOT / "outputs" / f"policy_{model_kind}.zip",
        ]
        path = next((c.resolve() for c in candidates if c.is_file()), candidates[0].resolve())
    if not path.is_file():
        raise FileNotFoundError(f"Policy archive not found: {path}")
    return path


def resolve_vision_model(vis_cfg, vis_dir: Path) -> Path:
    candidates = [
        vis_cfg.path_for("model"),
        vis_dir / "models" / "vision_pose_best.pt",
        vis_dir / "vision_pose_best.pt",
    ]
    for c in candidates:
        if c.is_file():
            return c.resolve()
    raise FileNotFoundError(
        f"YOLO 모델을 찾을 수 없습니다: {vis_dir / 'models' / 'vision_pose_best.pt'}"
    )


class RealPolicyRunner(Node):
    def __init__(
        self,
        *,
        policy_path: Path,
        object_class: str,
        target_class: str,
        rate_hz: float,
        max_steps: int,
        dry_run: bool,
        no_arm: bool,
        enable_torque: bool,
        show_gui: bool,
    ) -> None:
        super().__init__("real_sac_policy_runner")
        self.env = PushEnv()
        self.env.reset(seed=0)
        self.model = SAC.load(str(policy_path), env=self.env, device="cpu")

        self.rate_hz = rate_hz
        self.max_steps = max_steps
        self.dry_run = dry_run
        self.no_arm = no_arm
        self.show_gui = show_gui
        self.object_class = object_class
        self.target_class = target_class

        self.real_qpos: Optional[np.ndarray] = None
        self.previous_action = np.zeros(3, dtype=np.float64)
        self.last_action = np.zeros(3, dtype=np.float64)
        self.step_count = 0
        self.start_time: Optional[float] = None

        self.bus = None
        self.joint_cfg = None
        self._torque_requested = bool(enable_torque and not dry_run and not no_arm)
        self._torque_enabled = False
        self._target_joints: Optional[list[float]] = None
        self._commanded_joints: Optional[list[float]] = None
        self._last_write_time = 0.0

        if self.no_arm:
            self.real_qpos = np.asarray(
                self.env.data.qpos[self.env._joint_qpos_addresses], dtype=np.float64
            ).copy()
            self.get_logger().warning("NO-ARM 모드: 시뮬레이션 초기 관절값으로 실행합니다.")
        else:
            arm_dir = PROJECT_ROOT / "arm_control"
            hw_mod = _load_module("arm_hw", arm_dir / "hardware_interface.py")
            self.joint_cfg = hw_mod.load_joint_config(str(arm_dir / "joints.yaml"))
            self.bus = hw_mod.FeetechBus(self.joint_cfg)
            self.bus.disable_torque()
            self.create_timer(1.0 / max(1.0, self.joint_cfg.publish_hz), self._poll_arm_state)
            self.create_timer(1.0 / max(1.0, self.joint_cfg.control_hz), self._control_arm_step)

        vis_dir = PROJECT_ROOT / "vision_control"
        self.vis_common = _load_module("vision_common_mod", vis_dir / "vision_common.py")
        self.vis_cfg = self.vis_common.load_config(str(vis_dir / "vision.yaml"), root=PROJECT_ROOT)
        self.camera = self.vis_common.open_source(self.vis_cfg)
        yolo_path = resolve_vision_model(self.vis_cfg, vis_dir)
        self.yolo_model = self.vis_common.load_model(yolo_path, self.vis_cfg)

        self.detections: dict[str, dict] = {
            object_class: {"detected": False, "pixel": None, "bbox": None, "stamp": 0.0},
            target_class: {"detected": False, "pixel": None, "bbox": None, "stamp": 0.0},
            "tip": {"detected": False, "pixel": None, "bbox": None, "stamp": 0.0},
        }
        self.latest_vis_frame: Optional[np.ndarray] = None

        self.bridge = CvBridge() if CvBridge is not None else None
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.real_joint_pub = self.create_publisher(JointState, "/real/joint_states", 10)
        self.target_pub = self.create_publisher(JointState, "/joint_targets", 10)
        self.cam_pub = self.create_publisher(Image, "/top_cam", qos_profile_sensor_data)
        self.debug_pub = self.create_publisher(Image, "/vision/debug_image", qos_profile_sensor_data)

        self._det_pubs = {}
        for item in self.vis_cfg.classes:
            cname = item["name"]
            prefix = f"/vision/{cname}"
            self._det_pubs[cname] = {
                "pixel": self.create_publisher(PointStamped, prefix + "/pixel", 10),
                "detected": self.create_publisher(Bool, prefix + "/detected", 10),
                "confidence": self.create_publisher(Float32, prefix + "/confidence", 10),
                "bbox": self.create_publisher(Float32MultiArray, prefix + "/bbox", 10),
            }

        self.create_subscription(Bool, "/safety/torque_enable", self._on_torque_msg, 10)

        cam_hz = max(1.0, float(self.vis_cfg.data["camera"].get("publish_hz", 20.0)))
        self.create_timer(1.0 / cam_hz, self._vision_timer)
        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)

        if self.show_gui:
            self.win_name = "Standard Task - Sim-to-Real Runner"
            cv2.namedWindow(self.win_name, cv2.WINDOW_NORMAL)

        self.get_logger().info(
            f"Loaded policy={policy_path.relative_to(PROJECT_ROOT)} | "
            f"yolo={yolo_path.relative_to(PROJECT_ROOT)} | "
            f"obj={object_class} tgt={target_class} | rate={rate_hz}Hz | "
            f"dry_run={dry_run} | no_arm={no_arm} | torque_req={self._torque_requested}"
        )

    def _on_torque_msg(self, msg: Bool) -> None:
        if not self.no_arm and not self.dry_run:
            self._torque_requested = bool(msg.data)
            self.get_logger().info(f"Torque enable requested: {self._torque_requested}")

    def _poll_arm_state(self) -> None:
        if self.bus is None or self.joint_cfg is None:
            return
        try:
            positions = self.bus.read_positions()
        except Exception as exc:
            self.get_logger().error(f"관절값 읽기 실패: {exc}", throttle_duration_sec=2.0)
            return

        name_to_pos = dict(zip(self.joint_cfg.joint_names, positions))
        if all(name in name_to_pos for name in ROBOT_JOINT_NAMES):
            self.real_qpos = np.asarray([name_to_pos[n] for n in ROBOT_JOINT_NAMES], dtype=np.float64)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_cfg.joint_names)
        msg.position = [float(p) for p in positions]
        self.joint_pub.publish(msg)
        self.real_joint_pub.publish(msg)

    def _control_arm_step(self) -> None:
        if self.bus is None or self.joint_cfg is None:
            return
        if not self._torque_requested or self.dry_run:
            if self._torque_enabled:
                self.bus.disable_torque()
                self._torque_enabled = False
                self._target_joints = None
                self._commanded_joints = None
                self.get_logger().warning("Servo torque disabled")
            return

        if not self._torque_enabled:
            if self.real_qpos is None:
                return
            init_pos = [float(x) for x in self.real_qpos]
            self.bus.write_positions(init_pos, 3000, 30)
            self._torque_enabled = True
            self._target_joints = list(init_pos)
            self._commanded_joints = list(init_pos)
            self._last_write_time = time.monotonic()
            self.get_logger().warning("Servo torque enabled")
            return

        if self._target_joints is None or self._commanded_joints is None:
            return

        dt = 1.0 / max(1.0, self.joint_cfg.control_hz)
        next_cmd = []
        for name, curr, goal in zip(self.joint_cfg.joint_names, self._commanded_joints, self._target_joints):
            max_step = self.joint_cfg.max_vel_rad_s[name] * dt
            err = goal - curr
            next_cmd.append(goal if abs(err) <= max_step else curr + math.copysign(max_step, err))

        now = time.monotonic()
        changed = any(abs(n - o) > 1e-9 for n, o in zip(next_cmd, self._commanded_joints))
        hb_due = (now - self._last_write_time) >= (1.0 / max(1.0, self.joint_cfg.heartbeat_hz))
        if not changed and not hb_due:
            return

        try:
            self.bus.write_positions(next_cmd, 3000, 30)
            self._commanded_joints = list(next_cmd)
            self._last_write_time = now
        except Exception as exc:
            self.get_logger().error(f"관절 목표 쓰기 실패: {exc}", throttle_duration_sec=2.0)

    def _vision_timer(self) -> None:
        ok, raw = self.camera.read()
        if not ok or raw is None:
            self.get_logger().warning("Topcam frame read failed", throttle_duration_sec=2.0)
            return

        frame = self.vis_common.sample_frame(raw, self.vis_cfg)
        preds = self.vis_common.predict(self.yolo_model, frame, self.vis_cfg)
        vis_frame = self.vis_common.draw_detections(frame, preds, self.vis_cfg)
        self.latest_vis_frame = vis_frame

        now_mono = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        for cname in (self.object_class, self.target_class, "tip"):
            det = preds.get(cname)
            if det is not None:
                self.detections[cname]["detected"] = True
                self.detections[cname]["pixel"] = np.asarray(det["point"], dtype=np.float64)
                self.detections[cname]["bbox"] = np.asarray(det["bbox"], dtype=np.float64)
                self.detections[cname]["stamp"] = now_mono
            else:
                self.detections[cname]["detected"] = False

        for cname, pubs in self._det_pubs.items():
            det = preds.get(cname)
            pubs["detected"].publish(Bool(data=det is not None))
            pubs["confidence"].publish(Float32(data=0.0 if det is None else float(det["confidence"])))
            if det is not None:
                pt = PointStamped()
                pt.header.stamp = stamp
                pt.header.frame_id = "top_camera_pixel"
                pt.point.x, pt.point.y = float(det["point"][0]), float(det["point"][1])
                pubs["pixel"].publish(pt)
                pubs["bbox"].publish(Float32MultiArray(data=[float(v) for v in det["bbox"]]))

        if self.bridge is not None:
            cam_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            cam_msg.header.stamp = stamp
            cam_msg.header.frame_id = "top_camera"
            self.cam_pub.publish(cam_msg)

            dbg_msg = self.bridge.cv2_to_imgmsg(vis_frame, encoding="bgr8")
            dbg_msg.header.stamp = stamp
            dbg_msg.header.frame_id = "top_camera"
            self.debug_pub.publish(dbg_msg)

        if self.show_gui:
            self._render_gui()

    def _render_gui(self) -> None:
        canvas = (
            self.latest_vis_frame.copy()
            if self.latest_vis_frame is not None
            else np.zeros((480, 640, 3), dtype=np.uint8)
        )
        elapsed = 0.0 if self.start_time is None else (time.monotonic() - self.start_time)
        obj = self.detections[self.object_class]
        tgt = self.detections[self.target_class]
        obj_str = f"{np.round(obj['pixel'], 1)}" if obj["pixel"] is not None else "Waiting"
        tgt_str = f"{np.round(tgt['pixel'], 1)}" if tgt["pixel"] is not None else "Waiting"
        mode_str = "NO-ARM" if self.no_arm else ("DRY-RUN" if self.dry_run else f"TORQUE={self._torque_enabled}")

        lines = [
            f"[{mode_str}] Step: {self.step_count}/{self.max_steps} | Time: {elapsed:.1f}s / 30.0s",
            f"Obj({self.object_class}): {obj_str} | Tgt({self.target_class}): {tgt_str}",
            f"Action: {np.round(self.last_action, 3)}",
        ]
        cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 86), (0, 0, 0), -1)
        for idx, text in enumerate(lines):
            cv2.putText(canvas, text, (10, 24 + idx * 26), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (0, 255, 140), 2)

        cv2.imshow(self.win_name, canvas)
        if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
            rclpy.shutdown()

    def _sync_mujoco_fk(self) -> None:
        assert self.real_qpos is not None
        self.env.data.qpos[self.env._joint_qpos_addresses] = self.real_qpos
        self.env.data.qvel[:] = 0.0
        mujoco.mj_forward(self.env.model, self.env.data)

    def _apply_joint_command(self, joints_6: np.ndarray) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ROBOT_JOINT_NAMES)
        msg.position = [float(x) for x in joints_6]
        self.target_pub.publish(msg)

        if self.no_arm:
            self.real_qpos = joints_6.copy()
            return

        if self.joint_cfg is not None:
            name_to_cmd = dict(zip(ROBOT_JOINT_NAMES, joints_6))
            clamped = []
            for name in self.joint_cfg.joint_names:
                low, high = self.joint_cfg.limit_rad[name]
                val = float(name_to_cmd.get(name, 0.0))
                clamped.append(float(np.clip(val, low, high)))
            self._target_joints = clamped

    def _on_timer(self) -> None:
        if self.real_qpos is None:
            return

        if self.start_time is not None and (time.monotonic() - self.start_time) >= 30.0:
            self.get_logger().info("제한 시간 30초 도달. 실행을 종료합니다.")
            rclpy.shutdown()
            return

        if self.step_count >= self.max_steps:
            self.get_logger().info(f"Reached max_steps={self.max_steps}. Stopping.")
            rclpy.shutdown()
            return

        obj = self.detections[self.object_class]
        tgt = self.detections[self.target_class]
        tip = self.detections["tip"]
        if obj["pixel"] is None or tgt["pixel"] is None:
            self.get_logger().info("Waiting for /vision cube detections...", throttle_duration_sec=2.0)
            return

        if self.start_time is None:
            self.start_time = time.monotonic()

        now_mono = time.monotonic()
        det_age = max(0.0, now_mono - min(obj["stamp"], tgt["stamp"]))

        self._sync_mujoco_fk()

        tip_uv = tip["pixel"] if (tip["detected"] and tip["pixel"] is not None) else self.env.moving_tip_pixel()
        #tip_uv = self.env.moving_tip_pixel()
        if obj["bbox"] is not None:
            bbox_min = obj["bbox"][:2]
            bbox_max = obj["bbox"][2:4]
        else:
            bbox_min = obj["pixel"] - np.array([15.0, 15.0])
            bbox_max = obj["pixel"] + np.array([15.0, 15.0])

        observation = self.env._observation_builder.build(
            joint_qpos=self.real_qpos[:5],
            moving_tip_position=self.env.moving_tip_position(),
            previous_action=self.previous_action,
            moving_tip_uv=tip_uv,
            object_uv=obj["pixel"],
            target_uv=tgt["pixel"],
            object_bbox_min=bbox_min,
            object_bbox_max=bbox_max,
            object_visible=obj["detected"],
            target_visible=tgt["detected"],
            detection_age=det_age,
        )

        action, _ = self.model.predict(observation, deterministic=True)
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self.previous_action = action
        self.last_action = action

        current_eef = self.env.eef_position()
        target_xyz = np.clip(
            current_eef + action * self.env._action_scale,
            self.env._eef_low,
            self.env._eef_high,
        )
        requested_delta = target_xyz - current_eef
        current_ik_joints = self.real_qpos[: len(IK_JOINT_NAMES)].copy()
        accepted = current_ik_joints.copy()
        for scale in (1.0, 0.5, 0.25, 0.125):
            joint_target, error = self.env._solve_ik(current_eef + scale * requested_delta)
            if error <= self.env._max_accepted_ik_error:
                accepted = np.clip(
                    joint_target,
                    current_ik_joints - self.env._max_joint_delta,
                    current_ik_joints + self.env._max_joint_delta,
                )
                break

        command_6 = np.zeros(len(ROBOT_JOINT_NAMES), dtype=np.float64)
        command_6[: len(IK_JOINT_NAMES)] = accepted
        command_6[WRIST_FLEX_INDEX] = self.env._fixed_wrist_flex
        command_6[WRIST_ROLL_INDEX] = self.env._fixed_wrist_roll
        command_6[GRIPPER_INDEX] = self.env._fixed_gripper

        self.step_count += 1
        if self.dry_run:
            if self.step_count % 15 == 1:
                self.get_logger().info(
                    f"[DRY step={self.step_count}] action={np.round(action, 3)} target_xyz={np.round(target_xyz, 4)}"
                )
        else:
            self._apply_joint_command(command_6)
            if self.step_count % 15 == 1:
                self.get_logger().info(
                    f"[step={self.step_count}] action={np.round(action, 3)} "
                    f"obj_uv={np.round(obj['pixel'], 1)} tgt_uv={np.round(tgt['pixel'], 1)}"
                )

    def destroy_node(self) -> None:
        if self.bus is not None:
            try:
                self.bus.disable_torque()
            except Exception:
                pass
            try:
                self.bus.close()
            except Exception:
                pass
        if hasattr(self, "camera") and self.camera is not None:
            try:
                self.camera.release()
            except Exception:
                pass
        if self.show_gui:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        self.env.close()
        super().destroy_node()


def main() -> None:
    os.environ["YOLO_AUTOINSTALL"] = "false"
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", default="standard_z")
    parser.add_argument("--model", choices=("best", "final"), default="best")
    parser.add_argument("--policy", default=None)
    parser.add_argument("--object-class", default="cube1")
    parser.add_argument("--target-class", default="cube2")
    parser.add_argument("--rate", type=float, default=15.0)
    parser.add_argument("--max-steps", type=int, default=450)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--no-arm", action="store_true")
    parser.add_argument("--enable-torque", action="store_true")
    parser.add_argument("--no-gui", action="store_true")
    args = parser.parse_args()

    policy_path = resolve_policy(args.run, args.model, args.policy)
    rclpy.init()
    node = RealPolicyRunner(
        policy_path=policy_path,
        object_class=args.object_class,
        target_class=args.target_class,
        rate_hz=args.rate,
        max_steps=args.max_steps,
        dry_run=args.dry_run,
        no_arm=args.no_arm,
        enable_torque=args.enable_torque,
        show_gui=not args.no_gui,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
