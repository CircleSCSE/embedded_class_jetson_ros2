"""Deploy a trained Week 12 SAC policy on the real robot via ROS 2."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time
from typing import Optional

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray

from stable_baselines3 import SAC

from week12_sac.env import (
    GRIPPER_INDEX,
    IK_JOINT_NAMES,
    PushEnv,
    ROBOT_JOINT_NAMES,
    WRIST_FLEX_INDEX,
    WRIST_ROLL_INDEX,
)


def resolve_policy(run: str, model_kind: str, explicit_policy: Optional[str]) -> Path:
    if explicit_policy:
        path = Path(explicit_policy).expanduser().resolve()
    else:
        path = PROJECT_ROOT / "outputs" / run / f"policy_{model_kind}.zip"
    if not path.is_file():
        raise FileNotFoundError(f"Policy archive not found: {path}")
    return path


class RealPolicyRunner(Node):
    """Bridge /real/joint_states + /vision/* -> SAC.predict() -> /joint_targets."""

    def __init__(
        self,
        *,
        policy_path: Path,
        object_class: str,
        target_class: str,
        rate_hz: float,
        max_steps: int,
        dry_run: bool,
    ) -> None:
        super().__init__("real_sac_policy_runner")
        self.env = PushEnv()
        self.env.reset(seed=0)
        self.model = SAC.load(str(policy_path), env=self.env, device="cpu")
        self.rate_hz = rate_hz
        self.max_steps = max_steps
        self.dry_run = dry_run

        self.real_qpos: Optional[np.ndarray] = None
        self.previous_action = np.zeros(3, dtype=np.float64)
        self.step_count = 0

        self.detections: dict[str, dict] = {
            object_class: {"detected": False, "pixel": None, "bbox": None, "stamp": 0.0},
            target_class: {"detected": False, "pixel": None, "bbox": None, "stamp": 0.0},
            "tip": {"detected": False, "pixel": None, "bbox": None, "stamp": 0.0},
        }
        self.object_class = object_class
        self.target_class = target_class

        self.create_subscription(JointState, "/real/joint_states", self._on_joint_states, 10)
        for cls_name in (object_class, target_class, "tip"):
            self.create_subscription(
                Bool,
                f"/vision/{cls_name}/detected",
                lambda msg, name=cls_name: self._on_detected(name, msg),
                10,
            )
            self.create_subscription(
                PointStamped,
                f"/vision/{cls_name}/pixel",
                lambda msg, name=cls_name: self._on_pixel(name, msg),
                10,
            )
            self.create_subscription(
                Float32MultiArray,
                f"/vision/{cls_name}/bbox",
                lambda msg, name=cls_name: self._on_bbox(name, msg),
                10,
            )

        self.target_pub = self.create_publisher(JointState, "/joint_targets", 10)
        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(
            f"Loaded {policy_path.name} | obj={object_class} tgt={target_class} | "
            f"rate={rate_hz} Hz | dry_run={dry_run}"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        name_to_idx = {name: i for i, name in enumerate(msg.name)}
        if not all(name in name_to_idx for name in ROBOT_JOINT_NAMES):
            return
        self.real_qpos = np.asarray(
            [msg.position[name_to_idx[name]] for name in ROBOT_JOINT_NAMES],
            dtype=np.float64,
        )

    def _on_detected(self, name: str, msg: Bool) -> None:
        self.detections[name]["detected"] = bool(msg.data)

    def _on_pixel(self, name: str, msg: PointStamped) -> None:
        self.detections[name]["pixel"] = np.asarray(
            [msg.point.x, msg.point.y], dtype=np.float64
        )
        self.detections[name]["stamp"] = time.monotonic()

    def _on_bbox(self, name: str, msg: Float32MultiArray) -> None:
        if len(msg.data) >= 4:
            self.detections[name]["bbox"] = np.asarray(msg.data[:4], dtype=np.float64)

    def _sync_mujoco_fk(self) -> None:
        assert self.real_qpos is not None
        self.env.data.qpos[self.env._joint_qpos_addresses] = self.real_qpos
        self.env.data.qvel[:] = 0.0
        mujoco.mj_forward(self.env.model, self.env.data)

    def _publish_joints(self, joints_6: np.ndarray) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ROBOT_JOINT_NAMES)
        msg.position = [float(x) for x in joints_6]
        self.target_pub.publish(msg)

    def _on_timer(self) -> None:
        if self.real_qpos is None:
            return
        if self.step_count >= self.max_steps:
            self.get_logger().info(f"Reached max_steps={self.max_steps}. Stopping.")
            rclpy.shutdown()
            return

        obj = self.detections[self.object_class]
        tgt = self.detections[self.target_class]
        tip = self.detections["tip"]
        if obj["pixel"] is None or tgt["pixel"] is None:
            if self.step_count == 0:
                self.get_logger().info("Waiting for /vision cube detections...", throttle_duration_sec=2.0)
            return

        self._sync_mujoco_fk()

        tip_uv = tip["pixel"] if (tip["detected"] and tip["pixel"] is not None) else self.env.moving_tip_pixel()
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
            detection_age=0.0,
        )

        action, _ = self.model.predict(observation, deterministic=True)
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self.previous_action = action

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
            self.get_logger().info(
                f"[DRY step={self.step_count}] action={np.round(action, 3)} target_xyz={np.round(target_xyz, 4)}"
            )
        else:
            self._publish_joints(command_6)
            if self.step_count % 15 == 1:
                self.get_logger().info(
                    f"[step={self.step_count}] action={np.round(action, 3)} obj_uv={np.round(obj['pixel'], 1)} tgt_uv={np.round(tgt['pixel'], 1)}"
                )

    def destroy_node(self) -> None:
        self.env.close()
        super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", default="standard_z")
    parser.add_argument("--model", choices=("best", "final"), default="final")
    parser.add_argument("--policy", default=None)
    parser.add_argument("--object-class", default="cube1")
    parser.add_argument("--target-class", default="cube2")
    parser.add_argument("--rate", type=float, default=15.0)
    parser.add_argument("--max-steps", type=int, default=600)
    parser.add_argument("--dry-run", action="store_true")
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
