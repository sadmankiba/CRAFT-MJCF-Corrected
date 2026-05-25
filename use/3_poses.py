"""Create and render some CRAFT hand poses in MuJoCo.

The script loads ``craft_hand.xml``, builds a pose, sends those
position targets to the MuJoCo actuators, lets the hand settle, holds the pose,
and saves an MP4.
"""

from __future__ import annotations

import argparse
import pathlib
from dataclasses import dataclass

from craft_runtime import configure_headless_rendering

configure_headless_rendering("CRAFT_POSES_XVFB")

import mujoco
import numpy as np

from craft_model import (
    DEFAULT_MODEL,
    DEFAULT_USE_DIR,
    actuator_ctrlrange,
    actuator_id_by_name,
    actuator_joint_id,
    initial_ctrl_from_qpos,
    joint_qpos_adr,
    joint_range,
    load_model,
    name_of,
)
from craft_render import CraftRenderer, DEFAULT_HEIGHT, DEFAULT_WIDTH
from craft_sequences import interpolate_ctrl


DEFAULT_OUTPUT = DEFAULT_USE_DIR / "curl_pose.mp4"


@dataclass(frozen=True)
class ActuatorTarget:
    actuator_id: int
    actuator_name: str
    joint_id: int
    joint_name: str
    qpos_adr: int
    target_deg: float
    target_ctrl: float
    ctrl_low: float
    ctrl_high: float
    joint_low_deg: float
    joint_high_deg: float


@dataclass(frozen=True)
class Pose:
    name: str
    targets: tuple[ActuatorTarget, ...]

    def as_ctrl(self, model: mujoco.MjModel, base_ctrl: np.ndarray | None = None) -> np.ndarray:
        ctrl = np.zeros(model.nu, dtype=float) if base_ctrl is None else base_ctrl.copy()
        for target in self.targets:
            ctrl[target.actuator_id] = target.target_ctrl
        return ctrl


def target_for_actuator(
    model: mujoco.MjModel,
    actuator_name: str,
    target_deg: float,
) -> ActuatorTarget:
    actuator_by_name = actuator_id_by_name(model)
    if actuator_name not in actuator_by_name:
        raise KeyError(f"Unknown actuator {actuator_name!r}. Available: {sorted(actuator_by_name)}")

    actuator_id = actuator_by_name[actuator_name]
    joint_id = actuator_joint_id(model, actuator_id)
    qpos_adr = joint_qpos_adr(model, joint_id)
    joint_low_rad, joint_high_rad = joint_range(model, joint_id)
    joint_low_deg, joint_high_deg = [
        float(np.rad2deg(value))
        for value in (joint_low_rad, joint_high_rad)
    ]
    ctrl_low, ctrl_high = actuator_ctrlrange(model, actuator_id)
    lower = max(joint_low_deg, ctrl_low)
    upper = min(joint_high_deg, ctrl_high)
    target_ctrl = float(np.clip(target_deg, lower, upper))
    return ActuatorTarget(
        actuator_id=actuator_id,
        actuator_name=actuator_name,
        joint_id=joint_id,
        joint_name=name_of(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id),
        qpos_adr=qpos_adr,
        target_deg=target_ctrl,
        target_ctrl=target_ctrl,
        ctrl_low=ctrl_low,
        ctrl_high=ctrl_high,
        joint_low_deg=joint_low_deg,
        joint_high_deg=joint_high_deg,
    )


def create_curl_pose(model: mujoco.MjModel) -> Pose:
    """Return a natural hand curl pose using readable degree targets."""
    targets_deg = {
        "index_1": 4.0,
        "index_2": 72.0,
        "index_3": 88.0,
        "middle_1": 0.0,
        "middle_2": 76.0,
        "middle_3": 92.0,
        "ring_1": -5.0,
        "ring_2": 74.0,
        "ring_3": 90.0,
        "pinky_1": -12.0,
        "pinky_2": 70.0,
        "pinky_3": 86.0,
        "thumb_mcp": -38.0,
        "thumb_2": 58.0,
        "thumb_3": 72.0,
    }
    return Pose(
        name="curl",
        targets=tuple(
            target_for_actuator(model, actuator_name, target_deg)
            for actuator_name, target_deg in targets_deg.items()
        ),
    )


def step_and_render(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: CraftRenderer,
    ctrl: np.ndarray,
    frame_index: int,
    phase: str,
    args: argparse.Namespace,
) -> int:
    data.ctrl[:] = ctrl
    for _ in range(args.sim_steps_per_frame):
        mujoco.mj_step(model, data)

    lines = [
        f"CRAFT pose: curl | phase: {phase}",
        f"frame: {frame_index + 1} | sim steps/frame: {args.sim_steps_per_frame}",
    ]
    renderer.render(data, lines)
    return frame_index + 1


def run_curl_pose(args: argparse.Namespace) -> dict[str, float | int | str]:
    model, data = load_model(args.model)
    pose = create_curl_pose(model)
    start_ctrl = initial_ctrl_from_qpos(model, data, degrees=True)
    curl_ctrl = pose.as_ctrl(model, start_ctrl)

    print(f"Loaded {args.model}")
    print(f"Created {pose.name!r} pose with {len(pose.targets)} actuator targets:")
    for target in pose.targets:
        print(
            f"  {target.actuator_name:10s} -> ctrl {target.target_ctrl:+.1f} "
            f"(joint range [{target.joint_low_deg:+.1f}, {target.joint_high_deg:+.1f}] deg, "
            f"ctrlrange [{target.ctrl_low:+.1f}, {target.ctrl_high:+.1f}])"
        )

    frame_index = 0
    with CraftRenderer(
        model,
        data,
        output_video=args.output_video,
        camera=args.camera,
        fps=args.fps,
        width=args.width,
        height=args.height,
        overlay=args.overlay,
        overlay_box_width=740,
        overlay_font_scale=0.68,
        overlay_line_height=27,
        overlay_y0=34,
    ) as renderer:
        for ctrl in interpolate_ctrl(start_ctrl, curl_ctrl, args.curl_frames):
            frame_index = step_and_render(
                model,
                data,
                renderer,
                ctrl,
                frame_index,
                "open -> curl",
                args,
            )
        for _ in range(args.hold_frames):
            frame_index = step_and_render(
                model,
                data,
                renderer,
                curl_ctrl,
                frame_index,
                "hold curl",
                args,
            )

    return {
        "output_video": str(args.output_video),
        "frames": frame_index,
        "fps": args.fps,
        "duration_sec": frame_index / args.fps,
        "final_time": float(data.time),
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--model",
        type=pathlib.Path,
        default=DEFAULT_MODEL,
        help="Path to CRAFT hand MJCF",
    )
    parser.add_argument(
        "--output-video",
        type=pathlib.Path,
        default=DEFAULT_OUTPUT,
        help="MP4 path to write",
    )
    parser.add_argument("--camera", default="front", help="MuJoCo camera name")
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--sim-steps-per-frame", type=int, default=12)
    parser.add_argument(
        "--curl-frames",
        type=int,
        default=60,
        help="Rendered frames to move from open to curl",
    )
    parser.add_argument(
        "--hold-frames",
        type=int,
        default=75,
        help="Rendered frames to hold the curl pose",
    )
    parser.add_argument("--overlay", action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args()

    if args.fps <= 0:
        parser.error("--fps must be positive")
    if args.sim_steps_per_frame <= 0:
        parser.error("--sim-steps-per-frame must be positive")
    if args.curl_frames <= 0:
        parser.error("--curl-frames must be positive")
    if args.hold_frames <= 0:
        parser.error("--hold-frames must be positive")
    if args.width <= 0 or args.height <= 0:
        parser.error("--width and --height must be positive")

    args.model = args.model.resolve()
    args.output_video = args.output_video.resolve()
    return args


def main() -> None:
    summary = run_curl_pose(parse_args())
    print(
        "Done: {output_video} | {frames} frames | {duration_sec:.2f}s video | "
        "{final_time:.3f}s simulated".format(**summary)
    )


if __name__ == "__main__":
    main()
