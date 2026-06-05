"""Create and render some CRAFT hand poses in MuJoCo.

The script loads ``craft_hand.xml``, builds a pose, sends those
position targets to the MuJoCo actuators, lets the hand settle, holds the pose,
and either renders onscreen or saves an MP4.
"""

from __future__ import annotations

import argparse
import os
import pathlib
import time
from dataclasses import dataclass

from craft_runtime import configure_headless_rendering

configure_headless_rendering("CRAFT_POSES_XVFB", use_xvfb=False)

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


DEFAULT_OUTPUT = DEFAULT_USE_DIR / "pose.mp4"

DEFAULT_CAMERA = "front"
DEFAULT_CURL_FRAMES = 60
DEFAULT_HOLD_FRAMES = 210


@dataclass(frozen=True)
class ActuatorTarget:
    actuator_id: int
    actuator_name: str
    joint_id: int
    joint_name: str
    qpos_adr: int
    target_ctrl: float
    ctrl_low: float
    ctrl_high: float
    joint_low: float
    joint_high: float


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
    target_ctrl_rad: float,
) -> ActuatorTarget:
    """Create an ActuatorTarget from a target radian."""
    actuator_by_name = actuator_id_by_name(model)
    if actuator_name not in actuator_by_name:
        raise KeyError(f"Unknown actuator {actuator_name!r}. Available: {sorted(actuator_by_name)}")

    actuator_id = actuator_by_name[actuator_name]
    joint_id = actuator_joint_id(model, actuator_id)
    qpos_adr = joint_qpos_adr(model, joint_id)
    joint_low, joint_high = joint_range(model, joint_id)
    ctrl_low, ctrl_high = actuator_ctrlrange(model, actuator_id)
    target_ctrl = float(np.clip(target_ctrl_rad, ctrl_low, ctrl_high))
    return ActuatorTarget(
        actuator_id=actuator_id,
        actuator_name=actuator_name,
        joint_id=joint_id,
        joint_name=name_of(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id),
        qpos_adr=qpos_adr,
        target_ctrl=target_ctrl,
        ctrl_low=ctrl_low,
        ctrl_high=ctrl_high,
        joint_low=joint_low,
        joint_high=joint_high,
    )


def create_curl_pose(model: mujoco.MjModel) -> Pose:
    """Return a natural hand curl pose using target radians."""
    # curl all fingers
    target_ctrl_rad = {
        "index_1": 0.0,
        "index_2": 2.0,
        "index_3": 1.92,
        "middle_1": 0.0,
        "middle_2": 2.0,
        "middle_3": 1.92,
        "ring_1": 0.0,
        "ring_2": 2.0,
        "ring_3": 1.92,
        "pinky_1": 0.0,
        "pinky_2": 2.0,
        "pinky_3": 1.92,
        "thumb_mcp": 0.0,
        "thumb_2": 2.0,
        "thumb_3": 1.92,
    }
    return Pose(
        name="curl",
        targets=tuple(
            target_for_actuator(model, actuator_name, target_rad)
            for actuator_name, target_rad in target_ctrl_rad.items()
        ),
    )


def create_victory_pose(model: mujoco.MjModel) -> Pose:
    """Return a victory hand pose using target radians."""
    # curl thumb, ring and pink; leave index and middle fingers open
    target_ctrl_rad = {
        "index_1": 0.0,
        "index_2": 0.0,
        "index_3": 0.0,
        "middle_1": 0.0,
        "middle_2": 0.0,
        "middle_3": 0.0,
        "ring_1": 0.0,
        "ring_2": 2.0,
        "ring_3": 1.92,
        "pinky_1": 0.0,
        "pinky_2": 2.0,
        "pinky_3": 1.92,
        "thumb_mcp": 0.0,
        "thumb_2": 2.0,
        "thumb_3": 1.92,
    }
    return Pose(
        name="victory",
        targets=tuple(
            target_for_actuator(model, actuator_name, target_rad)
            for actuator_name, target_rad in target_ctrl_rad.items()
        ),
    )


def create_beautiful_pose(model: mujoco.MjModel) -> Pose:
    # pinch with thumb and index; slightly curl middle, ring, pinky
    target_ctrl_rad = {
        "index_1": 0.0,
        "index_2": 1.5,
        "index_3": 0.7,
        "middle_1": 0.0,
        "middle_2": 0.5,
        "middle_3": 0.5,
        "ring_1": 0.0,
        "ring_2": 0.4,
        "ring_3": 0.4,
        "pinky_1": 0.0,
        "pinky_2": 0.3,
        "pinky_3": 0.3,
        "thumb_mcp": 0.0,
        "thumb_2": 2.0,
        "thumb_3": 1.0,
    }
    return Pose(
        name="beautiful",
        targets=tuple(
            target_for_actuator(model, actuator_name, target_rad)
            for actuator_name, target_rad in target_ctrl_rad.items()
        ),
    )


def create_spread_pose(model: mujoco.MjModel) -> Pose:
    # all fingers open
    # index max +ve, middle some +ve, ring some -ve, pinky max -ve, thumb does not matter
    target_ctrl_rad = {
        "index_1": 1.571,
        "index_2": 0,
        "index_3": 0,
        "middle_1": 0.3,
        "middle_2": 0,
        "middle_3": 0,
        "ring_1": -0.3,
        "ring_2": 0,
        "ring_3": 0,
        "pinky_1": -1.571,
        "pinky_2": 0,
        "pinky_3": 0,
        "thumb_mcp": 0.0,
        "thumb_2": 0,
        "thumb_3": 0,
    }
    return Pose(
        name="spread",
        targets=tuple(
            target_for_actuator(model, actuator_name, target_rad)
            for actuator_name, target_rad in target_ctrl_rad.items()
        ),
    )


POSE_FACTORIES = {
    "beautiful": create_beautiful_pose,
    "curl": create_curl_pose,
    "spread": create_spread_pose,
    "victory": create_victory_pose,
}


def selected_pose_names(pose_name: str) -> list[str]:
    if pose_name == "all":
        return sorted(POSE_FACTORIES)
    return [pose_name]


def output_path_for_pose(output_video: pathlib.Path | None, pose_name: str) -> pathlib.Path | None:
    if output_video is None:
        return None
    suffix = output_video.suffix or ".mp4"
    stem = output_video.stem
    if stem == pose_name or stem.endswith(f"_{pose_name}"):
        return output_video.with_suffix(suffix)
    return output_video.with_name(f"{stem}_{pose_name}{suffix}")


def create_pose(model: mujoco.MjModel, pose_name: str) -> Pose:
    try:
        return POSE_FACTORIES[pose_name](model)
    except KeyError as exc:
        available = ", ".join(selected_pose_names("all"))
        raise ValueError(f"Unknown pose {pose_name!r}. Available poses: {available}") from exc


def step_and_render(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: CraftRenderer,
    ctrl: np.ndarray,
    pose_name: str,
    frame_index: int,
    phase: str,
    args: argparse.Namespace,
) -> int:
    data.ctrl[:] = ctrl
    for _ in range(args.sim_steps_per_frame):
        mujoco.mj_step(model, data)

    lines = [
        f"CRAFT pose: {pose_name} | phase: {phase}",
        f"frame: {frame_index + 1} | sim steps/frame: {args.sim_steps_per_frame}",
    ]
    renderer.render(data, lines)
    return frame_index + 1


def keep_onscreen_viewer_alive(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: CraftRenderer,
    args: argparse.Namespace,
) -> None:
    """Keep the passive viewer open after the scripted pose sequence finishes."""
    if not args.onscreen:
        return

    print("Pose sequence finished. Viewer will keep running; close the viewer window or press Ctrl-C to exit.")
    try:
        while renderer.viewer_is_running():
            renderer.sync_viewer()
            for _ in range(args.sim_steps_per_frame):
                mujoco.mj_step(model, data)
            renderer.sync_viewer()
            time.sleep(max(0.0, 1.0 / args.fps))
    except KeyboardInterrupt:
        print("\nClosing onscreen viewer")


def run_curl_pose(args: argparse.Namespace) -> dict[str, float | int | str]:
    return run_pose(args, args.pose_name, args.output_video)


def run_pose(
    args: argparse.Namespace,
    pose_name: str,
    output_video: pathlib.Path | None,
    *,
    keep_viewer_alive: bool = True,
) -> dict[str, float | int | str]:
    model, data = load_model(args.model)
    pose = create_pose(model, pose_name)
    start_ctrl = initial_ctrl_from_qpos(model, data)
    pose_ctrl = pose.as_ctrl(model, start_ctrl)

    print(f"Loaded {args.model}")
    print(f"Created {pose.name!r} pose with {len(pose.targets)} actuator targets:")
    for target in pose.targets:
        print(
            f"  {target.actuator_name:10s} -> target {target.target_ctrl:+.3f} rad, "
            f"(joint range [{target.joint_low:+.3f}, {target.joint_high:+.3f}] rad, "
            f"ctrlrange [{target.ctrl_low:+.3f}, {target.ctrl_high:+.3f}] rad)"
        )

    frame_index = 0
    with CraftRenderer(
        model,
        data,
        output_video=output_video,
        onscreen=args.onscreen,
        camera=DEFAULT_CAMERA,
        fps=args.fps,
        width=DEFAULT_WIDTH,
        height=DEFAULT_HEIGHT,
        overlay=args.overlay,
        overlay_box_width=740,
        overlay_font_scale=0.68,
        overlay_line_height=27,
        overlay_y0=34,
    ) as renderer:
        for ctrl in interpolate_ctrl(start_ctrl, pose_ctrl, DEFAULT_CURL_FRAMES):
            frame_index = step_and_render(
                model,
                data,
                renderer,
                ctrl,
                pose.name,
                frame_index,
                f"open -> {pose.name}",
                args,
            )
        for _ in range(DEFAULT_HOLD_FRAMES):
            frame_index = step_and_render(
                model,
                data,
                renderer,
                pose_ctrl,
                pose.name,
                frame_index,
                f"hold {pose.name}",
                args,
            )
        if keep_viewer_alive:
            keep_onscreen_viewer_alive(model, data, renderer, args)

    return {
        "pose": pose.name,
        "output_video": str(output_video) if output_video is not None else "",
        "frames": frame_index,
        "fps": args.fps,
        "duration_sec": frame_index / args.fps,
        "final_time": float(data.time),
    }


def run_selected_poses(args: argparse.Namespace) -> list[dict[str, float | int | str]]:
    pose_names = selected_pose_names(args.pose_name)
    summaries = []
    for index, pose_name in enumerate(pose_names):
        output_video = output_path_for_pose(args.output_video, pose_name)
        print(f"\n=== Running pose {index + 1}/{len(pose_names)}: {pose_name} ===")
        summaries.append(
            run_pose(
                args,
                pose_name,
                output_video,
                keep_viewer_alive=args.onscreen and index == len(pose_names) - 1,
            )
        )
    return summaries


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onscreen", action="store_true", help="Render in a MuJoCo passive viewer")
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
        help="MP4 path to write. Use --no-save-video to disable.",
    )
    parser.add_argument("--no-save-video", action="store_true", help="Disable offscreen video writing")
    parser.add_argument(
        "--pose",
        dest="pose_name",
        choices=[*selected_pose_names("all"), "all"],
        default="all",
        help="Pose to simulate. Use 'all' to save one video per pose.",
    )
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--sim-steps-per-frame", type=int, default=12)
    parser.add_argument("--overlay", action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args()

    if args.no_save_video:
        args.output_video = None
    if args.output_video is None and not args.onscreen:
        parser.error("Nothing to render: choose --onscreen or provide --output-video")
    if args.onscreen and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("--onscreen requires a display server; use --output-video for headless rendering")
    if args.fps <= 0:
        parser.error("--fps must be positive")
    if args.sim_steps_per_frame <= 0:
        parser.error("--sim-steps-per-frame must be positive")

    args.model = args.model.resolve()
    if args.output_video is not None:
        args.output_video = args.output_video.resolve()
    return args


def main() -> None:
    summaries = run_selected_poses(parse_args())
    print("\nDone:")
    for summary in summaries:
        output_label = summary["output_video"] or "onscreen only"
        print(
            f"  {summary['pose']}: {output_label} | {summary['frames']} frames | "
            f"{summary['duration_sec']:.2f}s video | {summary['final_time']:.3f}s simulated"
        )


if __name__ == "__main__":
    main()
