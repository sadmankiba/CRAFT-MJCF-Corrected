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


DEFAULT_OUTPUT = DEFAULT_USE_DIR / "curl_pose.mp4"

DEFAULT_CAMERA = "front"
DEFAULT_CURL_FRAMES = 60
DEFAULT_HOLD_FRAMES = 75


@dataclass(frozen=True)
class ActuatorTarget:
    actuator_id: int
    actuator_name: str
    joint_id: int
    joint_name: str
    qpos_adr: int
    target_deg: float
    target_ctrl: float
    target_ctrl_deg: float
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
    """Create an ActuatorTarget from a readable degree target.

    MuJoCo position actuator controls are in the compiled model's angle unit,
    which is radians here. Keep the pose table in degrees for readability, but
    send radians to ``data.ctrl``.
    """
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
    lower = max(joint_low_rad, ctrl_low)
    upper = min(joint_high_rad, ctrl_high)
    requested_ctrl = float(np.deg2rad(target_deg))
    target_ctrl = float(np.clip(requested_ctrl, lower, upper))
    return ActuatorTarget(
        actuator_id=actuator_id,
        actuator_name=actuator_name,
        joint_id=joint_id,
        joint_name=name_of(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id),
        qpos_adr=qpos_adr,
        target_deg=target_deg,
        target_ctrl=target_ctrl,
        target_ctrl_deg=float(np.rad2deg(target_ctrl)),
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
    model, data = load_model(args.model)
    pose = create_curl_pose(model)
    start_ctrl = initial_ctrl_from_qpos(model, data)
    curl_ctrl = pose.as_ctrl(model, start_ctrl)

    print(f"Loaded {args.model}")
    print(f"Created {pose.name!r} pose with {len(pose.targets)} actuator targets:")
    for target in pose.targets:
        print(
            f"  {target.actuator_name:10s} -> target {target.target_deg:+.1f} deg, "
            f"ctrl {target.target_ctrl:+.3f} rad ({target.target_ctrl_deg:+.1f} deg) "
            f"(joint range [{target.joint_low_deg:+.1f}, {target.joint_high_deg:+.1f}] deg, "
            f"ctrlrange [{target.ctrl_low:+.3f}, {target.ctrl_high:+.3f}] rad)"
        )

    frame_index = 0
    with CraftRenderer(
        model,
        data,
        output_video=args.output_video,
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
        for ctrl in interpolate_ctrl(start_ctrl, curl_ctrl, DEFAULT_CURL_FRAMES):
            frame_index = step_and_render(
                model,
                data,
                renderer,
                ctrl,
                frame_index,
                "open -> curl",
                args,
            )
        for _ in range(DEFAULT_HOLD_FRAMES):
            frame_index = step_and_render(
                model,
                data,
                renderer,
                curl_ctrl,
                frame_index,
                "hold curl",
                args,
            )
        keep_onscreen_viewer_alive(model, data, renderer, args)

    return {
        "output_video": str(args.output_video) if args.output_video is not None else "",
        "frames": frame_index,
        "fps": args.fps,
        "duration_sec": frame_index / args.fps,
        "final_time": float(data.time),
    }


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
    summary = run_curl_pose(parse_args())
    output_label = summary["output_video"] or "onscreen only"
    print(
        f"Done: {output_label} | {summary['frames']} frames | "
        f"{summary['duration_sec']:.2f}s video | {summary['final_time']:.3f}s simulated"
    )


if __name__ == "__main__":
    main()
