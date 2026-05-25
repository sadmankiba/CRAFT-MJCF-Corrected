"""Create and render a curled CRAFT hand pose in MuJoCo.

The script loads ``craft_hand.xml``, builds a named curl pose, sends those
position targets to the MuJoCo actuators, lets the hand settle, holds the pose,
and saves an MP4. Run from this directory or anywhere else:

    /home/sadman/miniforge3/envs/dex4lab/bin/python use/3_poses.py
"""

from __future__ import annotations

import argparse
import os
import pathlib
import shutil
import sys
from dataclasses import dataclass
from typing import Iterable

HEADLESS = not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY")

if HEADLESS and __name__ == "__main__":
    if not os.environ.get("CRAFT_POSES_XVFB") and shutil.which("xvfb-run"):
        env = os.environ.copy()
        env["CRAFT_POSES_XVFB"] = "1"
        os.execvpe("xvfb-run", ["xvfb-run", "-a", sys.executable, *sys.argv], env)
    os.environ.setdefault("MUJOCO_GL", "egl")

import cv2
import imageio.v2 as imageio
import mujoco
import numpy as np


REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_MODEL = REPO_ROOT / "craft_hand.xml"
DEFAULT_OUTPUT = REPO_ROOT / "use" / "curl_pose.mp4"

DEFAULT_WIDTH = 960
DEFAULT_HEIGHT = 544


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


def load_model(model_path: pathlib.Path) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def name_of(model: mujoco.MjModel, obj_type: int, obj_id: int) -> str:
    return mujoco.mj_id2name(model, obj_type, obj_id) or f"{obj_type}_{obj_id}"


def actuator_id_by_name(model: mujoco.MjModel) -> dict[str, int]:
    return {
        name_of(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id): actuator_id
        for actuator_id in range(model.nu)
    }


def target_for_actuator(model: mujoco.MjModel, actuator_name: str, target_deg: float) -> ActuatorTarget:
    actuator_by_name = actuator_id_by_name(model)
    if actuator_name not in actuator_by_name:
        raise KeyError(f"Unknown actuator {actuator_name!r}. Available: {sorted(actuator_by_name)}")

    actuator_id = actuator_by_name[actuator_name]
    joint_id = int(model.actuator_trnid[actuator_id, 0])
    qpos_adr = int(model.jnt_qposadr[joint_id])
    joint_low_rad, joint_high_rad = [float(value) for value in model.jnt_range[joint_id]]
    joint_low_deg, joint_high_deg = [float(np.rad2deg(value)) for value in (joint_low_rad, joint_high_rad)]
    ctrl_low, ctrl_high = [float(value) for value in model.actuator_ctrlrange[actuator_id]]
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


def interpolate_ctrl(start: np.ndarray, end: np.ndarray, frames: int) -> Iterable[np.ndarray]:
    if frames <= 1:
        yield end.copy()
        return
    for alpha in np.linspace(0.0, 1.0, frames):
        yield (1.0 - alpha) * start + alpha * end


def initial_ctrl_from_qpos(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    ctrl = np.zeros(model.nu, dtype=float)
    for actuator_id in range(model.nu):
        joint_id = int(model.actuator_trnid[actuator_id, 0])
        qpos_adr = int(model.jnt_qposadr[joint_id])
        low, high = [float(value) for value in model.actuator_ctrlrange[actuator_id]]
        ctrl[actuator_id] = float(np.clip(np.rad2deg(data.qpos[qpos_adr]), low, high))
    return ctrl


def overlay_text(frame: np.ndarray, lines: list[str]) -> np.ndarray:
    image = frame.copy()
    line_height = 27
    box_height = 18 + line_height * len(lines)
    cv2.rectangle(image, (8, 8), (740, box_height), (0, 0, 0), -1)
    for index, line in enumerate(lines):
        cv2.putText(
            image,
            line,
            (18, 34 + index * line_height),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
    return image


class VideoRenderer:
    def __init__(self, model: mujoco.MjModel, output_path: pathlib.Path, args: argparse.Namespace):
        self.model = model
        self.output_path = output_path
        self.args = args
        self.renderer: mujoco.Renderer | None = None
        self.writer = None
        self.frame_count = 0

    def __enter__(self) -> "VideoRenderer":
        self.output_path.parent.mkdir(parents=True, exist_ok=True)
        self.renderer = mujoco.Renderer(self.model, height=self.args.height, width=self.args.width)
        self.writer = imageio.get_writer(self.output_path, fps=self.args.fps)
        print(f"Saving video to {self.output_path}")
        return self

    def render(self, data: mujoco.MjData, lines: list[str]) -> None:
        if self.renderer is None or self.writer is None:
            raise RuntimeError("VideoRenderer must be used as a context manager")
        self.renderer.update_scene(data, camera=self.args.camera)
        frame = self.renderer.render()
        if self.args.overlay:
            frame = overlay_text(frame, lines)
        self.writer.append_data(frame)
        self.frame_count += 1

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.writer is not None:
            self.writer.close()
        if self.renderer is not None:
            self.renderer.close()


def step_and_render(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: VideoRenderer,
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
    start_ctrl = initial_ctrl_from_qpos(model, data)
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
    with VideoRenderer(model, args.output_video, args) as renderer:
        for ctrl in interpolate_ctrl(start_ctrl, curl_ctrl, args.curl_frames):
            frame_index = step_and_render(model, data, renderer, ctrl, frame_index, "open -> curl", args)
        for _ in range(args.hold_frames):
            frame_index = step_and_render(model, data, renderer, curl_ctrl, frame_index, "hold curl", args)

    return {
        "output_video": str(args.output_video),
        "frames": frame_index,
        "fps": args.fps,
        "duration_sec": frame_index / args.fps,
        "final_time": float(data.time),
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=pathlib.Path, default=DEFAULT_MODEL, help="Path to CRAFT hand MJCF")
    parser.add_argument("--output-video", type=pathlib.Path, default=DEFAULT_OUTPUT, help="MP4 path to write")
    parser.add_argument("--camera", default="front", help="MuJoCo camera name")
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--sim-steps-per-frame", type=int, default=12)
    parser.add_argument("--curl-frames", type=int, default=60, help="Rendered frames to move from open to curl")
    parser.add_argument("--hold-frames", type=int, default=75, help="Rendered frames to hold the curl pose")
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
