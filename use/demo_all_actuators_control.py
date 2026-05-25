"""Demo each CRAFT hand MuJoCo actuator one at a time.

For every actuator, the script moves its target joint from the initial value to
the minimum target, then to the maximum target, then back to the initial value,
with a short pause before the next actuator. It can render onscreen or save an
offscreen MP4.
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import shutil
import sys
import time
from dataclasses import asdict, dataclass
from typing import Iterable

import cv2
import imageio.v2 as imageio

if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
    if not os.environ.get("CRAFT_DEMO_XVFB") and shutil.which("xvfb-run"):
        env = os.environ.copy()
        env["CRAFT_DEMO_XVFB"] = "1"
        os.execvpe("xvfb-run", ["xvfb-run", "-a", sys.executable, *sys.argv], env)
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np


REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_MODEL = REPO_ROOT / "craft_hand.xml"
DEFAULT_OUTPUT = REPO_ROOT / "use" / "demo_all_actuators.mp4"
DEFAULT_SUMMARY = REPO_ROOT / "use" / "demo_all_actuators_summary.json"


@dataclass
class ActuatorDemoInfo:
    actuator_id: int
    actuator_name: str
    joint_id: int
    joint_name: str
    initial: float
    minimum: float
    maximum: float
    ctrlrange_low: float
    ctrlrange_high: float
    joint_range_low: float
    joint_range_high: float


def name_of(model: mujoco.MjModel, obj_type: int, obj_id: int) -> str:
    return mujoco.mj_id2name(model, obj_type, obj_id) or f"{obj_type}_{obj_id}"


def actuator_demo_infos(model: mujoco.MjModel, data: mujoco.MjData, range_source: str) -> list[ActuatorDemoInfo]:
    infos = []
    for actuator_id in range(model.nu):
        joint_id = int(model.actuator_trnid[actuator_id, 0])
        qpos_adr = int(model.jnt_qposadr[joint_id])
        joint_low, joint_high = [float(v) for v in model.jnt_range[joint_id]]
        ctrl_low, ctrl_high = [float(v) for v in model.actuator_ctrlrange[actuator_id]]
        initial = float(data.qpos[qpos_adr])

        if range_source == "actuator":
            minimum, maximum = ctrl_low, ctrl_high
        else:
            minimum, maximum = joint_low, joint_high

        infos.append(
            ActuatorDemoInfo(
                actuator_id=actuator_id,
                actuator_name=name_of(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id),
                joint_id=joint_id,
                joint_name=name_of(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id),
                initial=float(np.clip(initial, minimum, maximum)),
                minimum=minimum,
                maximum=maximum,
                ctrlrange_low=ctrl_low,
                ctrlrange_high=ctrl_high,
                joint_range_low=joint_low,
                joint_range_high=joint_high,
            )
        )
    return infos


def interp(start: float, end: float, num_steps: int) -> Iterable[float]:
    if num_steps <= 1:
        yield end
        return
    for alpha in np.linspace(0.0, 1.0, num_steps):
        yield float((1.0 - alpha) * start + alpha * end)


def overlay_text(frame: np.ndarray, lines: list[str]) -> np.ndarray:
    image = frame.copy()
    x, y0 = 18, 30
    line_height = 28
    cv2.rectangle(image, (8, 8), (900, 8 + line_height * len(lines) + 12), (0, 0, 0), -1)
    for idx, line in enumerate(lines):
        cv2.putText(
            image,
            line,
            (x, y0 + idx * line_height),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
    return image


class DemoRenderer:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, args: argparse.Namespace):
        self.model = model
        self.data = data
        self.args = args
        self.renderer = None
        self.writer = None
        self.viewer = None
        self.frame_count = 0

    def __enter__(self) -> "DemoRenderer":
        if self.args.output_video:
            self.args.output_video.parent.mkdir(parents=True, exist_ok=True)
            self.renderer = mujoco.Renderer(self.model, height=self.args.height, width=self.args.width)
            self.writer = imageio.get_writer(self.args.output_video, fps=self.args.fps)
            print(f"Saving video to {self.args.output_video}")
        if self.args.onscreen:
            from mujoco import viewer

            self.viewer = viewer.launch_passive(self.model, self.data)
        return self

    def render(self, data: mujoco.MjData, lines: list[str]) -> None:
        if self.writer is not None and self.renderer is not None:
            self.renderer.update_scene(data, camera=self.args.camera)
            frame = self.renderer.render()
            if self.args.overlay:
                frame = overlay_text(frame, lines)
            self.writer.append_data(frame)
            self.frame_count += 1
            if self.frame_count % 100 == 0:
                print(f"Saved frame {self.frame_count}")

        if self.viewer is not None:
            self.viewer.sync()

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.writer is not None:
            self.writer.close()
        if self.renderer is not None:
            self.renderer.close()
        if self.viewer is not None:
            self.viewer.close()


def step_to_target(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: DemoRenderer,
    ctrl: np.ndarray,
    info: ActuatorDemoInfo,
    target: float,
    frame_index: int,
    phase: str,
    args: argparse.Namespace,
) -> int:
    ctrl[info.actuator_id] = target
    data.ctrl[:] = ctrl
    for _ in range(args.sim_steps_per_frame):
        mujoco.mj_step(model, data)

    target_deg = np.degrees(target)
    lines = [
        f"CRAFT all-actuators demo | actuator {info.actuator_id + 1}/{model.nu}: {info.actuator_name}",
        f"joint: {info.joint_name} | phase: {phase}",
        f"target: {target:+.4f} rad ({target_deg:+.1f} deg) | frame: {frame_index}",
    ]
    renderer.render(data, lines)
    if args.onscreen:
        time.sleep(max(0.0, 1.0 / args.fps))
    return frame_index + 1


def hold_target(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: DemoRenderer,
    ctrl: np.ndarray,
    info: ActuatorDemoInfo,
    steps: int,
    frame_index: int,
    phase: str,
    args: argparse.Namespace,
) -> int:
    for _ in range(steps):
        frame_index = step_to_target(
            model,
            data,
            renderer,
            ctrl,
            info,
            ctrl[info.actuator_id],
            frame_index,
            phase,
            args,
        )
    return frame_index


def run_demo(args: argparse.Namespace) -> dict:
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    infos = actuator_demo_infos(model, data, args.range_source)
    initial_ctrl = np.zeros(model.nu, dtype=float)
    for info in infos:
        initial_ctrl[info.actuator_id] = info.initial

    frame_index = 0
    max_abs_qvel = 0.0
    max_abs_qacc = 0.0
    max_contacts = 0

    with DemoRenderer(model, data, args) as renderer:
        for info in infos:
            ctrl = initial_ctrl.copy()
            print(
                f"[{info.actuator_id + 1:02d}/{model.nu}] {info.actuator_name}: "
                f"initial={info.initial:+.4f}, min={info.minimum:+.4f}, max={info.maximum:+.4f}"
            )

            for target in interp(info.initial, info.minimum, args.steps_per_phase):
                frame_index = step_to_target(model, data, renderer, ctrl, info, target, frame_index, "initial -> min", args)
            for target in interp(info.minimum, info.maximum, args.steps_per_phase):
                frame_index = step_to_target(model, data, renderer, ctrl, info, target, frame_index, "min -> max", args)
            for target in interp(info.maximum, info.initial, args.steps_per_phase):
                frame_index = step_to_target(model, data, renderer, ctrl, info, target, frame_index, "max -> initial", args)
            frame_index = hold_target(model, data, renderer, ctrl, info, args.pause_steps, frame_index, "pause", args)

            max_abs_qvel = max(max_abs_qvel, float(np.max(np.abs(data.qvel))) if model.nv else 0.0)
            max_abs_qacc = max(max_abs_qacc, float(np.max(np.abs(data.qacc))) if model.nv else 0.0)
            max_contacts = max(max_contacts, int(data.ncon))

    return {
        "model": str(args.model),
        "output_video": str(args.output_video) if args.output_video else None,
        "range_source": args.range_source,
        "camera": args.camera,
        "fps": args.fps,
        "frames": frame_index,
        "sim_steps_per_frame": args.sim_steps_per_frame,
        "steps_per_phase": args.steps_per_phase,
        "pause_steps": args.pause_steps,
        "dt": float(model.opt.timestep),
        "nu": int(model.nu),
        "nq": int(model.nq),
        "nv": int(model.nv),
        "max_abs_qvel": max_abs_qvel,
        "max_abs_qacc": max_abs_qacc,
        "max_contacts": max_contacts,
        "actuators": [asdict(info) for info in infos],
        "status": "ok",
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=pathlib.Path, default=DEFAULT_MODEL)
    parser.add_argument("--onscreen", action="store_true", help="Render in a MuJoCo passive viewer")
    parser.add_argument(
        "--output-video",
        type=pathlib.Path,
        default=DEFAULT_OUTPUT,
        help="Path to save an offscreen MP4. Use --no-save-video to disable.",
    )
    parser.add_argument("--no-save-video", action="store_true", help="Disable offscreen video writing")
    parser.add_argument("--summary-json", type=pathlib.Path, default=DEFAULT_SUMMARY)
    parser.add_argument("--camera", default="front", help="MuJoCo camera name for offscreen rendering")
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=544)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--sim-steps-per-frame", type=int, default=12)
    parser.add_argument("--steps-per-phase", type=int, default=45)
    parser.add_argument("--pause-steps", type=int, default=20)
    parser.add_argument("--overlay", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument(
        "--range-source",
        choices=["joint", "actuator"],
        default="joint",
        help=(
            "Use compiled joint limits by default. The raw actuator ctrlrange in this MJCF is specified "
            "as degree-like values, so --range-source actuator is mainly for debugging."
        ),
    )
    args = parser.parse_args()
    if args.no_save_video:
        args.output_video = None
    if args.output_video is None and not args.onscreen:
        parser.error("Nothing to render: choose --onscreen or provide --output-video")
    if args.fps <= 0:
        parser.error("--fps must be positive")
    if args.sim_steps_per_frame <= 0:
        parser.error("--sim-steps-per-frame must be positive")
    return args


def main() -> None:
    args = parse_args()
    summary = run_demo(args)
    if args.summary_json is not None:
        args.summary_json.parent.mkdir(parents=True, exist_ok=True)
        args.summary_json.write_text(json.dumps(summary, indent=2) + "\n")
    print(
        json.dumps(
            {
                "status": summary["status"],
                "output_video": summary["output_video"],
                "summary_json": str(args.summary_json) if args.summary_json else None,
                "actuators": summary["nu"],
                "frames": summary["frames"],
                "max_abs_qvel": summary["max_abs_qvel"],
                "max_abs_qacc": summary["max_abs_qacc"],
                "max_contacts": summary["max_contacts"],
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
