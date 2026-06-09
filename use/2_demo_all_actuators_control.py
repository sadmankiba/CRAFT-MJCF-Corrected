"""Demo each CRAFT hand MuJoCo actuator one at a time.

For every actuator, the script moves its target joint from the initial value to
the minimum target, then to the maximum target, then back to the initial value,
with a short pause before the next actuator. It can render onscreen or save an
offscreen MP4.
"""

from __future__ import annotations

import argparse
import pathlib
import time
from dataclasses import dataclass

from craft_runtime import configure_headless_rendering

configure_headless_rendering("CRAFT_DEMO_XVFB")

import mujoco
import numpy as np

from craft_model import (
    DEFAULT_MODEL,
    DEFAULT_USE_DIR,
    actuator_ctrlrange,
    actuator_joint_id,
    joint_qpos_adr,
    joint_range,
    load_model,
    name_of,
)
from craft_render import CraftRenderer
from craft_sequences import interp


DEFAULT_OUTPUT = DEFAULT_USE_DIR / "demo_all_actuators.mp4"
DO_NOTHING_VIDEO_SECONDS = 5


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


def actuator_demo_infos(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    range_source: str,
) -> list[ActuatorDemoInfo]:
    """Create an object for each actuator containing info needed for the demo."""
    infos = []
    for actuator_id in range(model.nu):
        joint_id = actuator_joint_id(model, actuator_id)
        qpos_adr = joint_qpos_adr(model, joint_id)
        joint_low, joint_high = joint_range(model, joint_id)
        ctrl_low, ctrl_high = actuator_ctrlrange(model, actuator_id)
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


def step_to_target(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: CraftRenderer,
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
    renderer: CraftRenderer,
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


def run_do_nothing(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: CraftRenderer,
    args: argparse.Namespace,
) -> None:
    """Run from the zeroed pose without applying scripted controls."""
    scalar_joint_types = {int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)}
    for joint_id in range(model.njnt):
        if int(model.jnt_type[joint_id]) in scalar_joint_types:
            data.qpos[joint_qpos_adr(model, joint_id)] = 0.0
    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)
    lines = ["CRAFT all-actuators demo | manual control", "no scripted actuator controls"]

    if args.output_video is not None:
        frame_count = DO_NOTHING_VIDEO_SECONDS * args.fps
        print(f"Saving the first {DO_NOTHING_VIDEO_SECONDS} seconds without scripted controls")
        for _ in range(frame_count):
            for _ in range(args.sim_steps_per_frame):
                mujoco.mj_step(model, data)
            renderer.render(data, lines)
            if args.onscreen:
                time.sleep(max(0.0, 1.0 / args.fps))
        return

    print("Manual control enabled; close the viewer window or press Ctrl-C to exit.")
    try:
        while renderer.viewer_is_running():
            for _ in range(args.sim_steps_per_frame):
                mujoco.mj_step(model, data)
            renderer.render(data, lines)
            time.sleep(max(0.0, 1.0 / args.fps))
    except KeyboardInterrupt:
        print("\nClosing onscreen viewer")


def run_demo(args: argparse.Namespace) -> None:
    model, data = load_model(args.model)
    print(f"Loaded {args.model}")

    with CraftRenderer(
        model,
        data,
        output_video=args.output_video,
        onscreen=args.onscreen,
        camera=args.camera,
        fps=args.fps,
        overlay=args.overlay,
        progress_interval=100,
    ) as renderer:
        if args.do_nothing:
            run_do_nothing(model, data, renderer, args)
            return

        infos = actuator_demo_infos(model, data, args.range_source)
        initial_ctrl = np.zeros(model.nu, dtype=float)
        for info in infos:
            initial_ctrl[info.actuator_id] = info.initial

        frame_index = 0
        for info in infos:
            ctrl = initial_ctrl.copy()
            print(
                f"[{info.actuator_id + 1:02d}/{model.nu}] {info.actuator_name}: "
                f"initial={info.initial:+.4f}, min={info.minimum:+.4f}, max={info.maximum:+.4f}"
            )

            for target in interp(info.initial, info.minimum, args.steps_per_phase):
                frame_index = step_to_target(
                    model,
                    data,
                    renderer,
                    ctrl,
                    info,
                    target,
                    frame_index,
                    "initial -> min",
                    args,
                )
            for target in interp(info.minimum, info.maximum, args.steps_per_phase):
                frame_index = step_to_target(
                    model,
                    data,
                    renderer,
                    ctrl,
                    info,
                    target,
                    frame_index,
                    "min -> max",
                    args,
                )
            for target in interp(info.maximum, info.initial, args.steps_per_phase):
                frame_index = step_to_target(
                    model,
                    data,
                    renderer,
                    ctrl,
                    info,
                    target,
                    frame_index,
                    "max -> initial",
                    args,
                )
            frame_index = hold_target(
                model,
                data,
                renderer,
                ctrl,
                info,
                args.pause_steps,
                frame_index,
                "pause",
                args,
            )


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
        help="Path to save an offscreen MP4. Use --no-save-video to disable.",
    )
    parser.add_argument("--no-save-video", action="store_true", help="Disable offscreen video writing")
    parser.add_argument("--camera", default="front", help="MuJoCo camera name for offscreen rendering")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--sim-steps-per-frame", type=int, default=12)
    parser.add_argument("--steps-per-phase", type=int, default=45)
    parser.add_argument("--pause-steps", type=int, default=20)
    parser.add_argument("--overlay", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument(
        "--do-nothing",
        action="store_true",
        help="Run from the initial zeroed pose without scripted actuator controls",
    )
    parser.add_argument(
        "--range-source",
        choices=["joint", "actuator"],
        default="joint",
        help=(
            "Use compiled joint limits by default."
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

    args.model = args.model.resolve()
    if args.output_video:
        args.output_video = pathlib.Path(
            (args.output_video).with_suffix("").as_posix()
            + f"_fps_{args.fps}_phase_{args.steps_per_phase}_pause_{args.pause_steps}_sim_{args.sim_steps_per_frame}.mp4"
        )

    return args


def main() -> None:
    run_demo(parse_args())


if __name__ == "__main__":
    main()
