"""Shared rendering helpers for CRAFT hand MuJoCo scripts."""

from __future__ import annotations

import pathlib

import cv2
import imageio.v2 as imageio
import mujoco
import numpy as np


DEFAULT_WIDTH = 960
DEFAULT_HEIGHT = 544


def overlay_text(
    frame: np.ndarray,
    lines: list[str],
    *,
    box_width: int = 900,
    x: int = 18,
    y0: int = 30,
    line_height: int = 28,
    font_scale: float = 0.72,
) -> np.ndarray:
    image = frame.copy()
    cv2.rectangle(
        image,
        (8, 8),
        (box_width, 8 + line_height * len(lines) + 12),
        (0, 0, 0),
        -1,
    )
    for index, line in enumerate(lines):
        cv2.putText(
            image,
            line,
            (x, y0 + index * line_height),
            cv2.FONT_HERSHEY_SIMPLEX,
            font_scale,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
    return image


class CraftRenderer:
    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        *,
        output_video: pathlib.Path | None = None,
        onscreen: bool = False,
        camera: str = "front",
        fps: int = 30,
        width: int = DEFAULT_WIDTH,
        height: int = DEFAULT_HEIGHT,
        overlay: bool = True,
        overlay_box_width: int = 900,
        overlay_font_scale: float = 0.72,
        overlay_line_height: int = 28,
        overlay_y0: int = 30,
        progress_interval: int | None = None,
    ) -> None:
        self.model = model
        self.data = data
        self.output_video = output_video
        self.onscreen = onscreen
        self.camera = camera
        self.fps = fps
        self.width = width
        self.height = height
        self.overlay = overlay
        self.overlay_box_width = overlay_box_width
        self.overlay_font_scale = overlay_font_scale
        self.overlay_line_height = overlay_line_height
        self.overlay_y0 = overlay_y0
        self.progress_interval = progress_interval
        self.renderer: mujoco.Renderer | None = None
        self.writer = None
        self.viewer = None
        self.frame_count = 0

    def __enter__(self) -> "CraftRenderer":
        if self.output_video is not None:
            self.output_video.parent.mkdir(parents=True, exist_ok=True)
            self.renderer = mujoco.Renderer(self.model, height=self.height, width=self.width)
            self.writer = imageio.get_writer(self.output_video, fps=self.fps)
            print(f"Saving video to {self.output_video}")

        if self.onscreen:
            from mujoco import viewer

            self.viewer = viewer.launch_passive(self.model, self.data)

        return self

    def render(self, data: mujoco.MjData, lines: list[str]) -> None:
        if self.writer is not None and self.renderer is not None:
            self.renderer.update_scene(data, camera=self.camera)
            frame = self.renderer.render()
            if self.overlay:
                frame = overlay_text(
                    frame,
                    lines,
                    box_width=self.overlay_box_width,
                    y0=self.overlay_y0,
                    line_height=self.overlay_line_height,
                    font_scale=self.overlay_font_scale,
                )
            self.writer.append_data(frame)
            self.frame_count += 1
            if self.progress_interval and self.frame_count % self.progress_interval == 0:
                print(f"Saved frame {self.frame_count}")

        if self.viewer is not None:
            self.viewer.sync()

    def viewer_is_running(self) -> bool:
        return self.viewer is not None and self.viewer.is_running()

    def sync_viewer(self) -> None:
        if self.viewer is not None:
            self.viewer.sync()

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.writer is not None:
            self.writer.close()
        if self.renderer is not None:
            self.renderer.close()
        if self.viewer is not None:
            self.viewer.close()
