"""Runtime setup helpers for CRAFT MuJoCo scripts."""

from __future__ import annotations

import os
import shutil
import sys


def configure_headless_rendering(reexec_env_var: str, *, use_xvfb: bool = True) -> None:
    """Configure MuJoCo rendering for machines without an active display."""
    headless = not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY")
    if not headless:
        return

    if use_xvfb and not os.environ.get(reexec_env_var) and shutil.which("xvfb-run"):
        env = os.environ.copy()
        env[reexec_env_var] = "1"
        os.execvpe("xvfb-run", ["xvfb-run", "-a", sys.executable, *sys.argv], env)

    os.environ.setdefault("MUJOCO_GL", "egl")
    os.environ.setdefault("PYOPENGL_PLATFORM", "egl")
