# CRAFT MuJoCo Scripts

The scripts in [`use/`](../use/) provide small, standalone examples for
inspecting and controlling the CRAFT hand in MuJoCo.

Run the commands below from the `CRAFT-hand-MJCF` repository root. All scripts
use [`craft_hand_robosuite_env.xml`](../craft_hand_robosuite_env.xml) by
default.

## Quick Start

| Goal | Command |
|---|---|
| Inspect joints and actuators | `python use/1_load_craft.py` |
| Save a video that exercises every actuator | `python use/2_demo_all_actuators_control.py` |
| View the actuator demo interactively | `python use/2_demo_all_actuators_control.py --onscreen --no-save-video` |
| Save videos of all predefined poses | `python use/3_poses.py` |
| View one pose interactively | `python use/3_poses.py --pose victory --onscreen --no-save-video` |

Use `python use/<script>.py --help` to see the complete CLI for a script.

## 1. Inspect the Model

**Script:** [`use/1_load_craft.py`](../use/1_load_craft.py)

Loads the default model and prints its compiled joint and actuator metadata.
This is the fastest way to verify that MuJoCo can load the MJCF and to inspect
names, ranges, IDs, and actuator-to-joint mappings.

```bash
python use/1_load_craft.py
```

This script only prints model information. It does not step the simulation or
open a renderer.

## 2. Exercise Every Actuator

**Script:** [`use/2_demo_all_actuators_control.py`](../use/2_demo_all_actuators_control.py)

Exercises each actuator in sequence. For every actuator, the script:

1. Resets the other actuators to their initial targets.
2. Interpolates the active actuator from its initial target to its minimum.
3. Moves from the minimum to the maximum.
4. Returns to the initial target and pauses.

By default, it renders offscreen, saves an MP4, and uses compiled joint limits
as motion targets. Use actuator control ranges when you specifically need to
inspect commanded limits; some CRAFT MJCF variants contain degree-like
`ctrlrange` values that are not suitable as radian targets.

### Common Commands

```bash
# Save an offscreen video using the defaults
python use/2_demo_all_actuators_control.py

# Open the passive MuJoCo viewer without saving a video
python use/2_demo_all_actuators_control.py --onscreen --no-save-video

# Manually control actuators from the viewer after starting at the zeroed pose
python use/2_demo_all_actuators_control.py --do-nothing --onscreen --no-save-video

# Simulate and save the first five seconds without scripted actuator controls
python use/2_demo_all_actuators_control.py --do-nothing

# Exercise the actuators from another MJCF model
python use/2_demo_all_actuators_control.py --model craft_hand_corrected.xml

# Save a faster, lower-FPS debugging run without text overlays
python use/2_demo_all_actuators_control.py \
  --fps 10 \
  --steps-per-phase 10 \
  --pause-steps 5 \
  --sim-steps-per-frame 3 \
  --no-overlay

python use/2_demo_all_actuators_control.py --model craft_hand_robosuite_env.xml --steps-per-phase 30 --pause-steps 15 --range-source actuator
python use/2_demo_all_actuators_control.py --do-nothing --onscreen --no-save-video --model craft_hand_robosuite_env.xml
```

### Important Options

| Option | Default | Description |
|---|---:|---|
| `--model PATH` | `craft_hand_robosuite_env.xml` | Selects the MJCF model to load. |
| `--onscreen` | disabled | Opens a passive MuJoCo viewer. |
| `--output-video PATH` | `use/demo_all_actuators.mp4` | Sets the base output path for the offscreen MP4. |
| `--no-save-video` | disabled | Disables offscreen video writing. |
| `--camera NAME` | `front` | Selects the named camera used for offscreen rendering. |
| `--fps N` | `30` | Sets the output video frame rate. |
| `--sim-steps-per-frame N` | `12` | Sets the number of physics steps performed before each rendered frame. |
| `--steps-per-phase N` | `45` | Sets the interpolation frames for each movement phase. |
| `--pause-steps N` | `20` | Sets the rendered pause frames after each actuator. |
| `--overlay` / `--no-overlay` | overlay enabled | Shows or hides actuator, phase, and target text in saved frames. |
| `--do-nothing` | disabled | Starts from the zeroed pose and runs physics without scripted actuator commands. Use the viewer controls during onscreen runs; video runs save the first five seconds and exit. |
| `--range-source joint\|actuator` | `joint` | Chooses compiled joint limits or raw actuator control ranges as movement targets. |

The script appends its timing settings to the output filename. For example, the
default output becomes:

```text
use/demo_all_actuators_fps_30_phase_45_pause_20_sim_12.mp4
```

## 3. Render Predefined Poses

**Script:** [`use/3_poses.py`](../use/3_poses.py)

Interpolates from the model's initial configuration to one or more predefined
poses, then holds each pose. Available poses are:

- `beautiful`: a pinch-like pose with partially curled fingers
- `curl`: all fingers and the thumb curled inward
- `spread`: fingers open and spread sideways
- `victory`: index and middle fingers open; remaining digits curled
- `all`: renders every pose in alphabetical order

Pose targets are specified in radians and clipped to each actuator's compiled
control range.

### Common Commands

```bash
# Save one video per predefined pose
python use/3_poses.py

# Save only the victory pose
python use/3_poses.py --pose victory

# View the victory pose and keep the viewer open after the animation
python use/3_poses.py --pose victory --onscreen --no-save-video

# Render a pose with another MJCF model
python use/3_poses.py \
  --pose curl \
  --model craft_hand_corrected.xml \
  --output-video use/output/corrected.mp4
```

### Important Options

| Option | Default | Description |
|---|---:|---|
| `--pose NAME` | `all` | Selects `beautiful`, `curl`, `spread`, `victory`, or `all`. |
| `--model PATH` | `craft_hand_robosuite_env.xml` | Selects the MJCF model to load. |
| `--onscreen` | disabled | Opens a passive MuJoCo viewer. The final pose remains visible until the viewer closes. |
| `--output-video PATH` | `use/pose.mp4` | Sets the base output path for saved videos. |
| `--no-save-video` | disabled | Disables offscreen video writing. |
| `--fps N` | `30` | Sets the output video frame rate. |
| `--sim-steps-per-frame N` | `12` | Sets the number of physics steps performed before each rendered frame. |
| `--overlay` / `--no-overlay` | overlay enabled | Shows or hides pose and phase text in saved frames. |

The pose name is appended to the output filename unless it is already present.
With the defaults, `--pose all` creates:

```text
use/pose_beautiful.mp4
use/pose_curl.mp4
use/pose_spread.mp4
use/pose_victory.mp4
```

## Shared Helpers

The runnable examples use these shared modules:

| Module | Responsibility |
|---|---|
| [`craft_model.py`](../use/craft_model.py) | Loads the default MJCF and exposes joint, actuator, range, and initial-control helpers. |
| [`craft_render.py`](../use/craft_render.py) | Manages passive-viewer rendering, offscreen rendering, overlays, and MP4 writing. |
| [`craft_runtime.py`](../use/craft_runtime.py) | Configures EGL or `xvfb-run` for headless rendering. |
| [`craft_sequences.py`](../use/craft_sequences.py) | Provides scalar and control-vector interpolation helpers. |

## Rendering and Troubleshooting

- A run must have at least one output: keep the default video path, pass
  `--output-video`, or enable `--onscreen`.
- `--onscreen` requires an active `DISPLAY` or `WAYLAND_DISPLAY`. Use offscreen
  video rendering on a headless server.
- Offscreen rendering automatically configures EGL when no display server is
  available. The actuator demo also uses `xvfb-run` when it is installed.
- Reduce `--steps-per-phase`, `--pause-steps`, or `--sim-steps-per-frame` to
  shorten actuator-demo debugging runs.
- Increasing `--sim-steps-per-frame` gives the position actuators more
  simulation time to approach each target before the next frame.
- Use `--no-overlay` when you want clean saved frames without diagnostic text.
