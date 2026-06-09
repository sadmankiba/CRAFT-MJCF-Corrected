# CRAFT XML Variations

This repo keeps four MJCF versions of the same CRAFT hand. They share the same basic hand topology: one palm/base mesh, five fingers, four bodies per finger, four hinge joints per finger, equality constraints that mirror joint 4 to joint 3, and 15 position actuators that command the first three joints of each finger.

Use the generator from the repo root:

```bash
python generate_xml.py original
python generate_xml.py corrected
python generate_xml.py robosuite
python generate_xml.py robosuite_env
```

The only argument is the variant name. The script writes the corresponding XML file in the repository root.

## `craft_hand.xml`

This is the original standalone MuJoCo model. It includes a simple world scene with floor, lights, cameras, visual defaults, and the raw Fusion mesh files from `meshes/`.

Important traits:

- Uses `compiler angle="degree"`.
- Joint ranges and actuator `ctrlrange` values are expressed in degrees.
- Finger geoms are plain mesh geoms.
- It is easiest to load directly as a small MuJoCo hand demo.

## `craft_hand_corrected.xml`

This keeps the standalone scene and raw `meshes/` assets, but converts the hand model to radians.

Important traits:

- Uses `compiler angle="radian"`.
- Joint ranges and actuator `ctrlrange` values are expressed in radians.
- MCP side and forward actuators use stronger gains than the original model.
- Forward actuators allow small negative targets, which helps the hand open and relax around neutral poses.

This is the best standalone reference when comparing commanded CRAFT joint values to physical hand motion.

## `craft_hand_robosuite.xml`

This is the robosuite gripper version. It removes the standalone world scene and adds the structure robosuite expects around the hand.

Important traits:

- Uses `compiler angle="radian"` and `meshdir="."`.
- Uses centered meshes from `meshes_centered/`.
- Adds `ft_frame`, `grip_site`, `ee_x`, `ee_y`, `ee_z`, and `grip_site_cylinder` sites for robosuite integration.
- Adds force and torque sensors at `ft_frame`.
- Splits each visual link into two SDF geoms: transparent collision geoms in group 0 and visible non-collision geoms in group 1.
- Uses moderate MCP gains and stronger distal curl gains than the first robosuite draft, so rollout control tracks fingertip motion better while still going through MuJoCo dynamics.
- Excludes palm-to-first-link and adjacent-link contacts, while keeping external object contacts available through the SDF collision geoms.

This variant is designed to be embedded as a robosuite gripper, not loaded as a complete standalone scene.

## `craft_hand_robosuite_env.xml`

This combines the exact robosuite hand structure with the standalone test
scene from `craft_hand_corrected.xml`.

Important traits:

- Uses the robosuite centered meshes, SDF collision/visual geoms, sites,
  sensors, joint defaults, and actuator settings.
- Includes the standalone floor, light, named cameras, textures, and
  `1920 x 1080` offscreen framebuffer.
- Keeps robosuite integration sites but makes the visible grip guides
  transparent so they do not hide the hand in standalone renders.
- Places the root body with an identity world quaternion so the hand is
  framed by the standalone cameras; the robot-attachment quaternion remains
  unchanged in `craft_hand_robosuite.xml`.
- Can be loaded directly by scripts under `use/`, including `3_poses.py`,
  while `craft_hand_robosuite.xml` remains an embeddable gripper fragment.
