# CRAFT XML Variations

This repo keeps three MJCF versions of the same CRAFT hand. They share the same basic hand topology: one palm/base mesh, five fingers, four bodies per finger, four hinge joints per finger, equality constraints that mirror joint 4 to joint 3, and 15 position actuators that command the first three joints of each finger.

Use the generator from the repo root:

```bash
python generate_xml.py original
python generate_xml.py corrected
python generate_xml.py robosuite
```

The only argument is the variant name. The script writes `craft_hand.xml`, `craft_hand_corrected.xml`, or `craft_hand_robosuite.xml`.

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
