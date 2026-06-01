# CRAFT-hand-MJCF

python3 -m mujoco.viewer --mjcf=craft_hand.xml

## Launching Craft hands in MuJoCo simulation

This will launch the tunable CRAFT hands + Pandas Arm XML objects into simulation.

As a prerequisite, you must have the [robosuite repository](https://github.com/Jaslavie/robosuite-craft) and the [plan-seq-learn repository](https://github.com/Jaslavie/plan-seq-learn) downloaded locally. The repo layout should look like this:
```
~/CRAFT-hand-MJCF/
    └── meshes_centered/
~/planseqlearn/
    └── robosuite/
```

To launch the simulation, run the following in the `psl-gpu` environment:

```bash
# make sure you are in the robosuite repo first
cd <path_to_robosuite>/robosuite

# this will launch a robosuite environment
python scripts/render_panda_craft_hand.py
```

## Architecture
Note that we use the prebuilt `Panda` robot for the arm.
- `/craft_hand_robosuite.xml` stores the revised CRAFT hands, compatible with the robot arm
- `/meshes_centered/` stores the centered CRAFT hand meshes used by the robosuite XML
- `/planseqlearn/robosuite/robosuite/scripts/render_panda_craft_hand.py` runs simulation environment

