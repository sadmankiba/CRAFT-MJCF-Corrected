# CRAFT MuJoCo 


## How are the ranges derived and why are they different here?

```
JointInfo(name='index_2', type=3, qpos_adr=1, dof_adr=1, range_low=0.0, range_high=2.0943951023931953, limited=True)

ActuatorInfo(name='index_2', joint_name='index_2', ctrl_low=0.0, ctrl_high=90.0, ctrllimited=True)
```

In XML, there were 

```xml
<joint name="index_2" ... range="0 120"/>
<position name="index_2" joint="index_2" ctrlrange="0 90"/>
```

2.09 rad = 120 degrees. So, physical joint limit is 0 to 120 deg. But, the actuator controller command range is 0 to 90 degree, while the joint itself can physically move 0 - 120 deg. 


**A one non-thumb finger**
Using index as example:

```xml
index_1
index_2
index_3
index_4
```

These are four serial hinge joints along the finger:

| XML joint | Meaning | Anatomical-ish name | Actuated? |
|---|---|---|---|
| `index_1` | sideways spread at finger base | MCP side / abduction-adduction | yes |
| `index_2` | forward bend at finger base | MCP forward / flexion-extension | yes |
| `index_3` | middle finger bend | PIP | yes |
| `index_4` | fingertip bend | DIP | no, coupled |

So there are **4 joints** because the model includes both:
1. MCP side motion
2. MCP forward bending
3. PIP bending
4. DIP bending

But there are only **3 actuators per finger** because DIP is coupled to PIP:

```xml
<joint joint1="index_3" joint2="index_4" polycoef="0 1 0 0 0"/>
```

This makes `index_4` mirror / follow `index_3`. So controlling `index_3` bends both PIP and DIP together.

**Actuators**
These lines define position servos:

```xml
<position name="index_1" joint="index_1" .../>
<position name="index_2" joint="index_2" .../>
<position name="index_3" joint="index_3" .../>
```

In simulation, you control them with:

```python
data.ctrl[actuator_id] = target_position
mujoco.mj_step(model, data)
```

For a MuJoCo position actuator, `data.ctrl[i]` is the desired joint target. The actuator applies servo force to move the joint toward that target.

For the index finger:

| Actuator | Controls XML joint | Meaning |
|---|---|---|
| `index_1` | `index_1` | MCP side |
| `index_2` | `index_2` | MCP forward |
| `index_3` | `index_3` | PIP, with DIP coupled through `index_4` |

MCP sides 
- index_1: -45 towards middle finger, 0 - is a bit outwards from palm. 45 far away from middle finger.
- middle_1: -45 towards ring finger, 0 in the middle , 45 towards index finger.
- ring_1: -45 towards pinky, 0 in the mid, 45 towards middle.
- pinky_1: -45 away from ring, 0 in the mid, 45 towards ring.
- thumb_mcp: does not change anything. +ve moves slightly outwards.

MCP forward
- index_2: +2 makes vertical. 
- middle_2: +2 makes vertical.
- ring_2: +2 makes vertical.
- pinky_2: +2 makes vertical.
- thumb_2: always vertical. 0 does make it lie down. 

+2 -> 0 does not brings fi


index_3 -> 0 : finger tip and middle totally straight , +90 curled inwards. It seems very flexible. Just changing the control from 0 -> 2.2 degree curls the full finger. 

Has elasticity. If a finger is displaced by another finger, withdrawing the second's finger's force brings the first finger to original position. 

thumb_mcp  thumb_2 -> 0 kind of vertical, thumb_2 -> 90 makes thumb go slightly inwards. 



**Thumb**
Thumb is similar but named slightly differently:

| XML joint / actuator | Meaning |
|---|---|
| `thumb_mcp` | thumb base side/opposition-like motion |
| `thumb_2` | thumb forward/base bend |
| `thumb_3` | thumb PIP/IP bend |
| `thumb_4` | coupled distal bend, no direct actuator |

**How this relates to `hamer_craft_teleop.py`**
That file produces CRAFT API commands in this order:

```text
Ring:   PIP, MCP Forward, MCP Side
Index:  PIP, MCP Forward, MCP Side
Thumb:  PIP, MCP Forward, MCP Side
Middle: PIP, MCP Forward, MCP Side
Pinky:  PIP, MCP Forward, MCP Side
```

But the MJCF actuator order is different:

```text
index_1, index_2, index_3,
middle_1, middle_2, middle_3,
ring_1, ring_2, ring_3,
pinky_1, pinky_2, pinky_3,
thumb_mcp, thumb_2, thumb_3
```

So if you want to drive the MuJoCo model from `craft_values`, you need a reorder/map. For non-thumb fingers:

```text
CRAFT MCP Side    -> XML finger_1
CRAFT MCP Forward -> XML finger_2
CRAFT PIP         -> XML finger_3
XML finger_4      -> follows finger_3 automatically
```


## Why Does MuJoCo Seem Slow in Moving Joints?

If your MuJoCo model is behaving like a "slow," underdamped, or weak system that stalls before reaching its goal, it is almost always caused by one of two things:

1. Weak Actuator Gains ($Kp$ / $Kd$)

If you are using position control, your actuator acts like a PD controller. If the proportional gain ($Kp$) is too low, the motor won't generate enough torque to overcome gravity, inertia, or joint friction to reach the target position.

* **The Fix:** Increase the `kp` attribute in your MJCF XML file for that actuator.

2. Mismatch Between Control Step and Physics Step

MuJoCo advances the physics equations by a discrete time step, defined as `model.opt.timestep` (often set to $0.002$ seconds, or $500\text{ Hz}$). If your Python control loop only calls `mj_step()` once per control cycle but expects the robot to move significantly, it won't have enough physics updates to get there.

**How to Structure Your Simulation Loop?**

To allow the robot enough time to physically move to a target, you must run multiple simulation physics steps for every single "control/action" step.

Use a loop execution structure like this:

```python
import mujoco
import numpy as np

# Load your model and data
model = mujoco.MjModel.from_xml_path('robot.xml')
data = mujoco.MjData(model)

# Define your control rate (e.g., your policy runs at 50 Hz)
control_dt = 0.02  
physics_dt = model.opt.timestep  # e.g., 0.002 seconds (500 Hz)

# Calculate how many physics steps happen per control step
steps_per_action = int(control_dt / physics_dt)  # 0.02 / 0.002 = 10 steps

# Set your target joint position
# (Assuming position control actuators are configured in XML)
data.ctrl[0] = 1.57  # Target angle in radians

# --- THE CORRECT STEPPING LOOP ---
# Instead of sleeping, let MuJoCo integrate physics over multiple steps
for _ in range(steps_per_action):
    mujoco.mj_step(model, data)

# At this point, 20ms of simulation time has passed, 
# giving the actuators time to apply force and move the joints.
print(f"Current joint position after action step: {data.qpos[0]}")

```

**Quick Hardware/XML Tuning Checklist**

If you implement the loop above and the joints still move too slowly or stall out, check your MJCF (`.xml`) robot definition:

* Increase Gain: ```xml

```
*Try bumping up your `kp` value.*

```


* Check Force Limits: Ensure your `forcerange` isn't clamping the maximum torque too low, preventing the motor from lifting the arm/joint.
* Add Damping: If increasing `kp` makes the robot overshoot or oscillate wildly, increase the joint damping in the asset definition:
```xml
<joint name="joint_name" type="hinge" damping="5.0"/>

```


## Scripts

```sh
# No on-screen rendering and save video
python3 3_poses.py 

# On-screen rendering and do not save video 
python3 3_poses.py --onscreen --no-save-video

# With corrected xml
python3 3_poses.py --onscreen --no-save-video --model /home/sadman/Git-Repos/robot-ai/dex_manip/Dex4Lab/third_party/CRAFT-hand-MJCF/craft_hand_corrected.xml
```