# CRAFT MuJoCo 


How are the ranges derived and why are they different here?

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