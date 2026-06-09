"""Hard-coded CRAFT hand XML constants shared by the generator."""

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class LinkSpec:
    body: str
    joint: str
    mesh: str
    pos: str
    axis: str
    degree_range: str
    radian_range: str
    sdf_pos: str
    tip_site: Optional[str] = None


SCALE = "0.001 0.001 0.001"
MESH_FILES = {
    "base": "base.stl",
    "index1": "index1.stl",
    "index2": "index2.stl",
    "index3": "index3.stl",
    "index4": "index4.stl",
    "middle1": "middle1.stl",
    "middle2": "middle2.stl",
    "middle3": "middle3.stl",
    "middle4": "middle4.stl",
    "ring1": "ring1.stl",
    "ring2": "ring2.stl",
    "ring3": "ring3.stl",
    "ring4": "ring4.stl",
    "pinky1": "pinky1.stl",
    "pinky2": "pinky2.stl",
    "pinky3": "pinky3.stl",
    "pinky4": "pinky4.stl",
    "thumbmcp": "ThumbMCP.stl",
    "thumb2": "thumb2.stl",
    "thumb3": "thumb3.stl",
    "thumb4": "thumb4.stl",
}

FINGERS = {
    "index": (
        LinkSpec("index1", "index_1", "index1", "-0.008969 -0.092739 -0.068253", "0 1 0", "-10 45", "-0.785 0.785", "-0.00910715 -0.0820124 -0.077687"),
        LinkSpec("index2", "index_2", "index2", "-0.0139 -0.0821 -0.0862", "-1 0 0", "0 120", "0 2.094", "-0.00910567 -0.0821376 -0.104038"),
        LinkSpec("index3", "index_3", "index3", "-0.016077 -0.086888 -0.131325", "-1 0 0", "0 110", "0 1.920", "-0.00897743 -0.0825633 -0.142988"),
        LinkSpec("index4", "index_4", "index4", "-0.0161 -0.0869 -0.1547", "-1 0 0", "0 110", "0 1.920", "-0.00900117 -0.0834115 -0.166073", "index_tip"),
    ),
    "middle": (
        LinkSpec("middle1", "middle_1", "middle1", "0.012 -0.0927 -0.0783", "0 1 0", "-45 45", "-0.785 0.785", "0.0120929 -0.0820124 -0.087687"),
        LinkSpec("middle2", "middle_2", "middle2", "0.0085 -0.0821 -0.0962", "-1 0 0", "0 90", "0 1.571", "0.0120943 -0.0821376 -0.114038"),
        LinkSpec("middle3", "middle_3", "middle3", "0.0107 -0.0859 -0.142", "-1 0 0", "0 110", "0 1.920", "0.0122226 -0.0825633 -0.152988"),
        LinkSpec("middle4", "middle_4", "middle4", "0.0107 -0.0859 -0.164", "-1 0 0", "0 110", "0 1.920", "0.0121988 -0.0834115 -0.176073", "middle_tip"),
    ),
    "ring": (
        LinkSpec("ring1", "ring_1", "ring1", "0.033 -0.0927 -0.0683", "0 1 0", "-45 45", "-0.785 0.785", "0.0328929 -0.0820124 -0.077687"),
        LinkSpec("ring2", "ring_2", "ring2", "0.0293 -0.0821 -0.0862", "-1 0 0", "0 90", "0 1.571", "0.0328943 -0.0821376 -0.104038"),
        LinkSpec("ring3", "ring_3", "ring3", "0.0301 -0.0859 -0.132", "-1 0 0", "0 110", "0 1.920", "0.0330226 -0.0825633 -0.142988"),
        LinkSpec("ring4", "ring_4", "ring4", "0.0315 -0.0859 -0.154", "-1 0 0", "0 110", "0 1.920", "0.0329988 -0.0834115 -0.166073"),
    ),
    "pinky": (
        LinkSpec("pinky1", "pinky_1", "pinky1", "0.054 -0.0927 -0.0583", "0 1 0", "-45 45", "-0.785 0.785", "0.0538929 -0.0820124 -0.067687"),
        LinkSpec("pinky2", "pinky_2", "pinky2", "0.0574 -0.0821 -0.0762", "-1 0 0", "0 90", "0 1.571", "0.0538943 -0.0821376 -0.0940378"),
        LinkSpec("pinky3", "pinky_3", "pinky3", "0.0525 -0.0859 -0.122", "-1 0 0", "0 110", "0 1.920", "0.0540226 -0.0825633 -0.132988"),
        LinkSpec("pinky4", "pinky_4", "pinky4", "0.0525 -0.0859 -0.144", "-1 0 0", "0 110", "0 1.920", "0.0539988 -0.0834115 -0.156073"),
    ),
    "thumb": (
        LinkSpec("thumbmcp", "thumb_mcp", "thumbmcp", "0.006 -0.092 -0.029", "-0.57 0 -0.82", "-170 0", "-1.571 1.571", "-0.00330547 -0.0916974 -0.0294456"),
        LinkSpec("thumb2", "thumb_2", "thumb2", "-0.013 -0.100 -0.022", "0 1 0", "0 90", "0 1.571", "-0.02179 -0.0931973 -0.0391277"),
        LinkSpec("thumb3", "thumb_3", "thumb3", "-0.034 -0.098 -0.063", "-0.47 -0.82 0.33", "0 110", "0 1.920", "-0.0413803 -0.0917959 -0.0705677"),
        LinkSpec("thumb4", "thumb_4", "thumb4", "-0.047 -0.096 -0.081", "-0.48 -0.84 0.27", "0 110", "0 1.920", "-0.0561574 -0.0892223 -0.0889218", "thumb_tip"),
    ),
}

ACTUATED_JOINTS = (
    "index_1", "index_2", "index_3",
    "middle_1", "middle_2", "middle_3",
    "ring_1", "ring_2", "ring_3",
    "pinky_1", "pinky_2", "pinky_3",
    "thumb_mcp", "thumb_2", "thumb_3",
)

def actuator_table(side_range, forward_range, curl_range, strong_kp, strong_kv, curl_kp, curl_kv):
    table = {}
    for joint in ACTUATED_JOINTS:
        is_side = joint.endswith("_1") or joint == "thumb_mcp"
        is_forward = joint.endswith("_2") or joint == "thumb_2"
        table[joint] = {
            "ctrlrange": side_range if is_side else forward_range if is_forward else curl_range,
            "kp": strong_kp if is_side or is_forward else curl_kp,
            "kv": strong_kv if is_side or is_forward else curl_kv,
        }
    return table


ORIGINAL_ACTUATORS = actuator_table("-45 45", "0 90", "0 110", "0.5", "0.1", "0.1", "0.1")
CORRECTED_ACTUATORS = actuator_table("-1.571 1.571", "-0.392 2.0", "0 1.920", "2.0", "0.2", "0.1", "0.1")
ROBOSUITE_ACTUATORS = actuator_table("-1.571 1.571", "0 2.0", "0 1.920", "0.5", "0.1", "0.2", "0.05")
ROBOSUITE_ENV_ACTUATORS = actuator_table("-1.571 1.571", "-0.392 2.0", "0 1.920", "2.0", "0.2", "0.4", "0.1")

VARIANTS = {
    "original": {
        "output": "craft_hand.xml",
        "model": "craft_hand",
        "angle": "degree",
        "meshdir": "meshes",
        "ranges": "degree_range",
        "actuators": ORIGINAL_ACTUATORS,
        "scene": True,
        "robosuite": False,
    },
    "corrected": {
        "output": "craft_hand_corrected.xml",
        "model": "craft_hand",
        "angle": "radian",
        "meshdir": "meshes",
        "ranges": "radian_range",
        "actuators": CORRECTED_ACTUATORS,
        "scene": True,
        "robosuite": False,
        "comment": "Changes\n- Set compiler angle=\"radian\" so joint ranges are interpreted in radians\n- Set actuator ctrlrange in radians allowing -ve min values",
    },
    "robosuite": {
        "output": "craft_hand_robosuite.xml",
        "model": "craft_hand_robosuite",
        "angle": "radian",
        "meshdir": ".",
        "ranges": "radian_range",
        "actuators": ROBOSUITE_ACTUATORS,
        "joint_defaults": {"armature": "0.01", "damping": "0.02", "frictionloss": "0.001"},
        "scene": False,
        "robosuite": True,
    },
    "robosuite_env": {
        "output": "craft_hand_robosuite_env.xml",
        "model": "craft_hand_robosuite_env",
        "angle": "radian",
        "meshdir": ".",
        "inertiagrouprange": "0 0", # ensures only collision geoms contribute inertia
        "ranges": "radian_range",
        "actuators": ROBOSUITE_ENV_ACTUATORS,
        "joint_defaults": {"armature": "0.01", "damping": "0.02", "frictionloss": "0.001"},
        "scene": True,
        "robosuite": True,
        "show_integration_sites": False,
        "base_quat": "1 0 0 0",
    },
}

ALIASES = {
    "craft_hand": "original",
    "craft_hand.xml": "original",
    "craft_hand_corrected": "corrected",
    "craft_hand_corrected.xml": "corrected",
    "craft_hand_robosuite": "robosuite",
    "craft_hand_robosuite.xml": "robosuite",
    "craft_hand_robosuite_env": "robosuite_env",
    "craft_hand_robosuite_env.xml": "robosuite_env",
}
