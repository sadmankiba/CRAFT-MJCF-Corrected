"""Shared MuJoCo model helpers for CRAFT hand scripts."""

from __future__ import annotations

import pathlib
from dataclasses import dataclass

import mujoco
import numpy as np


REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_MODEL = REPO_ROOT / "craft_hand.xml"
DEFAULT_USE_DIR = REPO_ROOT / "use"


@dataclass(frozen=True)
class JointInfo:
    name: str
    type: int
    qpos_adr: int
    dof_adr: int
    range_low: float
    range_high: float
    limited: bool


@dataclass(frozen=True)
class ActuatorInfo:
    name: str
    joint_name: str | None
    ctrl_low: float
    ctrl_high: float
    ctrllimited: bool


def load_model(model_path: pathlib.Path) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def name_of(model: mujoco.MjModel, obj_type: int, obj_id: int) -> str:
    return mujoco.mj_id2name(model, obj_type, obj_id) or f"{obj_type}_{obj_id}"


def actuator_id_by_name(model: mujoco.MjModel) -> dict[str, int]:
    return {
        name_of(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id): actuator_id
        for actuator_id in range(model.nu)
    }


def actuator_joint_id(model: mujoco.MjModel, actuator_id: int) -> int:
    return int(model.actuator_trnid[actuator_id, 0])


def joint_qpos_adr(model: mujoco.MjModel, joint_id: int) -> int:
    return int(model.jnt_qposadr[joint_id])


def joint_range(model: mujoco.MjModel, joint_id: int) -> tuple[float, float]:
    low, high = model.jnt_range[joint_id]
    return float(low), float(high)


def actuator_ctrlrange(model: mujoco.MjModel, actuator_id: int) -> tuple[float, float]:
    low, high = model.actuator_ctrlrange[actuator_id]
    return float(low), float(high)


def joint_infos(model: mujoco.MjModel) -> list[JointInfo]:
    infos = []
    for joint_id in range(model.njnt):
        infos.append(
            JointInfo(
                name=name_of(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id),
                type=int(model.jnt_type[joint_id]),
                qpos_adr=joint_qpos_adr(model, joint_id),
                dof_adr=int(model.jnt_dofadr[joint_id]),
                range_low=float(model.jnt_range[joint_id, 0]),
                range_high=float(model.jnt_range[joint_id, 1]),
                limited=bool(model.jnt_limited[joint_id]),
            )
        )
    return infos


def actuator_infos(model: mujoco.MjModel) -> list[ActuatorInfo]:
    joint_names_by_id = {
        joint_id: name_of(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        for joint_id in range(model.njnt)
    }
    infos = []
    for actuator_id in range(model.nu):
        joint_id = actuator_joint_id(model, actuator_id)
        infos.append(
            ActuatorInfo(
                name=name_of(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id),
                joint_name=joint_names_by_id.get(joint_id),
                ctrl_low=float(model.actuator_ctrlrange[actuator_id, 0]),
                ctrl_high=float(model.actuator_ctrlrange[actuator_id, 1]),
                ctrllimited=bool(model.actuator_ctrllimited[actuator_id]),
            )
        )
    return infos


def initial_ctrl_from_qpos(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    *,
    degrees: bool = False,
) -> np.ndarray:
    ctrl = np.zeros(model.nu, dtype=float)
    for actuator_id in range(model.nu):
        joint_id = actuator_joint_id(model, actuator_id)
        qpos_adr = joint_qpos_adr(model, joint_id)
        low, high = actuator_ctrlrange(model, actuator_id)
        value = np.rad2deg(data.qpos[qpos_adr]) if degrees else data.qpos[qpos_adr]
        ctrl[actuator_id] = float(np.clip(value, low, high))
    return ctrl
