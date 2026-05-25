from dataclasses import dataclass

import mujoco

MUJOCO_XML_PATH = "craft_hand.xml"

@dataclass
class JointInfo:
    name: str
    type: int
    qpos_adr: int
    dof_adr: int
    range_low: float
    range_high: float
    limited: bool


@dataclass
class ActuatorInfo:
    name: str
    joint_name: str | None
    ctrl_low: float
    ctrl_high: float
    ctrllimited: bool
    
    
def joint_infos(model: mujoco.MjModel) -> list[JointInfo]:
    infos = []
    for joint_id in range(model.njnt):
        # for 'index_2', qpos_adr = 1, dof_adr = 1 
        # this means data.qpos[1] will provide angle of the 'index_2' joint, and data.qvel[1] will provide its velocity
        # For simple hinge joints like all CRAFT hand joints, qpos_adr and dof_adr are the same. For more complex joints (e.g., ball joints, free joints), dof_adr may differ from qpos_adr.
        
        infos.append(
            JointInfo(
                name=_name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id),
                type=int(model.jnt_type[joint_id]),
                qpos_adr=int(model.jnt_qposadr[joint_id]),
                dof_adr=int(model.jnt_dofadr[joint_id]),
                range_low=float(model.jnt_range[joint_id, 0]),
                range_high=float(model.jnt_range[joint_id, 1]),
                limited=bool(model.jnt_limited[joint_id]),
            )
        )
    return infos

def _name(model: mujoco.MjModel, obj_type: int, obj_id: int) -> str:
    return mujoco.mj_id2name(model, obj_type, obj_id) or f"{obj_type}_{obj_id}"


def actuator_infos(model: mujoco.MjModel) -> list[ActuatorInfo]:
    joint_names_by_id = {
        joint_id: _name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id) for joint_id in range(model.njnt)
    }
    infos = []
    for actuator_id in range(model.nu):
        trn_joint_id = int(model.actuator_trnid[actuator_id, 0])
        joint_name = joint_names_by_id.get(trn_joint_id)
        infos.append(
            ActuatorInfo(
                name=_name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id),
                joint_name=joint_name,
                ctrl_low=float(model.actuator_ctrlrange[actuator_id, 0]),
                ctrl_high=float(model.actuator_ctrlrange[actuator_id, 1]),
                ctrllimited=bool(model.actuator_ctrllimited[actuator_id]),
            )
        )
    return infos

def main():
    model = mujoco.MjModel.from_xml_path(MUJOCO_XML_PATH)
    data = mujoco.MjData(model)
    joints = joint_infos(model)
    actuators = actuator_infos(model)
    
    print("Joints:")
    for joint in joints:
        print(f"  {joint}")
    
    print("Actuators:")
    for actuator in actuators:
        print(f"  {actuator}")

if __name__ == "__main__":
    main()