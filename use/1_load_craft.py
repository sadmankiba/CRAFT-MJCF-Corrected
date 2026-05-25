from craft_model import DEFAULT_MODEL, actuator_infos, joint_infos, load_model


def main():
    model, _ = load_model(DEFAULT_MODEL)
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
