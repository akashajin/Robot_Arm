import mujoco
import math
import scipy.optimize
import numpy as np
import mujoco.viewer
import time



def FK(model, data,q):
    data.joint("servo1_rotation").qpos = q[0]
    data.joint("servo2_rotation").qpos = q[1]
    data.joint("servo3_rotation").qpos = q[2]
    data.joint("servo4_rotation").qpos = q[3]
    data.joint("servo5_rotation").qpos = q[4]

    mujoco.mj_forward(model, data)
    return data.site("gripper_center").xpos.copy()

def residual(q, model, data, target):
    pos = FK(model, data, q)
    return pos - target

def interpolate_simulation(sim_data, target_q, target_pos, seconds, hold_time=2.0, viewer=None):
    start_time = sim_data.time
    initial_q = sim_data.qpos.copy()
    print(f"Initial joint angles: {initial_q[0:5]}")
    next_print_time = start_time + 0.1
    while (sim_data.time - start_time) < seconds:
        alpha = (sim_data.time - start_time) / seconds
        interpolated_q = ((1 - alpha) * initial_q[0:5]) + (alpha * target_q)
        sim_data.ctrl[0:5] = interpolated_q
        mujoco.mj_forward(model, sim_data)
        sim_data.qfrc_applied[:5] = sim_data.qfrc_bias[:5]
        mujoco.mj_step(model, sim_data)
        if viewer is not None:
            viewer.sync()
            time.sleep(model.opt.timestep)
        if sim_data.time >= next_print_time:
            next_print_time += 0.1
            print(f"time {sim_data.time:.1f}: qpos={sim_data.qpos[0:5]}, gripper_center={sim_data.site('gripper_center').xpos}")
    
    while (sim_data.time - start_time) < (seconds + hold_time):
        sim_data.ctrl[0:5] = target_q
        mujoco.mj_forward(model, sim_data)
        sim_data.qfrc_applied[:5] = sim_data.qfrc_bias[:5]

        mujoco.mj_step(model, sim_data)
        if viewer is not None:
            viewer.sync()
            time.sleep(model.opt.timestep)
        if sim_data.time >= next_print_time:
            next_print_time += 0.1
            print(f"time {sim_data.time:.1f}: qpos={sim_data.qpos[0:5]}, gripper_center={sim_data.site('gripper_center').xpos}")

    #testing errors
    print("IK target:", result.x)
    print("Actuator commands:", sim_data.ctrl[:5])
    print("Actual positions:", sim_data.qpos[:5])
    print("Joint velocities:", sim_data.qvel[:5])
    print("Joint forces:", sim_data.qfrc_bias[:5])
    print("Actuator forces:", sim_data.qfrc_actuator[:5])

    return target_pos- sim_data.site("gripper_center").xpos ,   [math.degrees(r) for r in (target_q - sim_data.qpos[0:5])]

def receive_target(target_position, model, ik_data, sim_data):
    #print("Received target:", target_position)
    mujoco.mj_forward(model, ik_data)
    min_range= (math.radians(0), math.radians(-90), math.radians(-90), math.radians(-90), math.radians(-90))
    max_range= (math.radians(180), math.radians(90), math.radians(90), math.radians(90), math.radians(90))
    initial_q = (sim_data.joint("servo1_rotation").qpos[0], sim_data.joint("servo2_rotation").qpos[0], sim_data.joint("servo3_rotation").qpos[0], sim_data.joint("servo4_rotation").qpos[0], sim_data.joint("servo5_rotation").qpos[0])
    result = scipy.optimize.least_squares(residual, initial_q, bounds=(min_range, max_range), args=(model, ik_data, target_position))
    #print("IK position error:", np.linalg.norm(result.fun))
    return result.x , np.linalg.norm(result.fun)

    

if __name__ == "__main__":
    # Load model from an XML file path
    xml_path = "C:/Users/akash/OneDrive/Desktop/projects/ROBOT_ARM/MuJoCo/arm.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))

    #model.opt.gravity[:] = [0, 0, 0] #testing with 0 gravity

    ik_data = mujoco.MjData(model)
    sim_data = mujoco.MjData(model)
    mujoco.mj_forward(model, ik_data)
    mujoco.mj_forward(model, sim_data)


    print(sim_data.qpos[0:5])
    print(sim_data.ctrl[0:5])
    print(sim_data.site("gripper_center").xpos)

    # Set the initial joint angles to the current joint angles
    actuator_id = model.actuator("servo1_command").id
    current_angle = sim_data.joint("servo1_rotation").qpos[0]
    sim_data.ctrl[actuator_id] = current_angle
    actuator_id = model.actuator("servo2_command").id
    current_angle = sim_data.joint("servo2_rotation").qpos[0]
    sim_data.ctrl[actuator_id] = current_angle
    actuator_id = model.actuator("servo3_command").id
    current_angle = sim_data.joint("servo3_rotation").qpos[0]
    sim_data.ctrl[actuator_id] = current_angle
    actuator_id = model.actuator("servo4_command").id
    current_angle = sim_data.joint("servo4_rotation").qpos[0]
    sim_data.ctrl[actuator_id] = current_angle
    actuator_id = model.actuator("servo5_command").id
    current_angle = sim_data.joint("servo5_rotation").qpos[0]
    sim_data.ctrl[actuator_id] = current_angle
    actuator_id = model.actuator("servo6_command").id
    current_angle = sim_data.joint("servo6_rotation").qpos[0]
    sim_data.ctrl[actuator_id] = current_angle
    print(sim_data.ctrl[0:5])
    """
    while sim_data.time < 1.0:
        mujoco.mj_step(model, sim_data)

    print(sim_data.qpos[0:5])
    print(sim_data.qvel[0:5])
    print(sim_data.site("gripper_center").xpos)

    actuator_id = model.actuator("servo2_command").id

    sim_data.ctrl[actuator_id]= math.radians(5)
    while sim_data.time < 2.0:
        mujoco.mj_step(model, sim_data)
    print(sim_data.qpos[actuator_id])
    print(sim_data.qvel[actuator_id])
    while sim_data.time < 3.0:
        mujoco.mj_step(model, sim_data)
    print(sim_data.qpos[actuator_id])
    print(sim_data.qvel[actuator_id])

    while sim_data.time < 4.0:
        mujoco.mj_step(model, sim_data)
    print(sim_data.qpos[actuator_id])
    print(sim_data.qvel[actuator_id])

    while sim_data.time < 5.0:
        mujoco.mj_step(model, sim_data)
    print(sim_data.qpos[actuator_id])
    print(sim_data.qvel[actuator_id])

    while sim_data.time < 6.0:
        mujoco.mj_step(model, sim_data)
    print(sim_data.qpos[actuator_id])
    print(sim_data.qvel[actuator_id])

    """


    min_range= (math.radians(0), math.radians(-90), math.radians(-90), math.radians(-90), math.radians(-90))
    max_range= (math.radians(180), math.radians(90), math.radians(90), math.radians(90), math.radians(90))
    initial_q = (sim_data.joint("servo1_rotation").qpos[0], sim_data.joint("servo2_rotation").qpos[0], sim_data.joint("servo3_rotation").qpos[0], sim_data.joint("servo4_rotation").qpos[0], sim_data.joint("servo5_rotation").qpos[0])
    target_position = [0.1, 0.2, 0.3]

    """
    example= math.radians(90), math.radians(20), math.radians(-30), math.radians(0), math.radians(0)

    print(example)
    print(FK(model, ik_data, example))

    print (residual( ik_data, example, model, target_position))
    """

    result = scipy.optimize.least_squares(residual, initial_q, bounds=(min_range, max_range), args=(model, ik_data, target_position))
    print("Optimized joint angles (in radians):", result.x)
    print("Optimized joint angles (in degrees):", [math.degrees(angle) for angle in result.x])


    """print(result.fun)
    print(result.success)
    print(FK(model, ik_data, result.x), target_position, np.linalg.norm(FK(model, ik_data, result.x) - target_position))
    print(sim_data.qpos[0:5])"""




    with mujoco.viewer.launch_passive(model, sim_data) as viewer:
        print(interpolate_simulation(sim_data, result.x, target_position, seconds=1.0, hold_time=4.0, viewer=viewer))

    # Viewer automatically closes here
    print("Simulation finished!")


