import tkinter as tk
from fk_test import receive_target
import mujoco.viewer
import mujoco
import math
import time
import numpy as np

def read_values(input_entry, model, ik_data, sim_data):
    global result
    global target_position
    global motion_viable
    target_position = [float(i.get()) for i in input_entry]
    result, error= receive_target([float(i.get()) for i in input_entry], model, ik_data, sim_data)
    print("Calculated joint angles:", [math.degrees(r) for r in result])
    message = "IK calculation complete\n"
    for i, angle in enumerate(result, start=1):
        message+= f"Servo {i}: {math.degrees(angle):.2f}\n"
    if error > 0.001:
        message+= f"Warning: IK position error is {error:.4f}, which may indicate that the target position is unreachable.\n"
        motion_viable = False
    else:
        motion_viable = True
    result_label.config(text=message)




def update_sim():
    global result
    global motion
    global target_position
    wall_elapsed = time.perf_counter() - wall_start
    target_sim_time = wall_elapsed + sim_start
    i=0
    while i <20 and sim_data.time < target_sim_time:
        if motion is not None:
            elapsed_time = sim_data.time - motion["start_time"]
            if elapsed_time < motion["duration"]:
                alpha = np.clip(elapsed_time / motion["duration"], 0, 1)
                interpolated_q = ((1 - alpha) * motion["start_q"]) + (alpha * motion["target_q"])
                sim_data.ctrl[0:5] = interpolated_q
                motion_label.config(text="moving to target")
            elif elapsed_time < (motion["duration"] + motion["hold_time"]):
                sim_data.ctrl[0:5] = motion["target_q"]
                motion_label.config(text="holding at target")
            elif motion["completed"] == False:
                motion["completed"] = True
                motion_label.config(text="motion complete")
            if motion["completed"] == False:
                message= "IK calculation complete, movement initiated\n"
                for i, angle in enumerate(result, start=1):
                    message+= f"Target {i}: {math.degrees(angle):.2f}, Actual: {math.degrees(sim_data.ctrl[i-1]):.2f}, Error: {math.degrees(angle) - math.degrees(sim_data.ctrl[i-1]):.2f}\n"
                result_label.config(text=message)
        mujoco.mj_forward(model, sim_data)
        sim_data.qfrc_applied[:5] = sim_data.qfrc_bias[:5]
        mujoco.mj_step(model, sim_data)
        i+=1

    if viewer.is_running():
        viewer.sync()
    sim_elapsed = sim_data.time - sim_start
    time_label.config(
    text=f"Real: {wall_elapsed:.2f}s | Simulation: {sim_elapsed:.2f}s"
    )
    if motion is not None:
        error = 1000 * np.linalg.norm(sim_data.site("gripper_center").xpos - motion["target_pos"])
        error_label.config(
            text=f"Error: {error:.4f} mm"
        )
    root.after(10, update_sim)

def setmove(result):
    global motion
    global target_position
    if result is not None and motion_viable == True:
        motion = {"start_q": sim_data.ctrl[0:5].copy(), "target_q": result, "start_time": sim_data.time, "duration": 2.0, "hold_time": 2.0, "target_pos": target_position, "completed": False}
    elif motion_viable == False:
        motion_label.config(text="Motion not viable due to IK error")
    print (motion)
    

   

    
root = tk.Tk()
root.title("Robot Arm Control")
root.geometry("600x450")
heading = tk.Label(root, text="MuJoCo Robot Arm")
heading.pack()

x_pos = tk.Label(root, text="X Position")
x_pos.pack()
x_entry = tk.Entry(root)
x_entry.pack()
x_entry.insert(0, "0.1")

y_pos = tk.Label(root, text="Y Position")
y_pos.pack()
y_entry = tk.Entry(root)
y_entry.pack()
y_entry.insert(0, "0.2")

z_pos = tk.Label(root, text="Z Position")
z_pos.pack()
z_entry = tk.Entry(root)
z_entry.pack()
z_entry.insert(0, "0.3")

time_label = tk.Label(root, text="Elapsed: 0 seconds")
time_label.pack()

button = tk.Button(root, text="Read Values", command= lambda: read_values([x_entry, y_entry, z_entry], model, ik_data, sim_data))
button.pack()

model = mujoco.MjModel.from_xml_path(str("C:/Users/akash/OneDrive/Desktop/projects/ROBOT_ARM/MuJoCo/arm.xml"))
ik_data = mujoco.MjData(model)
sim_data = mujoco.MjData(model)
mujoco.mj_forward(model, ik_data)
mujoco.mj_forward(model, sim_data)
sim_data.ctrl[0:6] = sim_data.qpos[0:6]

result_label = tk.Label(root, text="No IK result yet")
result_label.pack()


error_label = tk.Label(root, text="No IK error yet")
error_label.pack()

motion_label = tk.Label(root, text="No motion yet")
motion_label.pack()

viewer = mujoco.viewer.launch_passive(model, sim_data)

wall_start = time.perf_counter()
sim_start = sim_data.time

motion=None
motion_viable=None

move_button = tk.Button(root, text="Move to Target", command= lambda: setmove(result))
move_button.pack()
result=None

update_sim()
root.mainloop()
viewer.close()
