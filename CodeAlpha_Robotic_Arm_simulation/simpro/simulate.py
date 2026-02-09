"""
simulate_final.py
- Loads human arm URDF (urdf/human.urdf or human_arm.urdf) and the primitive robot urdf/ my_robot_primitive.urdf
- Reads upper-arm orientation, elbow, wrist; computes hand pose
- Runs PyBullet 6D IK to match hand pos+ori; prints EE error
"""

import os
import time
import math
import numpy as np
import pybullet as p
import pybullet_data

# CONFIG
URDF_DIR = "urdf"
HUMAN_NAMES = ["human.urdf", "human_arm.urdf", "simple_human_arm.urdf"]
HUMAN_BASE_POS = [0, 0, 0.6]
ROBOT_URDF = os.path.join(URDF_DIR, "my_robot_primitive.urdf")
ROBOT_BASE_POS = [0.7, 0, 0]
HUMAN_HAND_INDEX = 5   # from your URDF earlier
SMOOTH_ALPHA = 0.28
STEP_DELAY = 1.0 / 240.0

def find_human_urdf():
    for n in HUMAN_NAMES:
        pth = os.path.join(URDF_DIR, n)
        if os.path.isfile(pth):
            return pth
    # fallback: pick first urdf that contains 'human' in name
    for f in os.listdir(URDF_DIR):
        if f.lower().endswith(".urdf") and "human" in f.lower():
            return os.path.join(URDF_DIR, f)
    # pick any urdf
    for f in os.listdir(URDF_DIR):
        if f.lower().endswith(".urdf"):
            return os.path.join(URDF_DIR, f)
    return None

human_urdf = find_human_urdf()
if human_urdf is None:
    raise FileNotFoundError("No human URDF found in 'urdf/' folder. Place your human urdf there.")

print("Human URDF:", human_urdf)
print("Robot URDF :", ROBOT_URDF)

# start pybullet
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
p.loadURDF("plane.urdf")

# load models
human = p.loadURDF(human_urdf, basePosition=HUMAN_BASE_POS, useFixedBase=True)
robot = p.loadURDF(ROBOT_URDF, basePosition=ROBOT_BASE_POS, useFixedBase=True)

# print human links
num_h = p.getNumJoints(human)
print("Human joint count:", num_h)
for i in range(num_h):
    info = p.getJointInfo(human, i)
    print(i, info[1].decode(), "->", info[12].decode())

# print robot joints
num_r = p.getNumJoints(robot)
print("Robot joint count:", num_r)
for i in range(num_r):
    info = p.getJointInfo(robot, i)
    print(i, info[1].decode(), "->", info[12].decode(), "type", info[2])

# determine robot EE index: last link (magnet)
robot_ee = None
for i in range(num_r):
    name = p.getJointInfo(robot, i)[12].decode().lower()
    if "magnet" in name or "ee" in name or "tool" in name:
        robot_ee = i
        break
if robot_ee is None:
    robot_ee = num_r - 1
print("Chosen robot EE index:", robot_ee)

# find robot movable joints
robot_movable = []
for i in range(num_r):
    jt = p.getJointInfo(robot, i)[2]
    if jt == p.JOINT_REVOLUTE or jt == p.JOINT_PRISMATIC:
        robot_movable.append(i)
print("Robot movable joints:", robot_movable)

# helper
def safe_joint_val(body, j):
    try:
        return p.getJointState(body, j)[0]
    except:
        return 0.0

def quat_to_euler(q):
    return p.getEulerFromQuaternion(q)

step = 0
print("Starting simulation. Press Ctrl+C to stop.")
try:
    while True:
        t = time.time()

        # demo animate human joints
        demo_q = [
            math.sin(t * 0.8) * 0.6,   # joint0
            math.cos(t * 0.8) * 0.4,   # joint1
            0.2,                       # joint2
            1.0 + math.sin(t * 0.6) * 0.3,  # joint3 (elbow)
            math.sin(t * 1.4) * 0.6,   # wrist (if exists)
            math.cos(t * 1.2) * 0.5
        ]
        for i in range(min(len(demo_q), num_h)):
            p.setJointMotorControl2(human, i, p.POSITION_CONTROL, targetPosition=demo_q[i], force=200)

        p.stepSimulation()

        # read upper-arm orientation (index 2 per your mapping)
        upper_idx = 2
        upper_state = p.getLinkState(human, upper_idx, computeForwardKinematics=True)
        upper_pos = upper_state[4]
        upper_ori = upper_state[5]
        upper_euler = quat_to_euler(upper_ori)

        # elbow angle - attempt find joint named 'elbow' else heuristic joint 3
        elbow_val = None
        # try common index
        if num_h > 3:
            elbow_val = safe_joint_val(human, 3)
        # wrist joints (collect if exist)
        wrist_vals = []
        if num_h > 4:
            wrist_vals.append(safe_joint_val(human, 4))
        if num_h > 5:
            wrist_vals.append(safe_joint_val(human, 5))

        # hand pose
        hand_state = p.getLinkState(human, HUMAN_HAND_INDEX, computeForwardKinematics=True)
        hand_pos = hand_state[4]
        hand_ori = hand_state[5]
        hand_euler = quat_to_euler(hand_ori)

        if step % 12 == 0:
            print("\nStep", step)
            print("Upper arm idx", upper_idx, "pos", np.round(upper_pos,3), "euler", np.round(upper_euler,3))
            print("Elbow angle (joint 3):", round(elbow_val,4) if elbow_val is not None else None)
            print("Wrist vals:", [round(v,4) for v in wrist_vals])
            print("Hand pos:", np.round(hand_pos,4), "hand euler:", np.round(hand_euler,4))

        # run full 6D IK (pos + ori). If it fails, fallback to position-only
        try:
            ik_sol = p.calculateInverseKinematics(robot, robot_ee, hand_pos, hand_ori, maxNumIterations=200, residualThreshold=1e-5)
        except Exception:
            ik_sol = p.calculateInverseKinematics(robot, robot_ee, hand_pos)

        # apply to robot joints with smoothing
        for k, jidx in enumerate(robot_movable):
            if k < len(ik_sol):
                tgt = float(ik_sol[k])
                cur = safe_joint_val(robot, jidx)
                newq = (1 - SMOOTH_ALPHA) * cur + SMOOTH_ALPHA * tgt
                p.setJointMotorControl2(robot, jidx, p.POSITION_CONTROL, targetPosition=newq, force=200)

        # compute and print EE error occasionally
        if step % 24 == 0:
            ee_state = p.getLinkState(robot, robot_ee, computeForwardKinematics=True)
            ee_pos = np.array(ee_state[4])
            pos_err = np.linalg.norm(np.array(hand_pos) - ee_pos)
            print("EE pos error:", round(pos_err,5))

        step += 1
        time.sleep(STEP_DELAY)

except KeyboardInterrupt:
    print("Stopped by user.")
finally:
    p.disconnect()
