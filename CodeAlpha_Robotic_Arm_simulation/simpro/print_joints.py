import pybullet as p
import pybullet_data
import time

# Connect to GUI
p.connect(p.GUI)

# Add standard PyBullet data path
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Load your human arm URDF
robot = p.loadURDF("urdf/my_robot_primitive.urdf", basePosition=[0,0,0], useFixedBase=True)

# Print joint info
num_joints = p.getNumJoints(robot)

print("\n===== JOINT LIST =====")
for j in range(num_joints):
    info = p.getJointInfo(robot, j)
    joint_index = info[0]
    joint_name  = info[1].decode("utf-8")
    link_name   = info[12].decode("utf-8")
    joint_type  = info[2]

    print(f"{joint_index}: joint='{joint_name}'  link='{link_name}'  type={joint_type}")

print("=====================================\n")

# Keep the window open
while True:
    p.stepSimulation()
    time.sleep(1/240)
