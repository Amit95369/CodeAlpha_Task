import pybullet as p
import pybullet_data
import time

# connect normally, NOT example browser
physics_client = p.connect(p.GUI)

p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)

p.setGravity(0, 0, -9.81)

# load plane
plane = p.loadURDF("plane.urdf")

# load your human arm URDF
robot = p.loadURDF("urdf/human_arm.urdf", useFixedBase=True)

num_joints = p.getNumJoints(robot)

print("\n===== HUMAN LINK NAMES =====")
for i in range(num_joints):
    info = p.getJointInfo(robot, i)
    print(i, info[12].decode("utf-8"))

# keep simulation running
while True:
    p.stepSimulation()
    time.sleep(1.0 / 240.0)
