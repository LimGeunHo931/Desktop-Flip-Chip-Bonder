
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import time
import math

client = RemoteAPIClient()
sim = client.require('sim')

# Find joints
x = sim.getObject('/X_joint')
y = sim.getObject('/Y_joint')
z = sim.getObject('/Z_joint')
theta = sim.getObject('/Theta_joint')

print("All joints connected!")

# Return to initial position
for joint in [x, y, z, theta]:
    sim.setJointPosition(joint, 0)

# X axis test
print("X axis moving")
sim.setJointPosition(x, 0.0125)
time.sleep(2)
sim.setJointPosition(x, -0.0125)
time.sleep(2)
sim.setJointPosition(x, 0)

# Y axis test
print("Y axis moving")
sim.setJointPosition(y, 0.0125)
time.sleep(2)
sim.setJointPosition(y, -0.0125)
time.sleep(2)
sim.setJointPosition(y, 0)

# Theta axis test
print("Theta axis rotating")
sim.setJointPosition(theta, math.radians(5))
time.sleep(2)
sim.setJointPosition(theta, math.radians(-5))
time.sleep(2)
sim.setJointPosition(theta, 0)

# Z axis test
print("Z axis moving")
sim.setJointPosition(z, -0.025)
time.sleep(2)
sim.setJointPosition(z, 0)

print("All axis tests completed!")
