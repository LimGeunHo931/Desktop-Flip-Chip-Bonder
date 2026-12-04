from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

joints = sim.getObjectsInTree(
    sim.handle_scene,
    sim.object_joint_type,
    0
)

for joint in joints:
    print(sim.getObjectAlias(joint, 1))
