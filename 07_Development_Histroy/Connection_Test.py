from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

print("CoppeliaSim Connected!")
print(sim.getSimulationTime())
