import timeit
import numpy as np

from project_param import param
from FixedWingWorld import FixedWingWorld
from FixedWingNavigation import FixedWingNavigation

# Reset random seed for repeatability (mirrors rng(seed) in projectSim.m)
# seed = 3
# np.random.seed(seed)

file_name = "Test Mission"
LOAD_WORLD = False   # set False to generate a new world

# Instantiate world and navigator
if LOAD_WORLD:
    world = FixedWingWorld.load("Test Mission World", param)
else:
    world = FixedWingWorld(param)
nav   = FixedWingNavigation(param)

# Export obstacle files (POI, poly files, and world .mat)
world.generate_obstacle_files(param["home"], file_name)

# Time the planning (mirrors timeit in projectSim.m)
def evaluation_function():
    nav.reset()
    waypoints, _ = nav.update(0, None, world)
    return waypoints

average_time = timeit.timeit(evaluation_function, number=1)

# Run once more to get waypoints for file export and stats
nav.reset()
waypoints, _ = nav.update(0, None, world)

# Export waypoints mission plan file
nav.generate_mission_plan_file(waypoints, param["home"], file_name,
                               save_files=param["navigation"]["save_files"])

# Calculate performance metrics
path_length    = float(np.sum(np.linalg.norm(np.diff(waypoints, axis=1), axis=0)))
num_waypoints  = waypoints.shape[1]
path_valid     = all(
    world.exist_feasible_path(waypoints[:, [i]], waypoints[:, [i + 1]])
    for i in range(num_waypoints - 1)
)

# Display results (mirrors projectSim.m output)
print(f"Your planner took {average_time * 1000:.5f} ms to run.")
print(f"Your path is {path_length:.6f} m long.")
print(f"Your path has {num_waypoints:3d} waypoints.")
if path_valid:
    print("Your path is valid.")
else:
    print("Your path is NOT valid.")
