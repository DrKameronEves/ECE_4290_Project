import numpy as np

# Home reference point: lat (deg), lon (deg), alt MSL (m)
home = np.array([37.098369495392056, -113.56788697293449, 806.3])

# World limits
world_size = 20.0  # meters

# Start and end points in NED
pn0 = 0.0
pe0 = 0.0
pd0 = -1.0   # AGL

pnf = world_size
pef = world_size
pdf = pd0

param = {
    "home": home,
    "world": {
        # Nav-file compatibility: world_limits = city_grid[i] * (building_size + street_size)
        # Setting city_grid=[1,1], building_size=world_size, street_size=0 gives [world_size, world_size].
        "city_grid":     [1, 1],
        "building_size": world_size,
        "street_size":   0,

        # MATLAB-style random obstacle parameters
        "world_limits":              np.array([[world_size], [world_size]]),
        "max_box_count":             18,
        "obstacle_width":            0.41,
        "obstacle_depth":            0.38,
        "obstacle_height_increment": 0.53,
        "obstacle_max_height":       2,
        "obstacle_min_height":       2,
        "obstacle_minimum_spacing":  0.80,
        "obstacle_buffer":           1.0,
        "building_max_height":       2 * 0.53,
        "building_min_height":       2 * 0.53,

        "start_and_end_points": np.array([[pn0, pnf],
                                          [pe0, pef],
                                          [pd0, pdf]]),
    },
    "initial_conditions": {
        # Full state vector; navigation only reads rows 0-2 (pn, pe, pd)
        "states": np.array([[pn0],
                            [pe0],
                            [pd0]]),
    },
    "navigation": {
        "goal_position":      np.array([[pnf], [pef], [pdf]]),
        "distance_to_step":   1.0,
        "visualize":          True,
        "visualization_speed": 1.0,
        "save_files":         True,
    },
}
