import numpy as np
import scipy.io
from auto_grader_safe_functions.random import Random
from common_utilities.collisions import line_crosses_plane, point_in_face


class FixedWingWorld:

    calibration_mode = False

    def __init__(self, param, autograder=False):

        # Initialize random number generator for reproducibility
        self.random = Random()

        # Unpack parameters
        self.world_limits             = param["world"]["world_limits"]
        self.max_box_count            = param["world"]["max_box_count"]
        self.obstacle_width           = param["world"]["obstacle_width"]
        self.obstacle_depth           = param["world"]["obstacle_depth"]
        self.obstacle_height_increment = param["world"]["obstacle_height_increment"]
        self.obstacle_max_height      = param["world"]["obstacle_max_height"]
        self.obstacle_min_height      = param["world"]["obstacle_min_height"]
        self.obstacle_minimum_spacing = param["world"]["obstacle_minimum_spacing"]
        self.obstacle_buffer          = param["world"]["obstacle_buffer"]
        self.start_and_end_points     = param["world"]["start_and_end_points"]

        # Generate the obstacles
        self.generate_buildings(autograder=autograder)

    def generate_buildings(self, autograder=False):

        # Convention: NED (North-East-Down). Ground is at down=0.
        # Building tops are at negative down (i.e. up in NED).
        # Each building has 5 walls (N, E, S, W, top), each defined by 4 vertices.
        # self.buildings shape: (obstacle_count, 5 walls, 4 vertices, 3 coords)

        buf  = self.obstacle_buffer
        w    = self.obstacle_width
        d    = self.obstacle_depth
        hinc = self.obstacle_height_increment

        # Pre-allocate storage (oversize; trimmed after placement loop)
        max_obstacles = self.max_box_count  # upper bound
        buildings_buf      = np.zeros((max_obstacles, 5, 4, 3))
        centers_buf        = np.zeros((3, max_obstacles))
        edges_buf          = np.zeros((3, 4, max_obstacles))
        heights_buf        = np.zeros(max_obstacles)

        # Seed the spacing-check list with start and end points so obstacles
        # are not placed on top of them (matches MATLAB projectWorld behavior).
        spacing_centers = self.start_and_end_points[0:2, :]  # 2 x 2

        obstacle_index = 0
        box_count = 0

        while box_count < (self.max_box_count - self.obstacle_min_height):

            # Random center within world limits
            cn = self.random.rand(autograder=autograder) * (self.world_limits[0, 0] - self.obstacle_minimum_spacing / 2) + self.obstacle_minimum_spacing / 2
            ce = self.random.rand(autograder=autograder) * (self.world_limits[1, 0] - self.obstacle_minimum_spacing / 2) + self.obstacle_minimum_spacing / 2
            center_2d = np.array([[cn], [ce]])  # 2x1

            # Check minimum spacing against all previously placed centers
            # (and start/end points)
            dists = np.linalg.norm(center_2d - spacing_centers, axis=0)
            min_required = self.obstacle_minimum_spacing + 2 * np.sqrt(2) * self.obstacle_buffer
            if np.all(dists > min_required):

                # Random quantized height, clamped to remaining box budget
                num_boxes = int(self.random.rand(autograder=autograder) * (self.obstacle_max_height - self.obstacle_min_height + 1)) + self.obstacle_min_height
                num_boxes = min(num_boxes, self.max_box_count - box_count)
                box_count += num_boxes
                height = num_boxes * hinc

                center = np.array([cn, ce, 0.0])

                # 8 corner offsets from center (with buffer), ground level (d=0)
                ned = np.array([ d/2 + buf,  w/2 + buf, 0.0])
                nwd = np.array([ d/2 + buf, -w/2 - buf, 0.0])
                swd = np.array([-d/2 - buf, -w/2 - buf, 0.0])
                sed = np.array([-d/2 - buf,  w/2 + buf, 0.0])
                # Top corners (up = negative down in NED)
                neu = ned - np.array([0, 0,  height + buf])
                nwu = nwd - np.array([0, 0,  height + buf])
                swu = swd - np.array([0, 0,  height + buf])
                seu = sed - np.array([0, 0,  height + buf])

                # Yaw-only rotation matrix (passive 3-2-1 with phi=theta=0)
                psi = self.random.rand(autograder=autograder) * 2 * np.pi
                R = np.array([[np.cos(psi),  np.sin(psi), 0],
                              [-np.sin(psi), np.cos(psi), 0],
                              [0,            0,           1]])

                # Rotate corners and translate to center
                def place(corner):
                    return R @ corner + center

                # 5 walls: N, E, S, W, top (each row = one wall, 4 vertices, 3 coords)
                walls = np.array([
                    [place(ned), place(nwd), place(nwu), place(neu)],  # N wall
                    [place(ned), place(sed), place(seu), place(neu)],  # E wall
                    [place(sed), place(swd), place(swu), place(seu)],  # S wall
                    [place(nwd), place(swd), place(swu), place(nwu)],  # W wall
                    [place(neu), place(nwu), place(swu), place(seu)],  # top
                ])  # shape (5, 4, 3)

                buildings_buf[obstacle_index] = walls

                # Store center and base edges for file export
                centers_buf[:, obstacle_index] = center
                edges_buf[:, 0, obstacle_index] = place(ned)
                edges_buf[:, 1, obstacle_index] = place(nwd)
                edges_buf[:, 2, obstacle_index] = place(swd)
                edges_buf[:, 3, obstacle_index] = place(sed)
                heights_buf[obstacle_index] = height

                # Add center to spacing list
                spacing_centers = np.hstack((spacing_centers, center_2d))

                obstacle_index += 1

        self.obstacle_count    = obstacle_index
        self.buildings         = buildings_buf[:obstacle_index]       # (N, 5, 4, 3)
        self.obstacle_centers  = centers_buf[:, :obstacle_index]      # (3, N)
        self.obstacle_edges    = edges_buf[:, :, :obstacle_index]     # (3, 4, N)
        self.obstacle_heights  = heights_buf[:obstacle_index]         # (N,)

    def exist_feasible_path(self, v_star, v_plus):

        # For each building
        for b in range(self.buildings.shape[0]):

            # For each wall and roof of this building
            for w in range(5):

                # ABCD: 4 corner vertices of this wall, each as a 3x1 column
                # The collision functions expect ABCD as a 3x4 array
                ABCD = self.buildings[b, w].T  # shape (3, 4)

                intersection, between_lines = line_crosses_plane(v_star, v_plus, ABCD)

                if between_lines:

                    if point_in_face(intersection, ABCD):
                        return False

        return True

    # ------------------------------------------------------------------
    #  File Export
    # ------------------------------------------------------------------

    def generate_obstacle_files(self, home, file_name):

        hinc = self.obstacle_height_increment

        # POI file
        with open(file_name + " POI.txt", 'w') as f:
            for o in range(self.obstacle_count):
                lat, lon, _ = FixedWingWorld.local2latlon(
                    self.obstacle_centers[0, o],
                    self.obstacle_centers[1, o],
                    self.obstacle_centers[2, o],
                    home
                )
                num_boxes = round(self.obstacle_heights[o] / hinc)
                f.write(f"{lat:.13f}\t{lon:.12f}\tObstacle {o+1} - {num_boxes} boxes\n")

        # One poly file per obstacle
        for o in range(self.obstacle_count):
            with open(f"{file_name} Obstacle {o+1} Poly.poly", 'w') as f:
                for i in range(4):
                    lat, lon, _ = FixedWingWorld.local2latlon(
                        self.obstacle_edges[0, i, o],
                        self.obstacle_edges[1, i, o],
                        self.obstacle_edges[2, i, o],
                        home
                    )
                    f.write(f"{lat:.13f} {lon:.12f}\n")

        # World data file
        self.save(file_name + " World")

    # ------------------------------------------------------------------
    #  MATLAB Interoperability
    # ------------------------------------------------------------------

    def save(self, filename):
        # Save world as .mat file (MATLAB-compatible).
        # MATLAB convention: obstacles array is (3, 4, 5, N).
        # Python convention: self.buildings is (N, 5, 4, 3).
        obstacles_matlab = self.buildings.transpose(3, 2, 1, 0)  # (3, 4, 5, N)
        scipy.io.savemat(filename + ".mat", {
            "obstacles":       obstacles_matlab,
            "obstacle_centers": self.obstacle_centers,
            "obstacle_edges":   self.obstacle_edges,
            "obstacle_heights": self.obstacle_heights,
            "obstacle_count":   self.obstacle_count,
        })

    @classmethod
    def load(cls, filename, param):
        # Load a world from a .mat file and populate a FixedWingWorld instance.
        # Works with files saved by this class OR by MATLAB's projectWorld.
        data = scipy.io.loadmat(filename if filename.endswith(".mat") else filename + ".mat")

        # Create instance without running generate_buildings
        instance = cls.__new__(cls)
        instance.random = Random()

        # Copy scalar params from param dict so the instance is usable
        instance.world_limits             = param["world"]["world_limits"]
        instance.max_box_count            = param["world"]["max_box_count"]
        instance.obstacle_width           = param["world"]["obstacle_width"]
        instance.obstacle_depth           = param["world"]["obstacle_depth"]
        instance.obstacle_height_increment = param["world"]["obstacle_height_increment"]
        instance.obstacle_max_height      = param["world"]["obstacle_max_height"]
        instance.obstacle_min_height      = param["world"]["obstacle_min_height"]
        instance.obstacle_minimum_spacing = param["world"]["obstacle_minimum_spacing"]
        instance.obstacle_buffer          = param["world"]["obstacle_buffer"]
        instance.start_and_end_points     = param["world"]["start_and_end_points"]

        # Restore obstacle data
        obstacles_matlab = data["obstacles"]             # (3, 4, 5, N)
        instance.buildings = obstacles_matlab.transpose(3, 2, 1, 0)  # (N, 5, 4, 3)
        instance.obstacle_centers = data["obstacle_centers"]
        instance.obstacle_edges   = data["obstacle_edges"]
        instance.obstacle_heights = data["obstacle_heights"].ravel()
        instance.obstacle_count   = int(np.squeeze(data["obstacle_count"]))

        return instance

    # ------------------------------------------------------------------
    #  Coordinate Conversion
    # ------------------------------------------------------------------

    @staticmethod
    def local2latlon(x_north, y_east, z_down, origin):
        # Convert NED local coordinates to geodetic lat/lon/alt.
        # Uses the same polynomial approximation as projectWorld.m.
        lat_origin = origin[0]
        lon_origin = origin[1]

        m1, m2, m3, m4 = 111132.92, -559.82, 1.175, -0.0023
        p1, p2, p3     = 111412.84, -93.5, 0.118

        lat_len = (m1
                   + m2 * np.cos(2 * lat_origin)
                   + m3 * np.cos(4 * lat_origin)
                   + m4 * np.cos(6 * lat_origin))
        lon_len = (p1 * np.cos(lat_origin)
                   + p2 * np.cos(3 * lat_origin)
                   + p3 * np.cos(5 * lat_origin))

        lat = x_north / lat_len + lat_origin
        lon = y_east  / lon_len + lon_origin
        alt = -z_down  # AGL

        return lat, lon, alt

    # ------------------------------------------------------------------

    def update(self, t, states, outputs, inputs, disturbances, parameters):
        other_world_dict = {
            "buildings": self.buildings
        }
        return other_world_dict

    def reset(self):
        pass
