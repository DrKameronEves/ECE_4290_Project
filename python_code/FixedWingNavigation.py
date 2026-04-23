import numpy as np
import heapq
import matplotlib.pyplot as plt
from auto_grader_safe_functions.random import Random
from common_utilities.rotation_matrices import i2m_rotation_matrix



class FixedWingNavigation:

    def __init__(self, param, autograder=False):

        # Save parameters
        self.param = param
        self.autograder = autograder

        # Random number generator
        self.random = Random()

        # World limits for random configuration generation
        city_grid     = param["world"]["city_grid"]
        building_size = param["world"]["building_size"]
        street_size   = param["world"]["street_size"]
        self.world_limits = np.array([
            [city_grid[0] * (building_size + street_size)],
            [city_grid[1] * (building_size + street_size)]
        ])

        # Visualization settings
        self.visualize           = param["navigation"].get("visualize", False)
        self.visualization_speed = param["navigation"].get("visualization_speed", 0.0)

        # Altitude (maintained constant for path planning)
        self.p_d = param["initial_conditions"]["states"][2,0]  # Down coordinate (negative = up in NED)

        # Initialize RRT states
        self.reset()

    def update(self, t, estimates, world):
        # If we have not yet planned a path, do so now
        if self.waypoints is None:
            # Find a viable path using RRT
            raw_path = self.plan_rrt(world, 
                                     self.param["initial_conditions"]["states"][0:3, [0]], 
                                     self.param["navigation"]["goal_position"])
            
            # Smooth the path by removing unnecessary waypoints
            self.waypoints = self.smooth_rrt(world, raw_path)

        # Setup function outputs
        waypoints = self.waypoints.copy()
        other_navigation_dict = {}

        return waypoints, other_navigation_dict

    # ------------------------------------------------------------------
    #  RRT Core
    # ------------------------------------------------------------------

    def plan_rrt(self, world, p_s, p_e):

        # Visualization setup
        if self.visualize:
            self._setup_visualization(world, p_s, p_e)

        # HW10 SECTION START ------------------------------------------
        # Implement the Rapidly-exploring Random Tree (RRT) path planner.

        # - GIVEN -

        world  # FixedWingWorld object - Contains buildings and collision detection.
        p_s    # 3 by 1 numpy array   - Start position [p_n, p_e, p_d] in NED coordinates.
        p_e    # 3 by 1 numpy array   - Goal position [p_n, p_e, p_d] in NED coordinates.

        self.V                                           # 3 by N numpy array       - Tree vertices. Initialized to None before first call.
        self.graph                                       # dict {int: {int: float}} - Adjacency dict for the tree. {node_index: {neighbor_index: edge_weight}}.
        D = self.param["navigation"]["distance_to_step"] # float                    - Step distance for new vertices.

        self.generate_random_configuration # callable - Generates a random point in the world. Inputs: none. Outputs: p
                                           # p - 3 by 1 numpy array - Random configuration [p_n, p_e, p_d].
        self.find_closest_configuration    # callable - Finds the index of the closest vertex in self.V to a point. Inputs: p. Outputs: index
                                           # p     - 3 by 1 numpy array - Query point.
                                           # index - int                - Index of the closest vertex in self.V.
        self.plan_path                     # callable - Plans a step from a vertex toward a point. Inputs: v_star_index, p. Outputs: v_plus
                                           # v_star_index - int                - Index of the starting vertex in self.V.
                                           # p            - 3 by 1 numpy array - Target point.
                                           # v_plus       - 3 by 1 numpy array - New vertex position (step of distance D toward p).
        self.update_graph                  # callable - Adds a new vertex and edge to the tree. Inputs: v_plus, v_star_index, distance. Outputs: none
                                           # v_plus       - 3 by 1 numpy array - New vertex to add.
                                           # v_star_index - int                - Index of the parent vertex.
                                           # distance     - float              - Edge weight.
        world.exist_feasible_path          # callable - Checks if a straight-line path is collision-free. Inputs: v_star, v_plus. Outputs: feasible
                                           # v_star   - 3 by 1 numpy array - Start point.
                                           # v_plus   - 3 by 1 numpy array - End point.
                                           # feasible - bool               - True if the path does not intersect any building.
        self.get_shortest_path             # callable - Finds the shortest path through the tree. Inputs: start_index, goal_index. Outputs: path_indices
                                           # start_index - int   - Index of the start vertex in self.V (e.g. 0).
                                           # goal_index  - int   - Index of the goal vertex in self.V (e.g. self.V.shape[1]-1).
                                           # path_indices - list of int - List of vertex indices from start to goal along the shortest path.

        # - WORK -

        # Initialize
        self.V = p_s.copy()
        self.graph = {0: {}}

        # Until the goal is connected to the tree, keep growing the tree
        end_node_connected = False
        while not end_node_connected:

            # Generate a random configuration
            p = self.generate_random_configuration()

            # Find the closest vertex in the tree
            v_star_index = self.find_closest_configuration(p)

            # Plan a path from the closest vertex toward the random point
            v_plus = self.plan_path(v_star_index, p)

            # Check if the path is feasible (collision-free)
            if world.exist_feasible_path(self.V[:, [v_star_index]], v_plus):
                # Add the new vertex and edge to the graph
                self.update_graph(v_plus, v_star_index, D)

                # Check if we can connect directly to the goal
                if world.exist_feasible_path(v_plus, p_e):
                    end_distance = np.linalg.norm(p_e - v_plus)
                    self.update_graph(p_e, self.V.shape[1] - 1, end_distance)
                    end_node_connected = True

        # Find shortest path from start (node 0) to goal (last node)
        path_indices = self.get_shortest_path(0, self.V.shape[1] - 1)
        waypoints = self.V[:, path_indices]

        # - FIND -

        # waypoints # 3 by M numpy array - Waypoints along the shortest path through the RRT tree from p_s to p_e.

        # HW10 SECTION END --------------------------------------------

        # Visualization: draw the raw RRT path
        if self.visualize:
            self._draw_path(waypoints, color='r', linewidth=1.5, label='RRT path')

        return waypoints

    def smooth_rrt(self, world, waypoints):
        # HW10 SECTION START ------------------------------------------
        # Smooth the RRT path by removing unnecessary intermediate waypoints.

        # - GIVEN -

        world     # FixedWingWorld object - Contains buildings and collision detection.
        waypoints # 3 by N numpy array   - Waypoints from the RRT planner.

        world.exist_feasible_path # callable - Checks if a straight-line path is collision-free. Inputs: v_star, v_plus. Outputs: feasible
                                  # v_star   - 3 by 1 numpy array - Start point.
                                  # v_plus   - 3 by 1 numpy array - End point.
                                  # feasible - bool               - True if the path does not intersect any building.

        # - WORK -

        N = waypoints.shape[1]
        smoothed = [waypoints[:, [0]]]

        for j in range(1, N - 1):
            # If we can't go directly from the last smoothed point to the NEXT waypoint,
            # we need to keep waypoint j
            if not world.exist_feasible_path(smoothed[-1], waypoints[:, [j + 1]]):
                smoothed.append(waypoints[:, [j]])

        # Always add the final waypoint
        smoothed.append(waypoints[:, [-1]])
        smoothed_path = np.hstack(smoothed)

        # - FIND -

        # smoothed_path # 3 by M numpy array - Smoothed waypoints with unnecessary intermediate points removed (M <= N).

        # HW10 SECTION END --------------------------------------------

        # Visualization: draw the smoothed path
        if self.visualize:
            self._draw_path(smoothed_path, color='k', linewidth=2.0, label='Smoothed path', marker='o')
            plt.legend()
            plt.pause(0.01)

        return smoothed_path

    # ------------------------------------------------------------------
    #  Helper Methods
    # ------------------------------------------------------------------

    def generate_random_configuration(self):
        # HW10 SECTION START ------------------------------------------
        # Generate a random point within the world limits at the planning altitude.

        # - GIVEN -

        self.autograder   # bool               - Flag indicating whether to use deterministic random numbers.
        self.world_limits # 2 by 1 numpy array - [north_limit, east_limit] in meters. The south and west limits are assumed to be 0.
        self.p_d          # float              - Down coordinate for the planning altitude (negative = up in NED).

        # self.random.rand(autograder=autograder) # Generates a single sample from a standard uniform distribution. 
                                                  # The behavior of this function is the same as np.random.rand() 
                                                  # when autograder=False, but when autograder=True, it returns a 
                                                  # deterministic sequence of values for testing purposes.

        # - WORK -

        # Generate the random location in the horizontal plane
        p_n = self.random.rand(autograder=self.autograder) * self.world_limits[0, 0]
        p_e = self.random.rand(autograder=self.autograder) * self.world_limits[1, 0]

        # Construct the full 3D point at the planning altitude
        p = np.array([[p_n], [p_e], [self.p_d]])

        # - FIND -

        # p # 3 by 1 numpy array - Random configuration [p_n, p_e, p_d] within the world limits.

        # HW10 SECTION END --------------------------------------------

        return p

    def find_closest_configuration(self, p):
        # HW10 SECTION START ------------------------------------------
        # Find the index of the vertex in self.V closest to point p.

        # - GIVEN -

        p      # 3 by 1 numpy array - Query point [p_n, p_e, p_d].
        self.V # 3 by N numpy array - Tree vertices. Each column is a vertex.

        # - WORK -

        # Get the distance to each vertex in the tree
        distances = np.linalg.norm(p - self.V, axis=0)

        # Find the index of the closest vertex
        v_star_index = int(np.argmin(distances))

        # - FIND -

        # v_star_index # int - Index of the closest vertex in self.V to the query point p.

        # HW10 SECTION END --------------------------------------------

        return v_star_index

    def plan_path(self, v_star_index, p):
        # HW10 SECTION START ------------------------------------------
        # Plan a step of distance D from the closest vertex toward the random point.

        # - GIVEN -

        v_star_index # int                - Index of the starting vertex in self.V.
        p            # 3 by 1 numpy array - Target point [p_n, p_e, p_d].
        self.V       # 3 by N numpy array - Tree vertices.

        D = self.param["navigation"]["distance_to_step"]  # float - Step distance for new vertices.

        # - WORK -

        # Get the starting vertex coordinates
        v_star = self.V[:, [v_star_index]]

        # Calculate the direction from v_star to p
        direction = p - v_star

        # Normalize the direction
        direction = direction/np.linalg.norm(direction)

        # Take a step of distance D in that direction
        v_plus = v_star + D * direction

        # - FIND -

        # v_plus # 3 by 1 numpy array - New vertex position, a step of distance D from v_star toward p.

        # HW10 SECTION END --------------------------------------------

        return v_plus

    def update_graph(self, v_plus, v_star_index, distance):
        # HW10 SECTION START ------------------------------------------
        # Add v_plus as a new vertex and create a bidirectional edge to v_star_index.

        # - GIVEN -

        v_plus       # 3 by 1 numpy array                     - New vertex to add to the tree.
        v_star_index # int                                     - Index of the parent vertex in self.V.
        distance     # float                                   - Edge weight (distance between the two vertices).
        self.V       # 3 by N numpy array                      - Tree vertices. Each column is a vertex.
        self.graph   # dict {int: {int: float}}                 - Adjacency dict. {node_index: {neighbor_index: edge_weight}}.

        # - WORK -

        # Get the new vertex index
        new_index = self.V.shape[1]

        # Add the new vertex to the list of vertices
        self.V = np.hstack((self.V, v_plus))

        # Add the new edge to the graph (bidirectional)
        self.graph[new_index] = {}
        self.graph[new_index][v_star_index] = distance
        self.graph[v_star_index][new_index] = distance

        # - FIND -

        self.V       # 3 by (N+1) numpy array - Updated tree vertices with v_plus added as a new column. Each point is [p_n, p_e, p_d].
        self.graph   # dict - Updated adjacency dict with the new vertex and edge added. {node_index: {neighbor_index: edge_weight}}.
                     # Make sure to update this to be bidirectional: add the edge in both directions (from parent to new vertex and from new vertex to parent).

        # HW10 SECTION END --------------------------------------------

        # Visualization: draw new edge
        if self.visualize:
            self._draw_edge(self.V[:, [v_star_index]], v_plus, color='0.8', linewidth=0.5)

    # ------------------------------------------------------------------
    #  Dijkstra Shortest Path
    # ------------------------------------------------------------------

    def get_shortest_path(self, start, goal):
        # Dijkstra's algorithm using heapq on the adjacency dict.
        # Returns list of node indices from start to goal.
        dist = {start: 0.0}
        prev = {}
        heap = [(0.0, start)]

        while heap:
            d, u = heapq.heappop(heap)
            if u == goal:
                break
            if d > dist.get(u, np.inf):
                continue
            for v, w in self.graph.get(u, {}).items():
                alt = d + w
                if alt < dist.get(v, np.inf):
                    dist[v] = alt
                    prev[v] = u
                    heapq.heappush(heap, (alt, v))

        # Reconstruct path
        path = []
        node = goal
        while node != start:
            path.append(node)
            node = prev[node]
        path.append(start)
        path.reverse()
        return path

    # ------------------------------------------------------------------
    #  Visualization
    # ------------------------------------------------------------------

    def _setup_visualization(self, world, p_s, p_e):
        self._vis_fig, self._vis_ax = plt.subplots(1, 1, figsize=(8, 8))
        ax = self._vis_ax
        ax.set_xlabel('East (m)')
        ax.set_ylabel('North (m)')
        ax.set_title('RRT Path Planner')
        ax.set_aspect('equal')
        buffer_x = self.world_limits[1, 0]*0.025
        buffer_y = self.world_limits[0, 0]*0.025
        ax.set_xlim(-buffer_x, self.world_limits[1, 0] + buffer_x)
        ax.set_ylim(-buffer_y, self.world_limits[0, 0] + buffer_y)

        # Planning altitude (down component, negative = above ground)
        flight_altitude = self.p_d  # e.g. -100

        # Draw buildings as filled rectangles (top-down view: East vs North)
        # Only show buildings tall enough to obstruct the flight altitude
        for b in range(world.buildings.shape[0]):
            # Top wall vertices, d component gives the building top in NED
            top_d = world.buildings[b, 4, 0, 2]  # down coordinate of the top (negative value)
            # Building is an obstacle only if its top is above the flight altitude
            # In NED: top_d <= flight_altitude means the building reaches flight level
            if top_d > flight_altitude:
                continue  # Building is shorter than flight altitude, skip it

            top_wall = world.buildings[b, 4]  # shape (4, 3): 4 vertices, (n, e, d)
            corners_e = top_wall[:, 1]
            corners_n = top_wall[:, 0]
            polygon = plt.Polygon(
                np.column_stack([corners_e, corners_n]),
                closed=True, facecolor='0.6', edgecolor='k', linewidth=0.5
            )
            ax.add_patch(polygon)

        # Draw start and goal
        ax.plot(p_s[1, 0], p_s[0, 0], 'go', markersize=10, label='Start')
        ax.plot(p_e[1, 0], p_e[0, 0], 'r*', markersize=15, label='Goal')
        ax.legend()
        plt.ion()
        plt.show()
        plt.pause(0.01)

    def _draw_edge(self, v1, v2, **kwargs):
        self._vis_ax.plot([v1[1, 0], v2[1, 0]], [v1[0, 0], v2[0, 0]], **kwargs)
        if self.visualization_speed > 0:
            plt.pause(self.visualization_speed)

    def _draw_path(self, waypoints, **kwargs):
        marker = kwargs.pop('marker', '')
        self._vis_ax.plot(waypoints[1, :], waypoints[0, :], marker=marker, **kwargs)
        plt.pause(0.01)

    # ------------------------------------------------------------------
    #  Mission Plan File Export
    # ------------------------------------------------------------------

    def generate_mission_plan_file(self, waypoints, home, file_name, save_files=True):
        if not save_files:
            return

        from FixedWingWorld import FixedWingWorld

        x_north = waypoints[0, :]
        y_east  = waypoints[1, :]
        z_down  = waypoints[2, :]

        lats, lons, alts = [], [], []
        for i in range(len(x_north)):
            lat, lon, alt = FixedWingWorld.local2latlon(x_north[i], y_east[i], z_down[i], home)
            lats.append(lat)
            lons.append(lon)
            alts.append(alt)

        with open(file_name + " Waypoints.waypoints", 'w') as f:
            f.write("QGC WPL 110\n")
            f.write("0\t1\t0\t0\t0\t0\t0\t0\t0\t0\t0\t1\n")
            # Takeoff
            f.write(f"1\t0\t10\t22\t0.00000000\t0.00000000\t0.00000000\t0.00000000"
                    f"\t{home[0]:.8f}\t{home[1]:.8f}\t{alts[0]:.6f}\t1\n")
            # Waypoints
            for i in range(len(lats)):
                f.write(f"1\t0\t10\t16\t0.00000000\t0.00000000\t0.00000000\t0.00000000"
                        f"\t{lats[i]:.8f}\t{lons[i]:.8f}\t{alts[i]:.6f}\t1\n")
            # RTL
            f.write(f"1\t0\t10\t20\t0.00000000\t0.00000000\t0.00000000\t0.00000000"
                    f"\t{home[0]:.8f}\t{home[1]:.8f}\t3.000000\t1\n")

    def reset(self):
        self.waypoints = None
        self.V = None
        self.graph = None
