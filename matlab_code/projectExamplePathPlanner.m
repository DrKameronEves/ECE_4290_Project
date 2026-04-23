classdef projectExamplePathPlanner < handle
    properties
        world_limits    % Maximum size of the course assuming one limit is 0. 
                        % This is used to ensure random points are within the boarders of the course.
        pd              % Maintine the initial altitude throughout the flight.
        G               % Graph object describing paths connecting each vertex (see Matlab Graph)
        V               % List of each vertex location
        D               % Distance to step if a given path is valid.
        save_files      % Flag to determine if mission planner files ar generated.
        animation % +
        pause_time
    end
    methods
        function self = projectExamplePathPlanner(Param, animation) % +
            % Unpack Parameters
            self.D            = Param.distance_to_step;
            self.world_limits = Param.world_limits;
            self.pd           = Param.start_and_end_points(end,1);
            self.save_files   = Param.save_files;
            self.pause_time   = Param.pause_time;
            self.animation    = animation; % +
        end
        function waypoints = planRRT(self, world, ps, pe)

            % Initilize
            self.G = graph;
            self.V = ps;
            % We can't pre-alocate here because we don't know how many 
            % points the final path (or graph) will have.

            % While the path has not yet reached its conclusion
            end_node_connected = false;
            while ~end_node_connected
                % Generate a randome point in the course.
                p = self.generateRandomConfiguration();
                
                % Find the closest vertex to that random point
                v_star_index = self.findClosestConfiguration(p);

                % Plan a path between those two points with a step size of
                % self.D. v_plus is the end of the path (towards p, but not
                % completely because we can only move distance self.D).
                v_plus = self.planPath(v_star_index, p);

                % Check to see if that path intersects a wall.
                if world.existFeasiblePath(self.V(:,v_star_index), v_plus)
                    % Update the graph by adding v_plus to the vertex list
                    % and adding an edge to the graph connecting that new
                    % point to v_star_index. The weight is self.D for
                    % distance checking at the end.
                    self.updateGraph(v_plus, v_star_index, self.D);

                    % Check to see if we can reach the end yet
                    if world.existFeasiblePath(v_plus, pe)
                        
                        % Calculate how far it is to the end.
                        end_distance = norm(pe - v_plus);

                        % Add the end to the graph.
                        self.updateGraph(pe, size(self.V,2), end_distance);

                        % Indicate that a path to the end has been found.
                        end_node_connected = true;
                    end
                end
            end
            % Return the shortest path to the end
            waypoints = self.V(:,shortestpath(self.G,1,size(self.V,2)));
        end
        function p = generateRandomConfiguration(self)
            % Random point at the given height within the world.
            p = [rand(2,1).*self.world_limits; self.pd];
        end
        function v_star_index = findClosestConfiguration(self, p)
            % Calcuate the distance between the point and all other points.
            distances = vecnorm(p - self.V);

            % Find the minimimum distance. Note that we only want the index
            % of that point. Not the actual coordinates or distance.
            [~, v_star_index] = min(distances);
        end
        function updateGraph(self, v_plus, v_star_index, v_star_distance)
            % The index of the new point
            vertex_index = size(self.V,2)+1;

            % add the point to the list of vertexes
            self.V(:,vertex_index) = v_plus;

            % add the point to the graph
            self.G = addedge(self.G, v_star_index, vertex_index, v_star_distance);

            % self.animation.draw_path([self.V(:,v_star_index),v_plus],'k');
            % 
            % drawnow;

            % pause(self.pause_time);

        end
        function v_plus = planPath(self,v_star_index,p)
            % Get the coordinates of the closest point v_star
            v_star = self.V(:,v_star_index);

            % Calculate a normal vector between the closest point and the
            % new point
            normal_vector = (p-v_star)/norm(p-v_star);

            % The new point is distance self.D along the normal vector from
            % the closest point v_star
            v_plus = normal_vector*self.D + v_star;
        end
        function smoothed_waypoints = smoothRRT(~, world, waypoints)

            % Initialize the list with the intial point
            smoothed_waypoints = waypoints(:,1);
            % We can't pre-alocate here because we don't know how many 
            % points the final path will have.

            % For each waypoint
            j = 2;
            while j < size(waypoints,2)
                % Get the last waypoint on the smoothed path
                ws = smoothed_waypoints(:,end);

                % This is the waypoing we're going to check
                w_plus = waypoints(:,j+1);

                % If a path exists then add the waypoint to the path.
                if ~world.existFeasiblePath(ws, w_plus)
                    smoothed_waypoints(:,end+1) = waypoints(:,j); %#ok<AGROW>
                end

                % Increment to the next point
                j = j+1;
            end

            % Add the end point
            smoothed_waypoints(:,end+1) = waypoints(:,end);
        end
        function generate_mission_plan_file(self, waypoints, home, file_name)
            % If the flag is set to save files.
            if self.save_files

                % Unpack
                xNorth = waypoints(1,:);
                yEast  = waypoints(2,:);
                zDown  = waypoints(3,:);
    
                % Convert to geodesic lattitude and longitude
                % Note altittude is still referenced from home.
                [lat,lon,alt_AGL] = projectWorld.local2latlon(xNorth,yEast,zDown,home);
                
                % Open mission plan file
                fileID = fopen(file_name+" Waypoints.waypoints",'w');
    
                % Print mission plan information
                fprintf(fileID, "QGC WPL 110\n"); % Print version number
                fprintf(fileID, "0\t1\t0\t0\t0\t0\t0\t0\t0\t0\t0\t1\n"); % Print Home Point
                fprintf(fileID, "1\t0\t10\t22\t0.00000000\t0.00000000\t0.00000000\t0.00000000" + ...
                    "\t%.8f\t%.8f\t%.6f\t1\n",home(1), home(2), alt_AGL(1)); % Print takeoff
                for i = 1:size(waypoints,2)
                    fprintf(fileID, "1\t0\t10\t16\t0.00000000\t0.00000000\t0.00000000\t0.00000000" + ...
                    "\t%.8f\t%.8f\t%.6f\t1\n",lat(i), lon(i), alt_AGL(i)); % Print waypoint
                end
                fprintf(fileID, "1\t0\t10\t20\t0.00000000\t0.00000000\t0.00000000\t0.00000000" + ...
                    "\t%.8f\t%.8f\t%.6f\t1\n",home(1), home(2), 3); % Print RTL
    
                % Close file
                fclose(fileID);
            end
        end
    end
end