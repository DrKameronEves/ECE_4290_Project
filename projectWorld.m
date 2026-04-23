classdef projectWorld < handle
    properties
        obstacles        % List of the obstacles
        obstacle_count   % Just so I don't have to continually count
        obstacle_centers % Center of obstacles for mission planner files
        obstacle_edges   % Four cornors of obstacles for mission planner files
        obstacle_heights % Height of obstacles for mission planner files
        max_box_count    % Maximum number of boxes I can use
        obstacle_height_increment % How much each box inreases the height of the obstical
        save_files       % Flag to determine if mission planner files should be saved
    end
    methods
        function self = projectWorld(Param)

            % Save settings
            self.save_files = Param.save_files;

            % Count the number of obstacles.
            self.max_box_count = Param.max_box_count;
            self.obstacle_height_increment = Param.obstacle_height_increment;

            % Indexs are (dimensions (3d), vertices per wall, walls per obstacle, and obstacle number)
            self.obstacles        = NaN(3,4,5,[]);
            self.obstacle_centers = [inf(3,[]),[Param.start_and_end_points(1:2,:);[0,0]]];
            self.obstacle_edges   = NaN(3,4,[]);
            self.obstacle_heights = NaN(1,[]);

            obstacle_index = 1;
            box_count = 0;
            % For each obstacle
            while box_count <  (self.max_box_count - Param.obstacle_min_height)
                % Center of obstacle
                center = [(Param.world_limits-Param.obstacle_minimum_spacing/2).*rand(2,1) + Param.obstacle_minimum_spacing/2;0];
                          % (Param.world_limits(2)-Param.obstacle_minimum_spacing/2)*rand + Param.obstacle_minimum_spacing/2;
                          % 0];
                
                if all( vecnorm(center-self.obstacle_centers,2,1) > (Param.obstacle_minimum_spacing+2*sqrt(2)*Param.obstacle_buffer))

                    % Add center to list
                    self.obstacle_centers(:,obstacle_index) = center;

                    % Random height in allowed range
                    number_of_boxes = randi([Param.obstacle_min_height, Param.obstacle_max_height]);
                    number_of_boxes = min(number_of_boxes,self.max_box_count - box_count);
                    box_count = box_count + number_of_boxes;
                    height = number_of_boxes*Param.obstacle_height_increment;
    
                    self.obstacle_heights(obstacle_index) = height;

                    % Points at corners of obstacles
                    ned = [ Param.obstacle_depth/2+Param.obstacle_buffer; Param.obstacle_width/2+Param.obstacle_buffer; 0];
                    nwd = [ Param.obstacle_depth/2+Param.obstacle_buffer;-Param.obstacle_width/2-Param.obstacle_buffer; 0];
                    swd = [-Param.obstacle_depth/2-Param.obstacle_buffer;-Param.obstacle_width/2-Param.obstacle_buffer; 0];
                    sed = [-Param.obstacle_depth/2-Param.obstacle_buffer; Param.obstacle_width/2+Param.obstacle_buffer; 0];
                    neu = ned - [0;0;height+Param.obstacle_buffer];
                    nwu = nwd - [0;0;height+Param.obstacle_buffer];
                    swu = swd - [0;0;height+Param.obstacle_buffer];
                    seu = sed - [0;0;height+Param.obstacle_buffer];

                    % Rotation matrix to rotate the obsticals
                    R = passive_321_rotation_matrix(0, 0, rand*2*pi);

                    % Save obstacle edges for file export
                    self.obstacle_edges(:,1,obstacle_index) = R*ned+center;
                    self.obstacle_edges(:,2,obstacle_index) = R*nwd+center;
                    self.obstacle_edges(:,3,obstacle_index) = R*swd+center;
                    self.obstacle_edges(:,4,obstacle_index) = R*sed+center;
    
                    % Combine points to form walls
                    n_wall = R*[ned,nwd,nwu,neu]+center;
                    e_wall = R*[ned,sed,seu,neu]+center;
                    s_wall = R*[sed,swd,swu,seu]+center;
                    w_wall = R*[nwd,swd,swu,nwu]+center;
                    u_wall = R*[neu,nwu,swu,seu]+center;
    
                    % Add to obstacle list
                    self.obstacles(:,:,1,obstacle_index) = n_wall;
                    self.obstacles(:,:,2,obstacle_index) = e_wall;
                    self.obstacles(:,:,3,obstacle_index) = s_wall;
                    self.obstacles(:,:,4,obstacle_index) = w_wall;
                    self.obstacles(:,:,5,obstacle_index) = u_wall;
    
                    % Move on to next obstacle
                    obstacle_index = obstacle_index + 1;
                end
            end
            self.obstacle_count = obstacle_index - 1;
        end
        function path_exists = existFeasiblePath(self, v_star, v_plus)
            path_exists = true;
            % For each wall in each obstacle
            for obstacle = 1:self.obstacle_count
                for wall = 1:5
                    % Extract the verticies of the rectangle forming the wall
                    ABCD = self.obstacles(:,:, wall, obstacle);

                    % check if the given line crosses the wall plane
                    [intersection, between_lines] = self.line_crosses_plane(v_star, v_plus, ABCD);

                    % If it does cross the plane (i.e. they're not parallel
                    % AND the intersection is betweent the end points of
                    % the line (v_star and v_plus)
                    if isnan(between_lines) || between_lines
                        
                        % Check to see if the intersection is in the
                        % borders of the wall (previously the wall was a
                        % plane that exteneded infinately in all
                        % directions)
                        point_is_in_face = self.point_in_face(intersection, ABCD);

                        % If so then the path must intersect this wall
                        % indicate that by setting path_exists = false and
                        % there is no need to continue so return.
                        if point_is_in_face
                            path_exists = false;
                            return
                        end
                    end
                end
            end
        end
        function generate_obstacle_files(self, home, file_name)
            % If the flag is set to save files.
            if self.save_files

                % POI File -----------------------------------------------
    
                % Unpack
                poi_xNorth = self.obstacle_centers(1,:);
                poi_yEast  = self.obstacle_centers(2,:);
                poi_zDown  = self.obstacle_centers(3,:);
    
                % Convert to geodesic lattitude and longitude
                [poi_lat,poi_lon,~] = projectWorld.local2latlon(poi_xNorth,poi_yEast,poi_zDown,home);
    
                % Create POI file
                fileID = fopen(file_name+" POI"+".txt",'w');
    
                % Write POI to file
                for o = 1:self.obstacle_count
                    fprintf(fileID,"%.13f\t%.12f\tObstacle %i - %i boxes\n",...
                        poi_lat(o),poi_lon(o),o,round(self.obstacle_heights(o)/self.obstacle_height_increment));
                end
    
                % Close POI File
                fclose(fileID);
    
                % POLY File ----------------------------------------------
    
                % Create a polygon showing the boarders of the obstacle.
                % Each obstacle will have its own poly file.
                for o = 1:self.obstacle_count
    
                    % Unpack
                    poly_xNorth = self.obstacle_edges(1,:,o);
                    poly_yEast  = self.obstacle_edges(2,:,o);
                    poly_zDown  = self.obstacle_edges(3,:,o);
        
                    % Convert to geodesic lattitude and longitude
                    [poly_lat,poly_lon,~] = projectWorld.local2latlon(poly_xNorth,poly_yEast,poly_zDown,home);
                    
                    % Create poly file name. This should match the POI file for
                    % easy reference.
                    full_file_name = sprintf(file_name+" Obstacle %i Poly"+".poly",o);
    
                    % Create poly file
                    fileID = fopen(full_file_name,'w');
    
                    % Write each of the 4 cornors to the poly file
                    for i = 1:4
                        fprintf(fileID,"%.13f %.12f\n",poly_lat(i),poly_lon(i));
                    end
    
                    % Close the poly file
                    fclose(fileID);
    
                end
                
                % Rename the world variable for saving
                world = self;

                % Save the world file
                save(file_name + " World.mat","world");
            end
        end
    end
    methods (Static = true)
        function [intersection, between_lines] = line_crosses_plane(p1, p2, ABCD)
            % Check if a line intersects a surface
            % m*z+b=ABC*[x;y]+B
            % b-B=[ABC,-m]*[x;y;z]
            % Intersection exists if rank([ABC,-m]) == 3
            % [x;y;z] = [ABC,-m]^-1*(b-B)
    
            % Vector and base point definition of a line.
            m = (p2-p1);
            b = p1;
    
            % Two vector and base point definition of a plane (i.e. the
            % wall) We also append on the vector of the line so that we
            % have a 3x3 matrix.
            M = [ABCD(:,3)-ABCD(:,1),ABCD(:,2)-ABCD(:,1),-m];
            B = ABCD(:,1);


            % If M is invertable then the two vectors forming the plane
            % (defined to be linerarly independant) must be linearly
            % independant with the vector forming the line. This implies
            % that there exists a point where the line intersects the
            % plane. We find that point by inverting the matrix (see the
            % math above).
            if rank(M) == 3
                % Coeficents for the vectors defining the plane and line
                % at the intersection.
                xyz = M^-1*(b-B);

                % We could also find the intersection point with M(:,1:2)*xyz(1:2)
                % + B.
                intersection = m*xyz(3) + b;

                % Confirm that the intersection occurs between the start
                % and end of the path.
                between_lines = (0<=xyz(3)) && (xyz(3)<=1);
            else
                % If M is not invertable then the plane and the lines are
                % parallel.
                intersection = Inf(3,1);
                between_lines = NaN;
            end
        end
        function point_is_in_face = point_in_face(intersection, ABCD)
            % Check if a point on a plane is in a rectangle

            % ABC and CDA angles with vectors pointing away from points B 
            % and D respectively
            ABC = [ABCD(:,1)-ABCD(:,2),ABCD(:,3)-ABCD(:,2)];
            CDA = [ABCD(:,3)-ABCD(:,4),ABCD(:,1)-ABCD(:,4)];

            % Find a linear combination of the two angle vectors that
            % produces a vector from the points B and D to the intersection
            IB = (ABC'*ABC)^-1*ABC'*(intersection-ABCD(:,2));
            ID = (CDA'*CDA)^-1*CDA'*(intersection-ABCD(:,4));

            % If these coefficents are all positive then the point is in
            % the given rectangle.
            point_is_in_face = all(IB>=0) && all(ID>=0);
        end
        function [lat,lon,alt] = local2latlon(xNorth,yEast,zDown,origin)

            % Unpack
            latOrigin = origin(1,:);
            lonOrigin = origin(2,:);
            % altOrigin = origin(3,:);

            % From https://web.archive.org/web/20160629203521/http://gis.stackexchange.com/questions/75528/length-of-a-degree-where-do-the-terms-in-this-formula-come-from
            % Set up "Constants"
            m1 = 111132.92;
            m2 = -559.82;  
            m3 = 1.175;    
            m4 = -0.0023;  
            p1 = 111412.84;
            p2 = -93.5;    
            p3 = 0.118;    
        
            % Calculate the length of a degree of latitude and longitude in meters
            latlen = m1 + m2 * cos(2 * latOrigin) + m3 * cos(4 * latOrigin) + m4 * cos(6 * latOrigin);
            longlen = p1 * cos(latOrigin) + p2 * cos(3 * latOrigin) + p3 * cos(5 * latOrigin);

            % Calculate the latitude and longitude
            lat = xNorth/latlen + latOrigin;
            lon = yEast/longlen + lonOrigin;
            alt = -zDown; % Note altitude is AGL
        end
    end
end