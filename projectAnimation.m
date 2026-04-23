classdef projectAnimation < handle
    properties
        animate
        axis
        line_width
        marker_size
    end
    methods
        function self = projectAnimation(Param)

            % Drawing Flags ----------------------------------------------
            self.animate = Param.animate;

            % Drawing Settings -------------------------------------------
            self.line_width  = Param.line_width;
            self.marker_size = Param.marker_size;

            % Draw the vehcile -------------------------------------------
            if self.animate
                figure('Windowstyle','docked','name',"Animation");
                clf;
                hold on;
                xlabel("Position North (m)")
                ylabel("Position West  (m)")
                zlabel("Altitude (m)")
                axis("equal");
                xlim(Param.nlim)
                ylim(fliplr(-Param.elim))
                zlim(fliplr(-Param.dlim))
                grid on;
                view(3)
                self.axis = gca;
            end
        end

        function draw_world(self, world, end_points)
            % Get rotation matrix
            Ri2m = self.i2m_rotation_matrix();

            % Draw each obstacle
            for o = 1:world.obstacle_count
                % Draw each wall
                for w = 1:5
                    % Rotate into matlab frame
                    points = Ri2m*world.obstacles(:,:,w,o);

                    % Actually draw object
                    fill3(self.axis, points(1,:), points(2,:), points(3,:), [1,1,1]*0.7);
                end
            end

            % Rotate end points into matlab frame
            end_points = Ri2m*end_points;

            % Draw each end point
            plot3(end_points(1,:), end_points(2,:), end_points(3,:),"pentagram","MarkerSize",2*self.marker_size,'Color','b');
        end

        function draw_path(self, path, color)
            if self.animate
                % Get rotation matrix
                Ri2m = self.i2m_rotation_matrix();
    
                % Rotate path into matlab frame
                path = Ri2m*path;
    
                % Draw the path
                plot3(path(1,:), path(2,:), path(3,:),"-x","LineWidth",self.line_width,"MarkerSize",self.marker_size,"Color",color);
            end
        end

        function Ri2m = i2m_rotation_matrix(~)
            % passive postive rotation from the inertial to the matlab
            % drawing reference frame.
            Ri2m = [  1,  0,  0;
                      0, -1,  0;
                      0,  0, -1];
        end
    end
end