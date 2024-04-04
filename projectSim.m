projectParam

% Reset Random Number Generator for repeatablity
% rng(1);

% Mission Plan File Name
file_name = "Test Mission";

% Instantiate objects
world         = projectWorld(Param);
path_planner  = projectExamplePathPlanner(Param);
animation     = projectAnimation(Param);

% Draw the obstacles
animation.draw_world(world,Param.start_and_end_points);

% Export Obstacle Files
world.generate_obstacle_files(Param.home, file_name)

% Timer to keep track of how long the planning takes
planning_timer = tic;

% ------------------------------------------------------------------------
% PROJECT 1
% ------------------------------------------------------------------------
% Impliment your path planning algorithm here. See Canvas for rules and
% details. You must set the variable waypoint_path to a list of waypoint
% with each column representing one waypoint. The variable world is a world
% object that can be interfaced with just like was done in homework 10.
% Your goal is to plan a path between Param.start_and_end_points(:,1) and 
% Param.start_and_end_points(:,2). Your algoirthm should also create and 
% save a mission plan file as described on canvas.

waypoint_path = path_planner.planRRT(world, Param.start_and_end_points(:,1), Param.start_and_end_points(:,2));
waypoint_path = path_planner.smoothRRT(world, waypoint_path);
path_planner.generate_mission_plan_file(waypoint_path, Param.home, file_name)

% ------------------------------------------------------------------------
% PROJECT 1
% ------------------------------------------------------------------------

% Calculate performance variables.
planning_time = toc(planning_timer);
length_of_path = sum(vecnorm(waypoint_path(:,2:end) - waypoint_path(:,1:end-1),2,1));
number_of_waypoints = size(waypoint_path,2);
path_exists = true;
for i = 2:number_of_waypoints
    path_exists = path_exists && world.existFeasiblePath(waypoint_path(:,i-1), waypoint_path(:,i));
end

% Display performance parameters
fprintf("Your planner took %7.5e s to run.\n",planning_time);
fprintf("Your path is %7f m long.\n",length_of_path);
fprintf("Your path has %3i waypoints.\n",number_of_waypoints);
if path_exists
    fprintf("Your path is valid.\n");
else
    fprintf("Your path is NOT valid.\n"); 
end 

% Draw the path
animation.draw_path(waypoint_path);

% Activate the desired figure
list_of_figures =  findobj('type','figure');
number_of_figures = length(list_of_figures);
if 1 <= number_of_figures
    figure(1);
end

