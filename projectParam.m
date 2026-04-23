%% Simulation
clear
close all
clc

%% World
Param.home                      = [37.098369495392056; -113.56788697293449; 806.3]; % lat; lon; altitude MSL
Param.world_limits              = [20;20];
Param.max_box_count             = 18;
Param.obstacle_width            = 0.41;
Param.obstacle_depth            = 0.38;
Param.obstacle_height_increment = 0.53;
Param.obstacle_max_height       = 2;
Param.obstacle_min_height       = 2;
Param.obstacle_minimum_spacing  = 0.80;
Param.obstacle_buffer           = 1;

%% Intial State
pn0 = 0;                        % m
pe0 = 0;                        % m
pd0 = -1;                       % m   - AGL not MSL
pnf = Param.world_limits(1);    % m
pef = Param.world_limits(2);    % m
pdf = pd0;                      % m

% Plan Path
Param.start_and_end_points = [pn0,pnf;
                              pe0,pef;
                              pd0,pdf];

%% Animation

% Waypoint path line width
Param.line_width = 1.5;
Param.marker_size = 10;

%% Path Planner 
Param.distance_to_step = 1;

%% Mission Planner Settings
Param.save_files = true;

%% Plot Settings 
Param.animate = true;
Param.pause_time = 0.1;

%% Axis Scale
offset = 5;
Param.nlim = [-offset, Param.world_limits(1) + offset];
Param.elim = [-offset, Param.world_limits(2) + offset];
Param.dlim = [-2*Param.obstacle_max_height*Param.obstacle_height_increment,    0];

