close all; clear all; clc;
addpath('A_star')
% Environment map in 2D space 
xStart = 3.0;
yStart = 40.0;
xTarget = 25.0;
yTarget = 9.0;
MAX_X = 50;
MAX_Y = 50;
map = obstacle_map(xStart, yStart, xTarget, yTarget, MAX_X, MAX_Y);

% Waypoint Generator Using the A* 
path = A_star_search(map, MAX_X,MAX_Y);

% visualize the 2D grid map
visualize_map(map, path, []);

% save map
% save('Data/map.mat', 'map', 'MAX_X', 'MAX_Y');

