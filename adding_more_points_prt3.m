%% =====================================================================
%   ROBOT WORKSPACE ANALYSIS & COMPLETE DYNAMIC HIGH-DENSITY TRAJECTORY
% =====================================================================
clear; clc; close all;

%% 1. Load Robot Model
dof100 = importrobot("rocky");
dof100.DataFormat = 'row';

% Safely identify the ultimate end-effector frame name
endEffectorName = dof100.BodyNames{end};

%% 2. Simulation Parameters Setup
numSamples = 30000; 
configTemplate = homeConfiguration(dof100);
numActiveJoints = numel(configTemplate); 

workspacePoints = zeros(numSamples, 3);
configStorage = zeros(numSamples, numActiveJoints); 

%% 3. Joint Limits (Structural Extraction Bypass)
limits = zeros(numActiveJoints, 2);
for j = 1:numActiveJoints
    bodyObj = dof100.getBody(dof100.BodyNames{j+1}); 
    joint = bodyObj.Joint;
    
    if isempty(joint.PositionLimits) || any(isnan(joint.PositionLimits))
        limits(j,:) = deg2rad([-180 180]);
    else
        limits(j,:) = joint.PositionLimits;
    end
end

%% 4. Monte Carlo Workspace Generation
fprintf("Generating high-density 3D volumetric workspace...\n");
for i = 1:numSamples
    q = configTemplate; 
    for j = 1:numActiveJoints
        q(j) = limits(j,1) + (limits(j,2) - limits(j,1)) * rand();
    end
    configStorage(i,:) = q;
    T = getTransform(dof100, q, endEffectorName);
    workspacePoints(i,:) = T(1:3,4)';
end
fprintf("Workspace point cloud generation done.\n");

% Define your explicit initial home position
p_first = [-0.01363, -0.005825, 0.5234];

%% 5. Initial Plot Construction
figure('Name', '6-DoF 20-Segment Trajectory Validation', 'NumberTitle', 'off');
scatter3(workspacePoints(:,1), ...
         workspacePoints(:,2), ...
         workspacePoints(:,3), ...
         3, workspacePoints(:,3), 'filled', 'MarkerFaceAlpha', 0.03); % Faded cloud for clear path visibility
hold on;
grid on; axis equal;
xlabel('X (meters)'); ylabel('Y (meters)'); zlabel('Z (meters)');
title('FIXED 20-SEGMENT CYCLE: HOME -> TRIANGLE -> HOME');
colormap('jet');

%% 6. Extract Main Coplanar Vertices
medianZ = median(workspacePoints(:,3));

% Filter for points within a narrow 5mm horizontal slice
sliceTolerance = 0.005; 
sliceMask = abs(workspacePoints(:,3) - medianZ) < sliceTolerance;
planarPoints = workspacePoints(sliceMask, :);

if size(planarPoints, 1) < 3
    error('Density profile too thin on this plane. Increase numSamples.');
end

% Extract extreme positions to get maximum outer dimensions
[~, idxA] = min(planarPoints(:,1)); % P0: Max Left Extension
[~, idxB] = max(planarPoints(:,1)); % P1: Max Right Extension
[~, idxC] = max(planarPoints(:,2)); % P2: Max Forward Apex

P0 = [planarPoints(idxA, 1), planarPoints(idxA, 2), medianZ];
P1 = [planarPoints(idxB, 1), planarPoints(idxB, 2), medianZ];
P2 = [planarPoints(idxC, 1), planarPoints(idxC, 2), medianZ];

%% 7. Full-Cycle High-Density Path Splitting (Fixed 20-Segment Configuration)
% Locked to exactly 20 segments per leg for 101 perfect total points
numSegments = 30; 

% Leg 1: Approach from home position (p_first) down to the triangle start (P0)
approachLeg = [linspace(p_first(1), P0(1), numSegments+1)', ...
               linspace(p_first(2), P0(2), numSegments+1)', ...
               linspace(p_first(3), P0(3), numSegments+1)'];

% Legs 2, 3, 4: Triangle tracking around the flat coplanar perimeter
edge1 = [linspace(P0(1), P1(1), numSegments+1)', linspace(P0(2), P1(2), numSegments+1)', ones(numSegments+1, 1)*medianZ];
edge2 = [linspace(P1(1), P2(1), numSegments+1)', linspace(P1(2), P2(2), numSegments+1)', ones(numSegments+1, 1)*medianZ];
edge3 = [linspace(P2(1), P0(1), numSegments+1)', linspace(P2(2), P0(2), numSegments+1)', ones(numSegments+1, 1)*medianZ];

% Leg 5: Return path from the triangle end (P0) back up to home (p_first)
returnLeg = [linspace(P0(1), p_first(1), numSegments+1)', ...
             linspace(P0(2), p_first(2), numSegments+1)', ...
             linspace(P0(3), p_first(3), numSegments+1)'];

% Combine all legs sequentially, stripping out overlapping corner indexes
densePath = [approachLeg(1:end-1, :); ...
             edge1(1:end-1, :); ...
             edge2(1:end-1, :); ...
             edge3(1:end-1, :); ...
             returnLeg(:, :)];

% Transpose to meet the exact Polynomial block format (Rows = X,Y,Z | Columns = Waypoints)
wp = densePath';

%% 8. Professional Dynamic Time Vector Generation
T_total = 30.0; % Total cycle duration over 30 seconds ensures highly stable tracking velocities
numWaypoints = size(wp, 2); 
t = linspace(0, T_total, numWaypoints);

%% --- FIXED VELOCITY BOUNDARY CONDITIONS ENGINE ---
velocityBoundary = zeros(3, numWaypoints);
dt = t(2) - t(1); % Automatically computes to exactly 0.3000 seconds

% Compute central finite differences safely across the 101 points
for col = 2:(numWaypoints - 1)
    velocityBoundary(:, col) = (wp(:, col+1) - wp(:, col-1)) / (2 * dt);
end

% Enforce clean static boundary rules (Start and Stop perfectly at 0 m/s at home)
velocityBoundary(:, 1)   = [0; 0; 0];
velocityBoundary(:, end) = [0; 0; 0];

%% 9. Output Analysis Parameters to Command Window
fprintf('\n================= SIMULINK TRAJECTORY CONFIGURATION =================\n');
fprintf('Initial/Final Position (p_first) = [%.5f, %.5f, %.5f] m\n', p_first(1), p_first(2), p_first(3));
fprintf('Triangle Constant Elevation (Z)  = %.6f meters\n', medianZ);
fprintf('Total Path Waypoints Generated   = %d points\n', numWaypoints);
fprintf('Calculated Step Size (dt)        = %.4f seconds\n', dt);
fprintf('Total Trajectory Cycle Duration  = %.1f seconds\n', t(end));
fprintf('Variables saved to workspace: "wp" (%dx%d matrix), "t" (1x%d vector), and "velocityBoundary"\n', ...
        size(wp,1), size(wp,2), length(t));
fprintf('=====================================================================\n');

% Extract explicit positions directly from final arrays to ensure zero plotting gaps
P0_xyz = edge1(1,:);      
P1_xyz = edge1(end,:);    
P2_xyz = edge2(end,:);    

%% 10. Complete Trajectory Rendering
% Plot all high-density step nodes in green
plot3(wp(1,:), wp(2,:), wp(3,:), 'g.', 'MarkerSize', 12); 

% Render the actual spatial tracking sequence lines in red
plot3(wp(1,:), wp(2,:), wp(3,:), 'r-', 'LineWidth', 2.5);  

% Accentuate the three extreme flat triangle vertices using protected coordinates
plot3([P0_xyz(1), P1_xyz(1), P2_xyz(1)], [P0_xyz(2), P1_xyz(2), P2_xyz(2)], [P0_xyz(3), P1_xyz(3), P2_xyz(3)], ...
      'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'y', 'LineWidth', 1.5);

% Highlight the standalone initial/final home position in cyan
plot3(p_first(1), p_first(2), p_first(3), 'co', 'MarkerSize', 12, 'MarkerFaceColor', 'c', 'LineWidth', 2);

legend('Workspace Cloud', 'Dense Track Nodes (101 points)', 'Continuous Flight Trajectory', 'Triangle Corners', 'Home Position (p_first)', 'Location', 'best');
view(3);
rotate3d on;
hold off;