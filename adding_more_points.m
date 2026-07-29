%% =====================================================================
%   ROBOT WORKSPACE ANALYSIS & HIGH-DENSITY BULLETPROOF TRAJECTORY
% =====================================================================
clear; clc; close all;

%% 1. Load Robot Model
dof100 = importrobot("rocky");
dof100.DataFormat = 'row';
p_first = [-0.01363  -0.005825   0.5234];
P0_xyz  = [-0.390275 -0.033087   0.309158];
P1_xyz  = [ 0.385433 -0.055136   0.309158];
P2_xyz  = [-0.042113  0.382868   0.309158];

% Safely identify the ultimate end-effector frame name
endEffectorName = dof100.BodyNames{end};

%% 2. Simulation Parameters Setup
numSamples = 30000; % Increased sampling to find a very dense planar cut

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

%% 5. Initial Plot Construction
figure('Name', '6-DoF High-Density Trajectory Validation', 'NumberTitle', 'off');
scatter3(workspacePoints(:,1), ...
         workspacePoints(:,2), ...
         workspacePoints(:,3), ...
         3, workspacePoints(:,3), 'filled', 'MarkerFaceAlpha', 0.08); % Faded cloud for clear path visibility
hold on;

grid on; axis equal;
xlabel('X (meters)'); ylabel('Y (meters)'); zlabel('Z (meters)');
title('HIGH-DENSITY FLIP-PROOF COPLANAR TRAJECTORY');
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

%% 7. High-Density Path Splitting (Flip-Proof Injection)
% CRITICAL FIX: Split each edge into 30 tightly spaced steps to lock the IK orientation
numSegments = 30; 

edge1 = [linspace(P0(1), P1(1), numSegments+1)', linspace(P0(2), P1(2), numSegments+1)', ones(numSegments+1, 1)*medianZ];
edge2 = [linspace(P1(1), P2(1), numSegments+1)', linspace(P1(2), P2(2), numSegments+1)', ones(numSegments+1, 1)*medianZ];
edge3 = [linspace(P2(1), P0(1), numSegments+1)', linspace(P2(2), P0(2), numSegments+1)', ones(numSegments+1, 1)*medianZ];

% Combine rows safely and eliminate duplicate corner points
densePath = [edge1(1:end-1, :); edge2(1:end-1, :); edge3(:, :)];

% Transpose to meet the exact Polynomial block format (Rows = X,Y,Z | Columns = Waypoints)
wp = densePath';

%% 8. Professional Dynamic Time Vector Generation (10 Hz Tracking)
timeStep = 0.1; % Suitable 0.1s time delay between tightly spaced points
numWaypoints = size(wp, 2); 
t = 0 : timeStep : (numWaypoints - 1) * timeStep;

%% 9. Output Analysis Parameters to Command Window
fprintf('\n================= SIMULINK TRAJECTORY CONFIGURATION =================\n');
fprintf('Constant Elevation (Z)     = %.6f meters\n', medianZ);
fprintf('Total Generated Waypoints   = %d points\n', numWaypoints);
fprintf('Selected Time Step (dt)     = %.1f seconds per point\n', timeStep);
fprintf('Total Trajectory Duration   = %.1f seconds\n', t(end));
fprintf('Variables saved to workspace: "wp" (%dx%d matrix) and "t" (1x%d vector)\n', ...
        size(wp,1), size(wp,2), length(t));
fprintf('=====================================================================\n');

%% 10. Trajectory Overlay Plotting
% Render the ultra-dense step structure in bright green
plot3(wp(1,:), wp(2,:), wp(3,:), 'g.', 'MarkerSize', 12); 

% Smooth trajectory path line connection
plot3(wp(1,:), wp(2,:), wp(3,:), 'r-', 'LineWidth', 3);  

% Accentuate the three extreme target corner boundaries
plot3([P0(1), P1(1), P2(1)], [P0(2), P1(2), P2(2)], [P0(3), P1(3), P2(3)], ...
      'ko', 'MarkerSize', 12, 'MarkerFaceColor', 'y', 'LineWidth', 2);

legend('Workspace Volumetric Cloud', 'Dense Step Guides (91 Nodes)', 'Continuous Cartesian Path', 'Main Vertices', 'Location', 'best');
view(3);
rotate3d on;
hold off;