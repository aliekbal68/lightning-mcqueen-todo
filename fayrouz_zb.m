%% =====================================================================
%   ROBOT WORKSPACE ANALYSIS & COPLANAR TRAJECTORY GENERATION
% =====================================================================
clear; clc; close all;

%% 1. Load Robot Model
dof100 = importrobot("rocky");
dof100.DataFormat = 'row';

% Safely identify the ultimate end-effector frame name
endEffectorName = dof100.BodyNames{end};

%% 2. Simulation Parameters Setup
numSamples = 25000; % Increased density for cleaner planar filtering slices

configTemplate = homeConfiguration(dof100);
numActiveJoints = numel(configTemplate); 

workspacePoints = zeros(numSamples, 3);
configStorage = zeros(numSamples, numActiveJoints); 

%% 3. Joint Limits (Structural Extraction Bypass)
limits = zeros(numActiveJoints, 2);

for j = 1:numActiveJoints
    % Dynamically map moving joints skipping the base frame structural offset
    bodyObj = dof100.getBody(dof100.BodyNames{j+1}); 
    joint = bodyObj.Joint;
    
    if isempty(joint.PositionLimits) || any(isnan(joint.PositionLimits))
        limits(j,:) = deg2rad([-180 180]);
    else
        limits(j,:) = joint.PositionLimits;
    end
end

%% 4. Monte Carlo Workspace Generation
fprintf("Generating 3D volumetric workspace point cloud...\n");

for i = 1:numSamples
    q = configTemplate; 
    
    % Randomize moving joints within bounds
    for j = 1:numActiveJoints
        q(j) = limits(j,1) + (limits(j,2) - limits(j,1)) * rand();
    end
    
    configStorage(i,:) = q;
    
    % Compute Forward Kinematics
    T = getTransform(dof100, q, endEffectorName);
    workspacePoints(i,:) = T(1:3,4)';
end

fprintf("Point cloud generation done.\n");

%% 5. Initial Plot Construction
figure('Name', '6-DoF Workspace & Coplanar Trajectory', 'NumberTitle', 'off');
scatter3(workspacePoints(:,1), ...
         workspacePoints(:,2), ...
         workspacePoints(:,3), ...
         3, workspacePoints(:,3), 'filled', 'MarkerFaceAlpha', 0.15);
hold on;

grid on; axis equal;
xlabel('X (meters)'); ylabel('Y (meters)'); zlabel('Z (meters)');
title('3D WORKSPACE CLOUD WITH COPLANAR TRAJECTORY PATH');
colormap('jet');

%% 6. Spatial Coordinate Statistics
fprintf("\n===== VOLUMETRIC WORKSPACE ANALYSIS =====\n");
minX = min(workspacePoints(:,1)); maxX = max(workspacePoints(:,1));
minY = min(workspacePoints(:,2)); maxY = max(workspacePoints(:,2));
minZ = min(workspacePoints(:,3)); maxZ = max(workspacePoints(:,3));

xRange = maxX - minX;
yRange = maxY - minY;
zRange = maxZ - minZ;

fprintf("X Axis Limits: Min = %10.6f m | Max = %10.6f m | Range = %.6f m\n", minX, maxX, xRange);
fprintf("Y Axis Limits: Min = %10.6f m | Max = %10.6f m | Range = %.6f m\n", minY, maxY, yRange);
fprintf("Z Axis Limits: Min = %10.6f m | Max = %10.6f m | Range = %.6f m\n", minZ, maxZ, zRange);

R = rank(workspacePoints);
fprintf("Workspace Rank = %d (Confirms volumetric dimensional spread)\n", R);

%% 7. Extract 3 Coplanar Points (Parallel to X-Y Plane)
% Locate the median horizontal centerline height layer
medianZ = median(workspacePoints(:,3));

% Filter for points within a narrow 5mm horizontal geometric slice
sliceTolerance = 0.005; 
sliceMask = abs(workspacePoints(:,3) - medianZ) < sliceTolerance;

planarPoints = workspacePoints(sliceMask, :);
planarConfigs = configStorage(sliceMask, :);

if size(planarPoints, 1) < 3
    error('Density profile too thin on this plane. Increase numSamples.');
end

% Pick maximum extreme coordinates inside this isolated horizontal plane
[~, idxA] = min(planarPoints(:,1)); % Point A: Max Left Extension
[~, idxB] = max(planarPoints(:,1)); % Point B: Max Right Extension
[~, idxC] = max(planarPoints(:,2)); % Point C: Max Forward Extension (Apex)

% Override Z entries to absolute matching values to enforce 100% coplanarity
pA = [planarPoints(idxA, 1), planarPoints(idxA, 2), medianZ];
pB = [planarPoints(idxB, 1), planarPoints(idxB, 2), medianZ];
pC = [planarPoints(idxC, 1), planarPoints(idxC, 2), medianZ];

% Retrieve corresponding structural joint angles
qA = planarConfigs(idxA, :);
qB = planarConfigs(idxB, :);
qC = planarConfigs(idxC, :);

fprintf('\n================ COPLANAR TRIANGULAR TARGETS (X-Y) ================\n');
fprintf('Target Path Elevation Height (Z) = %.6f meters\n\n', medianZ);
fprintf('POINT A (Left Vertex):\n  Coordinates [X, Y, Z]: [%.6f, %.6f, %.6f]\n  Joint positions: ', pA(1), pA(2), pA(3)); disp(qA);
fprintf('POINT B (Right Vertex):\n  Coordinates [X, Y, Z]: [%.6f, %.6f, %.6f]\n  Joint positions: ', pB(1), pB(2), pB(3)); disp(qB);
fprintf('POINT C (Forward Apex Vertex):\n  Coordinates [X, Y, Z]: [%.6f, %.6f, %.6f]\n  Joint positions: ', pC(1), pC(2), pC(3)); disp(qC);
fprintf('===================================================================\n');

%% 8. Draw Trajectory Paths and Overlays
triangleX = [pA(1), pB(1), pC(1), pA(1)];
triangleY = [pA(2), pB(2), pC(2), pA(2)];
triangleZ = [pA(3), pB(3), pC(3), pA(3)];

% Render closed trajectory wireframe
plot3(triangleX, triangleY, triangleZ, 'r-', 'LineWidth', 4);

% Highlight coplanar vector vertices
plot3([pA(1), pB(1), pC(1)], [pA(2), pB(2), pC(2)], [pA(3), pB(3), pC(3)], ...
      'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'y', 'LineWidth', 1.5);

legend('3D Workspace Cloud', 'Coplanar Path (X-Y Plane)', 'Target Nodes', 'Location', 'best');
view(3);
rotate3d on;
hold off;