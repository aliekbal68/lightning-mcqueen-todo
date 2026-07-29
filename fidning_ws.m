%% =====================================
%   ROBOT WORKSPACE CHECK (WITH FURTHEST POINT)
% =====================================
clear; clc; close all;

%% 1. Load robot
dof100 = importrobot("rocky");
dof100.DataFormat = 'row';

% Safely get the true end-effector frame name
endEffectorName = dof100.BodyNames{end};

%% 2. Setup Parameters
numSamples = 20000;

configTemplate = homeConfiguration(dof100);
numActiveJoints = numel(configTemplate); % Number of moving variables

workspacePoints = zeros(numSamples,3);
configStorage = zeros(numSamples, numActiveJoints); % Array to store joint states

%% 3. Joint Limits (Safe structural mapping)
limits = zeros(numActiveJoints, 2);

% Extract limits based on active joint configuration names
for j = 1:numActiveJoints
    bodyObj = dof100.getBody(dof100.BodyNames{j+1}); % Skipping Base safely
    joint = bodyObj.Joint;
    
    if isempty(joint.PositionLimits) || any(isnan(joint.PositionLimits))
        limits(j,:) = deg2rad([-180 180]);
    else
        limits(j,:) = joint.PositionLimits;
    end
end

%% 4. Monte Carlo Workspace Generation
fprintf("Generating workspace for 6-DoF system...\n");

for i = 1:numSamples
    
    q = configTemplate; % Copy row vector template
    
    % Randomize every single active joint over its true limits
    for j = 1:numActiveJoints
        q(j) = limits(j,1) + (limits(j,2) - limits(j,1)) * rand();
    end
    
    % Save configuration state
    configStorage(i,:) = q;
    
    % Compute true 3D transformation matrix
    T = getTransform(dof100, q, endEffectorName);
    
    % Store absolute position translation [X, Y, Z]
    workspacePoints(i,:) = T(1:3,4)';
end

fprintf("Done.\n");

%% 5. Plot workspace
figure('Name', 'Reachable 3D Volume Analysis');
scatter3(workspacePoints(:,1), ...
         workspacePoints(:,2), ...
         workspacePoints(:,3), ...
         3, workspacePoints(:,3), 'filled');
hold on;

grid on;
axis equal;
xlabel('X (meters)'); ylabel('Y (meters)'); zlabel('Z (meters)');
title('FULL 3D ROBOT WORKSPACE VOLUME');
colormap('jet');

%% 6. Workspace statistics
fprintf("\n===== WORKSPACE ANALYSIS =====\n");

minX = min(workspacePoints(:,1)); maxX = max(workspacePoints(:,1));
minY = min(workspacePoints(:,2)); maxY = max(workspacePoints(:,2));
minZ = min(workspacePoints(:,3)); maxZ = max(workspacePoints(:,3));

xRange = maxX - minX;
yRange = maxY - minY;
zRange = maxZ - minZ;

fprintf("X Axis Limits: Min = %10.6f m | Max = %10.6f m | Total Range = %.6f meters\n", minX, maxX, xRange);
fprintf("Y Axis Limits: Min = %10.6f m | Max = %10.6f m | Total Range = %.6f meters\n", minY, maxY, yRange);
fprintf("Z Axis Limits: Min = %10.6f m | Max = %10.6f m | Total Range = %.6f meters\n", minZ, maxZ, zRange);

%% 7. Rank check
R = rank(workspacePoints);
fprintf("\nWorkspace rank = %d\n", R);

%% 8. NEW: Find, Display, and Plot the Absolute Furthest Point
% Calculate Euclidean distance from origin for every point
distances = sqrt(sum(workspacePoints.^2, 2));

% Find the maximum distance and its index location
[maxDistance, maxIdx] = max(distances);

furthestCoords = workspacePoints(maxIdx, :);
furthestJoints = configStorage(maxIdx, :);

fprintf("\n================ MAXIMUM REACH ANALYSIS ================\n");
fprintf("Absolute Furthest Distance from Base = %.6f meters\n", maxDistance);
fprintf("Exact Coordinates: X = %.6f, Y = %.6f, Z = %.6f\n", furthestCoords(1), furthestCoords(2), furthestCoords(3));
fprintf("Required Joint Angles (Radians):\n");
disp(furthestJoints);
fprintf("Required Joint Angles (Degrees):\n");
disp(rad2deg(furthestJoints));
fprintf("========================================================\n");

% Highlight the furthest point on the 3D plot with a gold star
plot3(furthestCoords(1), furthestCoords(2), furthestCoords(3), ...
      'p', 'MarkerSize', 15, 'MarkerFaceColor', [1 0.85 0], 'MarkerEdgeColor', 'k');
legend('Workspace Cloud', 'Furthest Reach Point', 'Location', 'best');

view(3);
rotate3d on;
hold off;