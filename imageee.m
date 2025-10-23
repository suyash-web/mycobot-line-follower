function follow_black_line_no_border

clc; clear; close all;
filename = 'images/s11.jpeg';  
I = imread(filename);

if size(I,3)==3
    grayI = rgb2gray(I);
else
    grayI = I;
end
level = graythresh(grayI);
BW = im2bw(grayI, level);
BW = imclose(BW, strel('disk',5));
BW = imopen(BW, strel('disk',5));
CC = bwconncomp(BW);
numPixels = cellfun(@numel, CC.PixelIdxList);
[~, idx] = max(numPixels);
BWpaper = false(size(BW));
BWpaper(CC.PixelIdxList{idx}) = true;
props = regionprops(BWpaper, 'BoundingBox');
bb = props.BoundingBox; 
Icrop = imcrop(I, bb); 
if size(Icrop,3)==3
    grayCrop = rgb2gray(Icrop);
else
    grayCrop = Icrop;
end
thresholdValue = 200;  
BWline = grayCrop < thresholdValue;  
BWline = imclose(BWline, strel('disk',3));
BWline = imopen(BWline, strel('disk',3));
BWline_clean = imclearborder(BWline);
BWline_clean = bwareafilt(BWline_clean, 1);

BWskel = bwmorph(BWline_clean, 'skel', Inf);
BWend = bwmorph(BWskel, 'endpoints');
[yEnd, xEnd] = find(BWend);
if length(xEnd) < 2
    error('Fewer than 2 endpoints found. Check your thresholding.');
end
endPoints = [xEnd, yEnd];
Dmat = pdist2(endPoints, endPoints);
Dmat = triu(Dmat, 1);
[~, linearIdx] = max(Dmat(:));
[i_max, j_max] = ind2sub(size(Dmat), linearIdx);
startPt = endPoints(i_max,:);
endPt   = endPoints(j_max,:);
pathXY = findPathInSkeleton(BWskel, startPt, endPt);
if isempty(pathXY)
    error('No path found between endpoints.');
end


numSteps = 10;
dists = [0; cumsum(sqrt(sum(diff(pathXY).^2,2)))];
totalLen = dists(end);
stepSize = totalLen / (numSteps - 1);
samplePoints = zeros(numSteps,2);
samplePoints(1,:) = pathXY(1,:);
for i = 2:numSteps
    currDist = (i-1)*stepSize;
    samplePoints(i,:) = interpolatePathPoint(pathXY, dists, currDist);
end

offset = round(bb(1:2));
samplePoints_orig = samplePoints + offset;
    function jointAngles_all = inversee(Wp)
    % Create the rigidBodyTree with modified DH parameters
    robot = rigidBodyTree('DataFormat', 'row');

    % Define the DH parameters (a, alpha, d, theta_offset)
    dh_params = [
        0       0          210     0;       % Joint 1
        0       -pi/2      0       0;       % Joint 2
        250     0          0       0;       % Joint 3
        250     0          109.5   0;       % Joint 4
        0       -pi/2      107     0;       % Joint 5
        0       pi/2       76.2    0;       % Joint 6
    ];

    % Add bodies and joints
    for i = 1:6
        body = rigidBody(['body', num2str(i)]);
        joint = rigidBodyJoint(['joint', num2str(i)], 'revolute');
        setFixedTransform(joint, dh_params(i,:), 'mdh');
        body.Joint = joint;

        if i == 1
            addBody(robot, body, 'base');
        else
            addBody(robot, body, ['body', num2str(i-1)]);
        end
    end

    % Add end-effector
    ee = rigidBody('ee');
    setFixedTransform(ee.Joint, eye(4));
    addBody(robot, ee, 'body6');

    % Initialize inverse kinematics solver
    ik = inverseKinematics('RigidBodyTree', robot);

    % Define weights for IK solution
    weights = [1 1 1 1 1 1];  % xyz + orientation

    % Initial guess (can be zeros or prior solution)
    initialGuess = [-124 -38 102 -156 -94 27];

    % Preallocate joint angle matrix
    jointAngles_all = zeros(size(Wp,2), 6); % N x 6
    disp(jointAngles_all);
    % Loop through each waypoint
    for i = 1:size(Wp, 2)
        x = Wp(1, i);
        y = Wp(2, i);
        z = Wp(3, i);

        % Create pose with position and fixed orientation
        targetPosition = [x, y, z];
        targetOrientation = eul2quat([0, pi, 0]);  % [ZYX]
        targetPose = trvec2tform(targetPosition) * quat2tform(targetOrientation);

        % Solve inverse kinematics
        [configSol, ~] = ik('ee', targetPose, weights, initialGuess);
        configSol_deg = rad2deg(configSol);

        % Save joint angles
        jointAngles_all(i, :) = configSol_deg;

        % Optional: update guess to improve next solution
        initialGuess = configSol;
        
        % Optional display
        % fprintf('targetPosition = [%.4f, %.4f, %.4f];\n', x, y, z);
        % fprintf('Joint Angles (deg): ');
        % disp(configSol_deg);
    end
    assignin('base', 'jointAngles_all', jointAngles_all);
    end
    function Wp = createWp(mappedCoordinates, zValue)

    % Create the 3xN waypoint matrix
    Wp = [mappedCoordinates(:,1)'; 
          mappedCoordinates(:,2)'; 
          repmat(zValue, 1, size(mappedCoordinates,1))];
    
    % Transform coordinate system
    Wp(1,:) = -(Wp(1,:) + 150);
    Wp(2,:) = -(Wp(2,:) + 400);
    
    % Reverse the order of columns
    Wp = Wp(:, end:-1:1);

    % Optional: print formatted version like static variable
    jointAngles=inversee(Wp);
end
figure;
imshow(I); hold on;
plot(samplePoints_orig(:,1), samplePoints_orig(:,2), 'g-', 'LineWidth', 3);
plot(samplePoints_orig(:,1), samplePoints_orig(:,2), 'bo', 'MarkerSize', 8, 'LineWidth', 2);
title('Original Image with Green Line Overlay');
hold off;
pixelScale = 150 / size(Icrop, 2);  % mm per pixel (width of Icrop in pixels)
worldPoints_mm = samplePoints * pixelScale;  % in cropped coordinate system
mappedX = worldPoints_mm(:,1);
mappedX = 150 - mappedX;
mappedY = worldPoints_mm(:,2);
mappedCoordinates = [mappedX, mappedY];

zValue = 70;
Wp = createWp(mappedCoordinates, zValue);
assignin('base', 'Wp', Wp);
figure;
scatter(mappedX, mappedY, 100, 'filled');
axis equal;                  % preserve aspect ratio
xlim([0 150]); ylim([0 150]);% plot from 0..150 in both x,y
xlabel('X (mm)'); ylabel('Y (mm)');
title('Mapped Sample Points (Bottom-Left Corner at (0,0))');
grid on;
xticks = get(gca, 'XTick');        % get the original X ticks
yticks = get(gca, 'YTick');        % get the original Y ticks

xlabels = -(xticks + 150);            % map from 0–150 → -150 to 0
ylabels = -(yticks + 400);            % map from 0–150 → -400 to -250

set(gca, 'XTickLabel', xlabels);   % apply new X labels
set(gca, 'YTickLabel', ylabels);  
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Local Function: findPathInSkeleton
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function pathXY = findPathInSkeleton(BWskel, startPt, endPt)

startRC = [startPt(2), startPt(1)];
endRC   = [endPt(2), endPt(1)];
[numRows, numCols] = size(BWskel);
neighbors = [ -1 -1; -1 0; -1 1; 0 -1; 0 1; 1 -1; 1 0; 1 1];

visited = false(numRows, numCols);
parent  = zeros(numRows, numCols, 2, 'int32');

queue = startRC;
visited(startRC(1), startRC(2)) = true;
found = false;

while ~isempty(queue)
    current = queue(1,:);
    queue(1,:) = [];
    if isequal(current, endRC)
        found = true;
        break;
    end
    for i = 1:size(neighbors,1)
        nr = current(1) + neighbors(i,1);
        nc = current(2) + neighbors(i,2);
        if nr >= 1 && nr <= numRows && nc >= 1 && nc <= numCols
            if BWskel(nr, nc) && ~visited(nr, nc)
                visited(nr, nc) = true;
                parent(nr, nc, :) = current;
                queue = [queue; nr, nc];  %#ok<AGROW>
            end
        end
    end
end

if ~found
    pathXY = [];
    return;
end

backPath = endRC;
cur = endRC;
while ~isequal(cur, startRC)
    pr = parent(cur(1), cur(2), 1);
    pc = parent(cur(1), cur(2), 2);
    cur = [pr, pc];
    backPath = [backPath; cur];
end
backPath = flipud(backPath);
% Convert from (row, col) to (x,y)
pathXY = [backPath(:,2), backPath(:,1)];
end

function pt = interpolatePathPoint(pathXY, dists, targetDist)
% INTERPOLATEPATHPOINT returns an (x,y) coordinate interpolated along pathXY
% corresponding to targetDist (distance along the cumulative path).
if targetDist <= 0
    pt = pathXY(1,:);
    return;
end
if targetDist >= dists(end)
    pt = pathXY(end,:);
    return;
end
idx = find(dists <= targetDist, 1, 'last');
if abs(dists(idx) - targetDist) < 1e-9
    pt = pathXY(idx,:);
    return;
end
x1 = pathXY(idx,1); y1 = pathXY(idx,2);
x2 = pathXY(idx+1,1); y2 = pathXY(idx+1,2);
d1 = dists(idx); d2 = dists(idx+1);
frac = (targetDist - d1) / (d2 - d1);
pt = [(1-frac)*x1 + frac*x2, (1-frac)*y1 + frac*y2];
end