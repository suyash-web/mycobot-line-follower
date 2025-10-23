function jointAngles_all = mycobot_ik(image_path)
    % Main MATLAB function for black line following and IK calculation
    
    % Clean workspace
    clc; close all;
    
    % Image processing pipeline
    I = imread(image_path);

    % Convert to grayscale if needed
    if size(I,3)==3
        grayI = rgb2gray(I);
    else
        grayI = I;
    end
    
    % Thresholding and morphological operations
    level = graythresh(grayI);
    BW = imbinarize(grayI, level);
    BW = imclose(BW, strel('disk',5));
    BW = imopen(BW, strel('disk',5));
    
    % Find largest connected component (paper)
    CC = bwconncomp(BW);
    numPixels = cellfun(@numel, CC.PixelIdxList);
    [~, idx] = max(numPixels);
    BWpaper = false(size(BW));
    BWpaper(CC.PixelIdxList{idx}) = true;
    
    % Crop to paper region
    props = regionprops(BWpaper, 'BoundingBox');
    bb = props.BoundingBox; 
    Icrop = imcrop(I, bb); 
    
    % Process cropped image for line detection
    if size(Icrop,3)==3
        grayCrop = rgb2gray(Icrop);
    else
        grayCrop = Icrop;
    end
    
    thresholdValue = 180;  
    BWline = grayCrop < thresholdValue;  
    BWline = imclose(BWline, strel('disk',3));
    BWline = imopen(BWline, strel('disk',3));
    BWline_clean = imclearborder(BWline);
    BWline_clean = bwareafilt(BWline_clean, 1);
    
    % Skeletonization and path finding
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
    
    % Sample points along path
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
    
    % Coordinate transformation
    offset = round(bb(1:2));
    samplePoints_orig = samplePoints + offset;
    
    % Create waypoints
    pixelScale = 150 / size(Icrop, 2);  % mm per pixel
    worldPoints_mm = samplePoints * pixelScale;
    mappedX = 150 - worldPoints_mm(:,1);
    mappedY = worldPoints_mm(:,2);
    mappedCoordinates = [mappedX, mappedY];
    zValue = 70;
    
    % Generate joint angles
    Wp = createWp(mappedCoordinates, zValue);
    jointAngles_all = inversee(Wp);
    
    %%%%%%%%%%%%%%%%%%%%%%%%% Nested Functions %%%%%%%%%%%%%%%%%%%%%%%%%%%%
    function Wp = createWp(mappedCoordinates, zValue)
        Wp = [mappedCoordinates(:,1)'; 
              mappedCoordinates(:,2)'; 
              repmat(zValue, 1, size(mappedCoordinates,1))];
        Wp(1,:) = -(Wp(1,:) + 150);
        Wp(2,:) = -(Wp(2,:) + 400);
        Wp = Wp(:, end:-1:1);
    end

    function jointAngles_all = inversee(Wp)
        robot = rigidBodyTree('DataFormat', 'row');
        dh_params = [
            0       0          210     0;       % Joint 1
            0       -pi/2      0       0;       % Joint 2
            250     0          0       0;       % Joint 3
            250     0          109.5   0;       % Joint 4
            0       -pi/2      107     0;       % Joint 5
            0       pi/2       76.2    0;       % Joint 6
        ];
        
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
        
        home_angles_deg = [-124.622, -38.788, 102.501, -155.654, -94.482, 27.510];
        ee = rigidBody('ee');
        setFixedTransform(ee.Joint, eye(4));
        addBody(robot, ee, 'body6');
        
        ik = inverseKinematics('RigidBodyTree', robot);
        weights = [1 1 1 1 1 1];
        initialGuess = [-124 -38 102 -156 -94 27];
        jointAngles_all = zeros(size(Wp,2), 6);
        
        for i = 1:size(Wp, 2)
            targetPosition = [Wp(1,i), Wp(2,i), Wp(3,i)];
            targetOrientation = eul2quat([0, pi, 0]);
            targetPose = trvec2tform(targetPosition) * quat2tform(targetOrientation);
            [configSol, ~] = ik('ee', targetPose, weights, initialGuess);
            jointAngles_all(i, :) = rad2deg(configSol);
            initialGuess = configSol;
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%% Local Functions %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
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