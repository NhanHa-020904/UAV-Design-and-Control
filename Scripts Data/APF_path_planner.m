function waypoints_APF = APF_path_planner( ...
    homePose, waypoints, obsPos, obsSize, ...
    K_att, K_rep, d0, stepSize, maxIterations)

%% ============================================================
% APF PATH PLANNER
%
% INPUT
%   homePose      : [3x1] initial position
%   waypoints     : [3xN] original waypoints
%   obsPos        : [Mx3] obstacle centers
%   obsSize       : [Mx3] obstacle dimensions [L W H]
%
% OUTPUT
%   waypoints_APF : [3xN] waypoints including avoidance points
%
% NOTE:
%   homePose is NOT included in the output.
%   Trajectory Generator already receives homePose separately.
%% ============================================================


%% ============================================================
% APF PARAMETERS
%% ============================================================

safetyMargin = 0.75;          % [m]

% Minimum distance between retained APF waypoints
minWaypointDistance = 1.0;  % [m]

% Tangential force used to escape directly facing an obstacle
K_tangent = 1.0;


%% ============================================================
% INITIALIZATION
%% ============================================================

currentStart = homePose(:);

% IMPORTANT:
% Do NOT put homePose into waypoints_APF.
waypoints_APF = zeros(3,0);


%% ============================================================
% PROCESS EACH ORIGINAL WAYPOINT
%% ============================================================

for k = 1:size(waypoints,2)

    goal = waypoints(:,k);


    %% --------------------------------------------------------
    % Check direct path
    %% --------------------------------------------------------

    directPathSafe = isPathSafeBox( ...
        currentStart, ...
        goal, ...
        obsPos, ...
        obsSize, ...
        safetyMargin);


    %% ========================================================
    % CASE 1: DIRECT PATH IS SAFE
    %% ========================================================

    if directPathSafe

        % Keep the original waypoint
        waypoints_APF = ...
            [waypoints_APF goal];

        currentStart = goal;

        continue;

    end


    %% ========================================================
    % CASE 2: OBSTACLE BLOCKS PATH
    %% ========================================================

    [rawPath,reachedGoal] = generateAPFsegment( ...
        currentStart, ...
        goal, ...
        obsPos, ...
        obsSize, ...
        K_att, ...
        K_rep, ...
        K_tangent, ...
        d0, ...
        stepSize, ...
        maxIterations, ...
        safetyMargin);


    %% --------------------------------------------------------
    % Simplify raw APF path
    %% --------------------------------------------------------

    simplifiedPath = simplifyPathLOS( ...
        rawPath, ...
        obsPos, ...
        obsSize, ...
        safetyMargin, ...
        minWaypointDistance);


    %% --------------------------------------------------------
    % Add APF path
    %
    % simplifiedPath contains:
    %
    % start → avoidance points → goal
    %
    % We don't add start because it already exists as
    % the previous waypoint.
    %% --------------------------------------------------------

    if size(simplifiedPath,2) >= 2

        waypoints_APF = ...
            [waypoints_APF simplifiedPath(:,2:end)];

    else

        % Safety fallback
        waypoints_APF = ...
            [waypoints_APF goal];

    end


    %% --------------------------------------------------------
    % Next segment starts from the ORIGINAL goal
    %
    % This guarantees that the original waypoint is never
    % skipped.
    %% --------------------------------------------------------

    currentStart = goal;


    %% --------------------------------------------------------
    % Warning
    %% --------------------------------------------------------

    if ~reachedGoal

        warning(['APF did not reach waypoint ', ...
                 num2str(k), ...
                 '. Try increasing maxIterations.']);

    end

end


%% ============================================================
% REMOVE DUPLICATE WAYPOINTS
%% ============================================================

waypoints_APF = removeDuplicateWaypoints( ...
    waypoints_APF,0.05);


%% ============================================================
% DISPLAY RESULT
%% ============================================================

disp('==============================================');

disp('APF Path Planning completed.');

disp(['Number of original waypoints: ', ...
      num2str(size(waypoints,2))]);

disp(['Number of final APF waypoints: ', ...
      num2str(size(waypoints_APF,2))]);

disp('==============================================');


end



%% ============================================================
% APF SEGMENT GENERATOR
%% ============================================================

function [path,reachedGoal] = generateAPFsegment( ...
    start,goal,obsPos,obsSize, ...
    K_att,K_rep,K_tangent,d0, ...
    stepSize,maxIterations,safetyMargin)


%% Initialize

currentPos = start(:);

path = currentPos;

reachedGoal = false;


%% ============================================================
% ITERATION
%% ============================================================

for iter = 1:maxIterations


    %% ========================================================
    % ATTRACTIVE FORCE
    %% ========================================================

    goalVector = goal-currentPos;

    F_att = K_att*goalVector;


    %% ========================================================
    % REPULSIVE + TANGENTIAL FORCE
    %% ========================================================

    F_rep = zeros(3,1);

    F_tangent = zeros(3,1);


    %% --------------------------------------------------------
    % Loop through obstacles
    %% --------------------------------------------------------

    for i = 1:size(obsPos,1)

        obstacleCenter = obsPos(i,:)';

        obstacleSize = obsSize(i,:)';


        %% ----------------------------------------------------
        % Expanded obstacle
        %% ----------------------------------------------------

        halfSize = ...
            obstacleSize/2 + safetyMargin;


        %% ----------------------------------------------------
        % Closest point on expanded box
        %% ----------------------------------------------------

        closestPoint = max( ...
            obstacleCenter-halfSize, ...
            min(currentPos, ...
                obstacleCenter+halfSize));


        %% ----------------------------------------------------
        % Vector from obstacle toward UAV
        %% ----------------------------------------------------

        diff = currentPos-closestPoint;

        distance = norm(diff);


        %% ====================================================
        % UAV is extremely close to obstacle
        %% ====================================================

        if distance < 1e-6

            relative = currentPos-obstacleCenter;


            % Find nearest face
            clearance = ...
                halfSize-abs(relative);

            [~,axisIndex] = min(clearance);


            direction = zeros(3,1);


            if relative(axisIndex) >= 0

                direction(axisIndex) = 1;

            else

                direction(axisIndex) = -1;

            end


            distance = 0.05;


        else

            direction = diff/distance;

        end


        %% ====================================================
        % REPULSIVE FORCE
        %% ====================================================

        if distance < d0

            magnitude = K_rep * ...
                (1/distance - 1/d0) / ...
                (distance^2);


            F_rep = F_rep + ...
                magnitude*direction;


            %% ================================================
            % TANGENTIAL FORCE
            %
            % This prevents the UAV from getting stuck when
            % attractive and repulsive forces are collinear.
            %% ================================================

            tangent = [ ...
                -direction(2);
                 direction(1);
                 0];


            tangentNorm = norm(tangent);


            if tangentNorm > 1e-6

                tangent = ...
                    tangent/tangentNorm;


                % Tangential force becomes stronger when
                % getting closer to the obstacle.
                tangentMagnitude = ...
                    K_tangent * ...
                    (1/distance - 1/d0) / ...
                    (distance^2);


                F_tangent = ...
                    F_tangent + ...
                    tangentMagnitude*tangent;

            end

        end

    end


    %% ========================================================
    % TOTAL FORCE
    %% ========================================================

    F_total = ...
        F_att + ...
        F_rep + ...
        F_tangent;


    %% ========================================================
    % DISTANCE TO GOAL
    %% ========================================================

    distanceToGoal = ...
        norm(goal-currentPos);


    %% ========================================================
    % GOAL REACHED
    %% ========================================================

    if distanceToGoal <= stepSize

        path = [path goal];

        reachedGoal = true;

        break;

    end


    %% ========================================================
    % FORCE DIRECTION
    %% ========================================================

    if norm(F_total) > 1e-6

        direction = ...
            F_total/norm(F_total);

    else

        direction = ...
            goalVector/max(norm(goalVector),1e-6);

    end


    %% ========================================================
    % STEP
    %% ========================================================

    step = ...
        min(stepSize,distanceToGoal);


    nextPos = ...
        currentPos + step*direction;


    %% ========================================================
    % COLLISION CHECK
    %% ========================================================

    if ~isPointSafeBox( ...
            nextPos, ...
            obsPos, ...
            obsSize, ...
            safetyMargin)


        %% ----------------------------------------------------
        % Try half step
        %% ----------------------------------------------------

        step = step*0.5;


        nextPos = ...
            currentPos + step*direction;


        %% ----------------------------------------------------
        % Still unsafe
        %% ----------------------------------------------------

        if ~isPointSafeBox( ...
                nextPos, ...
                obsPos, ...
                obsSize, ...
                safetyMargin)


            %% ------------------------------------------------
            % Force a tangential movement
            %% ------------------------------------------------

            nextPos = ...
                currentPos + ...
                0.25*tangent;

        end

    end


    %% ========================================================
    % SAVE POINT
    %% ========================================================

    currentPos = nextPos;

    path = [path currentPos];

end

end



%% ============================================================
% POINT SAFETY CHECK
%% ============================================================

function safe = isPointSafeBox( ...
    point,obsPos,obsSize,safetyMargin)


safe = true;


for i = 1:size(obsPos,1)

    center = obsPos(i,:)';

    sizeObs = obsSize(i,:)';


    halfSize = ...
        sizeObs/2+safetyMargin;


    inside = ...
        abs(point-center) <= halfSize;


    if all(inside)

        safe = false;

        return;

    end

end

end



%% ============================================================
% PATH SAFETY CHECK
%% ============================================================

function safe = isPathSafeBox( ...
    startPoint,endPoint, ...
    obsPos,obsSize,safetyMargin)


safe = true;


%% ------------------------------------------------------------
% Number of samples
%% ------------------------------------------------------------

distance = ...
    norm(endPoint-startPoint);


numSamples = ...
    max(20,ceil(distance/0.2));


%% ============================================================
% Check each obstacle
%% ============================================================

for i = 1:size(obsPos,1)

    center = obsPos(i,:)';

    sizeObs = obsSize(i,:)';


    halfSize = ...
        sizeObs/2+safetyMargin;


    %% --------------------------------------------------------
    % Sample line
    %% --------------------------------------------------------

    for j = 0:numSamples

        alpha = j/numSamples;


        point = ...
            startPoint + ...
            alpha*(endPoint-startPoint);


        inside = ...
            abs(point-center) <= halfSize;


        if all(inside)

            safe = false;

            return;

        end

    end

end

end



%% ============================================================
% LINE-OF-SIGHT PATH SIMPLIFICATION
%% ============================================================

function simplifiedPath = simplifyPathLOS( ...
    path,obsPos,obsSize, ...
    safetyMargin,minWaypointDistance)


%% ------------------------------------------------------------
% Initialization
%% ------------------------------------------------------------

simplifiedPath = path(:,1);

currentIndex = 1;

numPoints = size(path,2);


%% ============================================================
% Search useful points
%% ============================================================

while currentIndex < numPoints


    bestIndex = currentIndex+1;


    %% --------------------------------------------------------
    % Search from furthest to nearest
    %% --------------------------------------------------------

    for j = numPoints:-1:(currentIndex+1)


        candidate = path(:,j);

        lastPoint = ...
            simplifiedPath(:,end);


        %% ----------------------------------------------------
        % Minimum distance
        %% ----------------------------------------------------

        if norm(candidate-lastPoint) < ...
                minWaypointDistance && ...
                j ~= numPoints

            continue;

        end


        %% ----------------------------------------------------
        % Check direct visibility
        %% ----------------------------------------------------

        if isPathSafeBox( ...
                lastPoint, ...
                candidate, ...
                obsPos, ...
                obsSize, ...
                safetyMargin)

            bestIndex = j;

            break;

        end

    end


    %% --------------------------------------------------------
    % Add selected point
    %% --------------------------------------------------------

    selectedPoint = ...
        path(:,bestIndex);


    if norm(selectedPoint-simplifiedPath(:,end)) >= ...
            minWaypointDistance || ...
            bestIndex == numPoints

        simplifiedPath = ...
            [simplifiedPath selectedPoint];

    end


    currentIndex = bestIndex;

end


%% ============================================================
% Make sure final goal exists
%% ============================================================

if norm(simplifiedPath(:,end)-path(:,end)) > 1e-6

    simplifiedPath = ...
        [simplifiedPath path(:,end)];

end

end



%% ============================================================
% REMOVE DUPLICATE WAYPOINTS
%% ============================================================

function cleanPath = removeDuplicateWaypoints( ...
    path,tolerance)


if isempty(path)

    cleanPath = path;

    return;

end


cleanPath = path(:,1);


for i = 2:size(path,2)

    if norm(path(:,i)-cleanPath(:,end)) > tolerance

        cleanPath = ...
            [cleanPath path(:,i)];

    end

end

end