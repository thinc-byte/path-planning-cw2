clc; clear; close all;

%% --- SCENARIO SETUP ---
scenario = robotScenario(UpdateRate=5);

floorColor = [0.5882 0.2941 0];
addMesh(scenario,"Plane",Position=[5 5 0],Size=[10 10],Color=floorColor);
wallHeight = 1;
wallWidth = 0.25;
wallLength = 10;
wallColor = [1 0.1 0.2];
shelfColor= [0.5 0.5 0.5];

% Outer walls
addMesh(scenario,"Box",Position=[wallWidth/2, wallLength/2, wallHeight/2],...
    Size=[wallWidth, wallLength, wallHeight],Color=wallColor,IsBinaryOccupied=true);
addMesh(scenario,"Box",Position=[wallLength-wallWidth/2, wallLength/2, wallHeight/2],...
    Size=[wallWidth, wallLength, wallHeight],Color=wallColor,IsBinaryOccupied=true);
addMesh(scenario,"Box",Position=[wallLength/2, wallLength-wallWidth/2, wallHeight/2],...
    Size=[wallLength, wallWidth, wallHeight],Color=wallColor,IsBinaryOccupied=true);
addMesh(scenario,"Box",Position=[wallLength/2, wallWidth/2, wallHeight/2],...
    Size=[wallLength, wallWidth, wallHeight],Color=wallColor,IsBinaryOccupied=true);

% Add inner walls. 
addMesh(scenario,"Box",Position=[8.5, wallLength/2, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
addMesh(scenario,"Box",Position=[8.5, 3, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
addMesh(scenario,"Box",Position=[8.5, 7, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
addMesh(scenario,"Box",Position=[8.5, 9, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[8.5, 1, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[7.5, 1, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[7.5, 3, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[7.5, 5, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[7.5, 7, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[7.5, 9, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[1.5, 5, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[2.5, 5, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[1.5, 3, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[2.5, 3, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[1.5, 1, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[2.5, 1, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[1.5, 7, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[2.5, 7, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[1.5, 9, wallHeight/2],... 
        Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true); 
    addMesh(scenario,"Box",Position=[2.5, 9, wallHeight/2],... 
    Size=[wallLength/4, wallWidth, wallHeight],Color=shelfColor,IsBinaryOccupied=true);

map = binaryOccupancyMap(scenario,GridOriginInLocal=[-2 -2],...
                                           MapSize=[15 15],...
                                           MapHeightLimits=[0 3]);
inflate(map,0.3);
show(map)

show3D(scenario); 
lightangle(-45,30); 
view(60,50);
startPosition = [5 1];

goals = [
    2 8;   % object 1
    8 2;   % object 2
    2 6    % object 3
];

dropOff = [5 1]; % return location
rng(100) 
numnodes = 2000;
planner = mobileRobotPRM(map,numnodes);
planner.ConnectionDistance = 1;
fullPath = [];
currentStart = startPosition;

for i = 1:size(goals,1)
    pathSegment = findpath(planner, currentStart, goals(i,:));
    
    % Avoid duplicating points when stitching
    if i > 1
        pathSegment(1,:) = [];
    end
    
    fullPath = [fullPath; pathSegment];
    currentStart = goals(i,:);
end

% Final return to drop-off
returnPath = findpath(planner, currentStart, dropOff);
returnPath(1,:) = []; % remove duplicate
fullPath = [fullPath; returnPath];

waypoints = fullPath
% Robot height from base.
robotheight = 0.12;
% Number of waypoints.
numWaypoints = size(waypoints,1);
% Robot arrival time at first waypoint.
firstInTime = 0;
% Robot arrival time at last waypoint.
lastInTime = firstInTime + (numWaypoints-1);
% Generate waypoint trajectory with waypoints from planned path.
traj = waypointTrajectory(SampleRate=10,...
                          TimeOfArrival=firstInTime:lastInTime, ...
                          Waypoints=[waypoints, robotheight*ones(numWaypoints,1)], ...
                          ReferenceFrame="ENU");
huskyRobot = loadrobot("clearpathJackal");
platform = robotPlatform("husky",scenario, RigidBodyTree=huskyRobot,...
                         BaseTrajectory=traj);
[ax,plotFrames] = show3D(scenario);
lightangle(-45,30)
view(60,50)
hold(ax,"on")
plot(ax,waypoints(:,1),waypoints(:,2),"-ms",...
               LineWidth=2,...
               MarkerSize=4,...
               MarkerEdgeColor="b",...
               MarkerFaceColor=[0.5 0.5 0.5]);
hold(ax,"off")
setup(scenario)

% Control simulation rate at 20 Hz.
r = rateControl(20);

% Status of robot in simulation.
robotStartMoving = false;

while advance(scenario)
    show3D(scenario,Parent=ax,FastUpdate=true);
    waitfor(r);

    currentPose = read(platform);
    if ~any(isnan(currentPose))
        % implies that robot is in the scene and performing simulation.
        robotStartMoving = true;
    end
    if any(isnan(currentPose)) && robotStartMoving
        % break, once robot reaches goal position.
        break;
    end
end